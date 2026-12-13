/**
 * Finding and smoothing jitter: short stretches where a joint's rotation
 * shakes faster than a body can move (marker noise in the capture).
 *
 * Each joint's rotation is low-pass filtered (Gaussian, sigma 0.03 s, which
 * keeps normal movement and removes shaking above roughly 10 Hz). Where the
 * raw rotation is more than 10 degrees from the filtered one, that stretch is
 * replaced by the filtered rotation, blended in and out over 0.1 s. Nothing
 * else in the clip changes.
 *
 * 10 degrees is deliberate: in CMU walking clips, quick toe flicks at toe-off
 * reach 6-10 degrees and may be real; the noise in 69_70 at 7.1-7.6 s
 * reaches 13-19 degrees.
 */
import type { BvhClip } from "./bvh";
import { quatAngle, quatToEulerNear, type AxisOrder } from "./euler";
import { qAxis, qMul } from "./math";

export const JITTER = {
  sigmaSeconds: 0.03,
  thresholdDeg: 10,
  /** Blend in and out over this long, and merge regions closer than this. */
  marginSeconds: 0.1,
};

export interface JitterRegion {
  joint: number;
  /** First and last frame where the joint is more than the threshold from its smoothed rotation. */
  start: number;
  end: number;
  peakDeg: number;
}

/** The joint's rotation axes in channel order, if it has exactly three distinct ones. */
export function rotationOrder(clip: BvhClip, joint: number): { order: AxisOrder; channels: number[] } | null {
  const jt = clip.joints[joint];
  const channels: number[] = [], axes: number[] = [];
  jt.channelCodes.forEach((code, k) => {
    if (code >= 3) { channels.push(k); axes.push(code - 3); }
  });
  if (axes.length !== 3 || new Set(axes).size !== 3) return null;
  return { order: axes as AxisOrder, channels };
}

/** Local rotation of a joint in every frame, signs aligned frame to frame (4 values per frame). */
export function localRotations(clip: BvhClip, joint: number): Float64Array {
  const jt = clip.joints[joint];
  const out = new Float64Array(clip.frameCount * 4);
  const q = new Float64Array(4), ax = new Float64Array(4), tmp = new Float64Array(4);
  for (let f = 0; f < clip.frameCount; f++) {
    q.set([0, 0, 0, 1]);
    const base = f * clip.channelCount + jt.channelOffset;
    jt.channelCodes.forEach((code, k) => {
      if (code < 3) return;
      qAxis(code - 3, clip.data[base + k], ax, 0);
      qMul(q, 0, ax, 0, tmp, 0);
      q.set(tmp);
    });
    if (f > 0) {
      const p = (f - 1) * 4;
      if (q[0] * out[p] + q[1] * out[p + 1] + q[2] * out[p + 2] + q[3] * out[p + 3] < 0) {
        for (let i = 0; i < 4; i++) q[i] = -q[i];
      }
    }
    out.set(q, f * 4);
  }
  return out;
}

/** Gaussian-weighted average of neighbouring rotations (normalised), per frame. */
export function smoothRotations(q: Float64Array, frames: number, sigmaFrames: number): Float64Array {
  const r = Math.max(1, Math.ceil(3 * sigmaFrames));
  const w = Array.from({ length: 2 * r + 1 }, (_, i) => Math.exp(-((i - r) ** 2) / (2 * sigmaFrames ** 2)));
  const out = new Float64Array(q.length);
  for (let f = 0; f < frames; f++) {
    let x = 0, y = 0, z = 0, ww = 0;
    for (let k = -r; k <= r; k++) {
      const g = f + k;
      if (g < 0 || g >= frames) continue;
      const wk = w[k + r];
      x += wk * q[g * 4]; y += wk * q[g * 4 + 1]; z += wk * q[g * 4 + 2]; ww += wk * q[g * 4 + 3];
    }
    const n = Math.hypot(x, y, z, ww) || 1;
    out[f * 4] = x / n; out[f * 4 + 1] = y / n; out[f * 4 + 2] = z / n; out[f * 4 + 3] = ww / n;
  }
  return out;
}

export function detectJitter(clip: BvhClip, opts = JITTER): JitterRegion[] {
  const regions: JitterRegion[] = [];
  const sigma = opts.sigmaSeconds / clip.frameTime;
  const gap = Math.round(opts.marginSeconds / clip.frameTime);
  for (let j = 0; j < clip.joints.length; j++) {
    if (!rotationOrder(clip, j)) continue;
    const q = localRotations(clip, j);
    const qs = smoothRotations(q, clip.frameCount, sigma);
    let cur: JitterRegion | null = null;
    for (let f = 0; f < clip.frameCount; f++) {
      const d = quatAngle(q, f * 4, qs, f * 4);
      if (d <= opts.thresholdDeg) continue;
      if (cur && f - cur.end <= gap) {
        cur.end = f;
        cur.peakDeg = Math.max(cur.peakDeg, d);
      } else {
        cur = { joint: j, start: f, end: f, peakDeg: d };
        regions.push(cur);
      }
    }
  }
  return regions.sort((a, b) => a.start - b.start || a.joint - b.joint);
}

/** A copy of the clip with the given regions smoothed. */
export function applyCleanup(clip: BvhClip, regions: JitterRegion[], opts = JITTER): BvhClip {
  if (regions.length === 0) return clip;
  const data = new Float64Array(clip.data);
  const sigma = opts.sigmaSeconds / clip.frameTime;
  const margin = Math.max(1, Math.round(opts.marginSeconds / clip.frameTime));
  const byJoint = new Map<number, JitterRegion[]>();
  for (const r of regions) byJoint.set(r.joint, [...(byJoint.get(r.joint) ?? []), r]);

  for (const [j, rs] of byJoint) {
    const ro = rotationOrder(clip, j);
    if (!ro) continue;
    const q = localRotations(clip, j);
    const qs = smoothRotations(q, clip.frameCount, sigma);
    // Blend weight per frame: 1 inside a region, easing to 0 over the margin.
    const weight = new Float64Array(clip.frameCount);
    for (const r of rs) {
      for (let f = Math.max(0, r.start - margin); f <= Math.min(clip.frameCount - 1, r.end + margin); f++) {
        const outside = f < r.start ? r.start - f : f > r.end ? f - r.end : 0;
        const w = outside === 0 ? 1 : 0.5 * (1 + Math.cos((Math.PI * outside) / (margin + 1)));
        weight[f] = Math.max(weight[f], w);
      }
    }
    const mixed = new Float64Array(4), ref = [0, 0, 0];
    const base = clip.joints[j].channelOffset;
    for (let f = 0; f < clip.frameCount; f++) {
      const w = weight[f];
      if (w === 0) continue;
      for (let i = 0; i < 4; i++) mixed[i] = (1 - w) * q[f * 4 + i] + w * qs[f * 4 + i];
      const n = Math.hypot(mixed[0], mixed[1], mixed[2], mixed[3]);
      for (let i = 0; i < 4; i++) mixed[i] /= n;
      const row = f * clip.channelCount + base;
      ro.channels.forEach((c, k) => (ref[k] = clip.data[row + c]));
      const angles = quatToEulerNear(mixed, ro.order, ref);
      ro.channels.forEach((c, k) => (data[row + c] = angles[k]));
    }
  }
  return { ...clip, data };
}
