/**
 * First-pass analysis of a clip: floor height, body scale, length units, and
 * the moments a hand reaches down to the floor (pickup and set-down).
 */
import type { BvhClip } from "./bvh";
import type { Vec3 } from "./math";
import { median, quantile } from "./math";
import { resolveRig, type PointRef, type Rig } from "./rig";
import { computeTrajectories, type Trajectories } from "./skeleton";

export type Hand = "left" | "right";

export interface Reach {
  hand: Hand;
  frame: number;
  time: number;
  /** Fingertip position at the lowest point of the reach. */
  point: Vec3;
  /** Fingertip height above the floor, cm. */
  height: number;
}

export interface ClipAnalysis {
  rig: Rig;
  floorY: number;
  /** Median root (pelvis) height above the floor. */
  rootHeight: number;
  reaches: Reach[];
  /** Lowest hand of the first reach: where the object is picked up. */
  pickup: Reach | null;
  /** Lowest hand of the last reach, if there is more than one: where it is set down. */
  setDown: Reach | null;
}

/** Floor height: a low percentile of the lowest body point in each frame. */
export function estimateFloor(clip: BvhClip, tr: Trajectories): number {
  const n = tr.joints;
  const lows = new Float64Array(clip.frameCount);
  for (let f = 0; f < clip.frameCount; f++) {
    let low = Infinity;
    for (let j = 0; j < n; j++) {
      const k = (f * n + j) * 3 + 1;
      low = Math.min(low, tr.pos[k]);
      if (!Number.isNaN(tr.end[k])) low = Math.min(low, tr.end[k]);
    }
    lows[f] = low;
  }
  return quantile(lows, 0.05);
}

export function pointAt(tr: Trajectories, ref: PointRef, frame: number): Vec3 {
  const k = (frame * tr.joints + ref.joint) * 3;
  const src = ref.end ? tr.end : tr.pos;
  return [src[k], src[k + 1], src[k + 2]];
}

function smooth(v: Float64Array, half: number): Float64Array {
  const out = new Float64Array(v.length);
  for (let i = 0; i < v.length; i++) {
    let s = 0, c = 0;
    for (let k = Math.max(0, i - half); k <= Math.min(v.length - 1, i + half); k++) { s += v[k]; c++; }
    out[i] = s / c;
  }
  return out;
}

/**
 * Times a hand goes low: local minima of fingertip height within +-0.5 s that
 * are below 30% of the pelvis height.
 */
export function detectReaches(clip: BvhClip, tr: Trajectories, rig: Rig, floorY: number, rootHeight: number): Reach[] {
  const reaches: Reach[] = [];
  const window = Math.max(1, Math.round(0.5 / clip.frameTime));
  const threshold = 0.3 * rootHeight;
  for (const [hand, tip] of [["left", rig.leftTip], ["right", rig.rightTip]] as const) {
    if (!tip) continue;
    const h = new Float64Array(clip.frameCount);
    for (let f = 0; f < clip.frameCount; f++) h[f] = pointAt(tr, tip, f)[1] - floorY;
    const hs = smooth(h, 2);
    let f = 0;
    while (f < clip.frameCount) {
      if (hs[f] < threshold) {
        let isMin = true;
        for (let k = Math.max(0, f - window); k <= Math.min(clip.frameCount - 1, f + window); k++) {
          if (hs[k] < hs[f]) { isMin = false; break; }
        }
        if (isMin) {
          const point = pointAt(tr, tip, f);
          reaches.push({ hand, frame: f, time: f * clip.frameTime, point, height: point[1] - floorY });
          f += window; // one event per dip
          continue;
        }
      }
      f++;
    }
  }
  return reaches.sort((a, b) => a.frame - b.frame || a.height - b.height);
}

export function analyzeClip(clip: BvhClip): ClipAnalysis {
  const tr = computeTrajectories(clip);
  const rig = resolveRig(clip);
  const floorY = estimateFloor(clip, tr);
  const rootY = new Float64Array(clip.frameCount);
  for (let f = 0; f < clip.frameCount; f++) rootY[f] = tr.pos[(f * tr.joints + rig.root) * 3 + 1] - floorY;
  const rootHeight = median(rootY);
  const reaches = detectReaches(clip, tr, rig, floorY, rootHeight);
  const groups = groupReaches(reaches);
  const lowest = (g: Reach[] | undefined) => (g ? [...g].sort((x, y) => x.height - y.height)[0] : null);
  const pickup = lowest(groups[0]);
  const last = lowest(groups[groups.length - 1]);
  const setDown = pickup && last && last.time - pickup.time > 1.0 ? last : null;
  return { rig, floorY, rootHeight, reaches, pickup, setDown };
}

export type ReachRole = "pickup" | "setDown" | "reach";

/** Reaches within this many seconds of each other count as one two-handed reach. */
export const SAME_REACH_SECONDS = 0.3;

/** Whether a reach is (part of) the pickup, the set-down, or neither. */
export function reachRole(a: ClipAnalysis, r: Reach): ReachRole {
  const near = (x: Reach | null) => !!x && Math.abs(x.time - r.time) <= SAME_REACH_SECONDS;
  return near(a.pickup) ? "pickup" : near(a.setDown) ? "setDown" : "reach";
}

/** Reaches grouped by moment: hands that reach together form one group. */
export function groupReaches(reaches: Reach[]): Reach[][] {
  const groups: Reach[][] = [];
  for (const r of reaches) {
    const g = groups[groups.length - 1];
    if (g && r.time - g[0].time <= SAME_REACH_SECONDS) g.push(r);
    else groups.push([r]);
  }
  return groups;
}

export interface UnitGuess {
  label: string;
  /** Multiply file lengths by this to get centimetres. */
  toCm: number;
}

export const LENGTH_UNITS: UnitGuess[] = [
  { label: "cm", toCm: 1 },
  { label: "m", toCm: 100 },
  { label: "mm", toCm: 0.1 },
  { label: "in", toCm: 2.54 },
  { label: "CMU ASF units", toCm: 2.54 / 0.45 },
];

/** Pick the unit that makes the pelvis about 95 cm above the floor. */
export function guessClipUnits(clip: BvhClip): UnitGuess {
  const tr = computeTrajectories(clip);
  const floor = estimateFloor(clip, tr);
  const ys = new Float64Array(clip.frameCount);
  for (let f = 0; f < clip.frameCount; f++) ys[f] = tr.pos[f * tr.joints * 3 + 1] - floor;
  const h = median(ys);
  if (!(h > 0)) return LENGTH_UNITS[0];
  let best = LENGTH_UNITS[0], err = Infinity;
  for (const u of LENGTH_UNITS) {
    const e = Math.abs(Math.log((h * u.toCm) / 95));
    if (e < err) { err = e; best = u; }
  }
  return best;
}
