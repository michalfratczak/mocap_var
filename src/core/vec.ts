/** Small vector and quaternion helpers on plain tuples, for the IK code. Quaternions are [x, y, z, w]. */
import { qMul, qRotate, type Vec3 } from "./math";
import type { PointRef } from "./rig";
import type { Pose } from "./skeleton";

export type Q = [number, number, number, number];
export const RAD = Math.PI / 180;

export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const mul = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const len = (a: Vec3) => Math.hypot(a[0], a[1], a[2]);
export const norm = (a: Vec3): Vec3 => {
  const l = len(a);
  return l > 0 ? mul(a, 1 / l) : [0, 0, 0];
};
/** The part of `v` perpendicular to the unit vector `axis`. */
export const perp = (v: Vec3, axis: Vec3): Vec3 => sub(v, mul(axis, dot(v, axis)));
export const angle = (a: Vec3, b: Vec3) => Math.atan2(len(cross(a, b)), dot(a, b));
/** Angle from `a` to `b` about `axis`, signed (right hand rule). */
export const signedAngle = (a: Vec3, b: Vec3, axis: Vec3) => Math.atan2(dot(axis, cross(a, b)), dot(a, b));
export const clamp = (v: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, v));
export const lerp3 = (a: Vec3, b: Vec3, t: number): Vec3 => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
export const smoothstep = (t: number) => {
  const x = clamp(t, 0, 1);
  return x * x * (3 - 2 * x);
};

export const qmul = (a: ArrayLike<number>, b: ArrayLike<number>): Q => {
  const o: Q = [0, 0, 0, 1];
  qMul(a, 0, b, 0, o, 0);
  return o;
};
export const qinv = (q: ArrayLike<number>): Q => [-q[0], -q[1], -q[2], q[3]];
export const rot = (q: ArrayLike<number>, v: Vec3): Vec3 => {
  const o: Vec3 = [0, 0, 0];
  qRotate(q, 0, v[0], v[1], v[2], o, 0);
  return o;
};
export const axisAngle = (axis: Vec3, a: number): Q => {
  const s = Math.sin(a / 2);
  return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(a / 2)];
};
/** Smallest rotation taking unit vector `a` to unit vector `b`. */
export function fromTo(a: Vec3, b: Vec3): Q {
  const d = dot(a, b);
  if (d < -0.999999) {
    const side = Math.abs(a[0]) < 0.9 ? cross(a, [1, 0, 0]) : cross(a, [0, 1, 0]);
    return axisAngle(norm(side), Math.PI);
  }
  const c = cross(a, b);
  const q: Q = [c[0], c[1], c[2], 1 + d];
  const l = Math.hypot(...q);
  return q.map((x) => x / l) as Q;
}
export function nlerp(a: ArrayLike<number>, b: ArrayLike<number>, t: number): Q {
  const s = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0 ? -1 : 1;
  const q = [0, 1, 2, 3].map((i) => (1 - t) * a[i] + t * s * b[i]) as Q;
  const l = Math.hypot(...q);
  return q.map((x) => x / l) as Q;
}

export const v3 = (a: ArrayLike<number>, j: number): Vec3 => [a[j * 3], a[j * 3 + 1], a[j * 3 + 2]];
export const q4 = (a: ArrayLike<number>, j: number): Q => [a[j * 4], a[j * 4 + 1], a[j * 4 + 2], a[j * 4 + 3]];
/** A joint's or End Site's position in a pose. */
export const at = (pose: Pose, r: PointRef): Vec3 => v3(r.end ? pose.end : pose.pos, r.joint);

/** A vector given in the body frame (x left, y up, z forward) at facing `yaw`, in world space. */
export function bodyToWorld(yaw: number, v: Vec3): Vec3 {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return [c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]];
}

/** Gaussian smoothing of a series with `stride` values per frame (sigma in frames). */
export function gaussian(src: Float64Array, stride: number, frames: number, sigma: number): Float64Array {
  if (sigma < 0.5) return src.slice();
  const r = Math.ceil(3 * sigma);
  const w = Array.from({ length: 2 * r + 1 }, (_, i) => Math.exp(-((i - r) ** 2) / (2 * sigma * sigma)));
  const out = new Float64Array(src.length);
  for (let f = 0; f < frames; f++) {
    for (let k = 0; k < stride; k++) {
      let s = 0, ws = 0;
      for (let d = -r; d <= r; d++) {
        const g = f + d;
        if (g < 0 || g >= frames) continue;
        s += w[d + r] * src[g * stride + k];
        ws += w[d + r];
      }
      out[f * stride + k] = s / ws;
    }
  }
  return out;
}

/**
 * A smooth curve that is at least `need` wherever `need` is set: the largest
 * value within `reach` frames, then Gaussian-smoothed with sigma reach / 3,
 * so it ramps in and out over about twice `reach`.
 */
export function envelope(need: Float64Array, reach: number): Float64Array {
  const n = need.length;
  const wide = new Float64Array(n);
  for (let f = 0; f < n; f++) {
    let m = 0;
    for (let g = Math.max(0, f - reach); g <= Math.min(n - 1, f + reach); g++) m = Math.max(m, need[g]);
    wide[f] = m;
  }
  return gaussian(wide, 1, n, reach / 3);
}
