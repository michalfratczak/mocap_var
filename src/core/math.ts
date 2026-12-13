/**
 * Small vector and quaternion helpers that work on plain arrays at an offset,
 * so poses for many joints can live in one Float64Array without allocation.
 * Quaternions are stored as [x, y, z, w].
 */

export type Vec3 = [number, number, number];

type Arr = { [i: number]: number };

/** out[oo..] = a[ao..] * b[bo..] (apply b first, then a). */
export function qMul(a: Arr, ao: number, b: Arr, bo: number, out: Arr, oo: number): void {
  const ax = a[ao], ay = a[ao + 1], az = a[ao + 2], aw = a[ao + 3];
  const bx = b[bo], by = b[bo + 1], bz = b[bo + 2], bw = b[bo + 3];
  out[oo] = aw * bx + ax * bw + ay * bz - az * by;
  out[oo + 1] = aw * by - ax * bz + ay * bw + az * bx;
  out[oo + 2] = aw * bz + ax * by - ay * bx + az * bw;
  out[oo + 3] = aw * bw - ax * bx - ay * by - az * bz;
}

/** out[oo..] = rotate (vx, vy, vz) by the unit quaternion q[qo..]. */
export function qRotate(q: Arr, qo: number, vx: number, vy: number, vz: number, out: Arr, oo: number): void {
  const x = q[qo], y = q[qo + 1], z = q[qo + 2], w = q[qo + 3];
  const tx = 2 * (y * vz - z * vy);
  const ty = 2 * (z * vx - x * vz);
  const tz = 2 * (x * vy - y * vx);
  out[oo] = vx + w * tx + (y * tz - z * ty);
  out[oo + 1] = vy + w * ty + (z * tx - x * tz);
  out[oo + 2] = vz + w * tz + (x * ty - y * tx);
}

/** Write the quaternion for a rotation of `deg` degrees about axis 0 (X), 1 (Y) or 2 (Z). */
export function qAxis(axis: number, deg: number, out: Arr, oo: number): void {
  const h = (deg * Math.PI) / 360;
  const s = Math.sin(h);
  out[oo] = axis === 0 ? s : 0;
  out[oo + 1] = axis === 1 ? s : 0;
  out[oo + 2] = axis === 2 ? s : 0;
  out[oo + 3] = Math.cos(h);
}

export function dist3(a: Arr, ao: number, b: Arr, bo: number): number {
  const dx = a[ao] - b[bo], dy = a[ao + 1] - b[bo + 1], dz = a[ao + 2] - b[bo + 2];
  return Math.sqrt(dx * dx + dy * dy + dz * dz);
}

export function median(values: ArrayLike<number>): number {
  return quantile(values, 0.5);
}

/** Linear-interpolated quantile, q in [0, 1]. */
export function quantile(values: ArrayLike<number>, q: number): number {
  const a = Array.from(values).filter((v) => Number.isFinite(v)).sort((x, y) => x - y);
  if (a.length === 0) return NaN;
  const i = (a.length - 1) * q;
  const lo = Math.floor(i), hi = Math.ceil(i);
  return a[lo] + (a[hi] - a[lo]) * (i - lo);
}
