/**
 * Euler angles <-> quaternions for any of the six Tait-Bryan orders BVH uses.
 * An order is the list of rotation axes as they appear in the channels
 * (0 = X, 1 = Y, 2 = Z): [2, 1, 0] is "Zrotation Yrotation Xrotation",
 * meaning R = Rz * Ry * Rx.
 */
import { qAxis, qMul } from "./math";

export type AxisOrder = [number, number, number];

const DEG = 180 / Math.PI;

/** Quaternion [x, y, z, w] for angles (degrees) in channel order. */
export function eulerToQuat(order: AxisOrder, angles: ArrayLike<number>, out: Float64Array = new Float64Array(4), oo = 0): Float64Array {
  const acc = new Float64Array([0, 0, 0, 1]);
  const ax = new Float64Array(4), tmp = new Float64Array(4);
  for (let k = 0; k < 3; k++) {
    qAxis(order[k], angles[k], ax, 0);
    qMul(acc, 0, ax, 0, tmp, 0);
    acc.set(tmp);
  }
  out.set(acc, oo);
  return out;
}

/** Row-major 3x3 rotation matrix of a unit quaternion. */
export function quatToMatrix(q: ArrayLike<number>, qo = 0): number[][] {
  const x = q[qo], y = q[qo + 1], z = q[qo + 2], w = q[qo + 3];
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

/**
 * The two Euler solutions (degrees, channel order) for a quaternion. The
 * second is (a + 180, 180 - b, c + 180), the same rotation.
 */
export function quatToEuler(q: ArrayLike<number>, order: AxisOrder, qo = 0): [number[], number[]] {
  const m = quatToMatrix(q, qo);
  const [a, b, c] = order;
  // +1 for cyclic orders (XYZ, YZX, ZXY), -1 for the others.
  const s = (b - a + 3) % 3 === 1 ? 1 : -1;
  const sb = Math.max(-1, Math.min(1, s * m[a][c]));
  const beta = Math.asin(sb);
  let alpha: number, gamma: number;
  if (Math.abs(sb) < 1 - 1e-10) {
    alpha = Math.atan2(-s * m[b][c], m[c][c]);
    gamma = Math.atan2(-s * m[a][b], m[a][a]);
  } else {
    // Gimbal lock: only alpha + gamma is defined; put it all on alpha.
    gamma = 0;
    alpha = Math.atan2(s * m[c][b], m[b][b]);
  }
  const first = [alpha * DEG, beta * DEG, gamma * DEG];
  return [first, [first[0] + 180, 180 - first[1], first[2] + 180]];
}

/** Of the two solutions, unwrapped by whole turns, the one nearest `ref` (e.g. the original channel values). */
export function quatToEulerNear(q: ArrayLike<number>, order: AxisOrder, ref: ArrayLike<number>, qo = 0): number[] {
  let best: number[] = [], bestErr = Infinity;
  for (const s of quatToEuler(q, order, qo)) {
    const u = s.map((v, k) => v + 360 * Math.round((ref[k] - v) / 360));
    const err = u.reduce((e, v, k) => e + (v - ref[k]) ** 2, 0);
    if (err < bestErr) { bestErr = err; best = u; }
  }
  return best;
}

/** Angle in degrees between two unit quaternions. */
export function quatAngle(a: ArrayLike<number>, ao: number, b: ArrayLike<number>, bo: number): number {
  const d = Math.abs(a[ao] * b[bo] + a[ao + 1] * b[bo + 1] + a[ao + 2] * b[bo + 2] + a[ao + 3] * b[bo + 3]);
  return 2 * Math.acos(Math.min(1, d)) * DEG;
}
