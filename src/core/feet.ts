/**
 * Planted feet on the floor, held still.
 *
 * Captured feet often float and slide while they should be planted: in 69_70
 * both feet rise 9-10 cm and slide 12-16 cm forward during the squats, while
 * the knees are folded as far as they go. A body cannot float, so:
 *
 * - Where every planted foot floats, the whole body is lowered by the least
 *   float (smoothly). That also brings the hands down to where the motion
 *   reached for the floor.
 * - Each planted foot is then moved so its lowest point (heel, ball or toe
 *   tip) rests where that point normally rests, and held still: the parts of
 *   the foot on the floor do not slide. A foot can still roll onto its toes.
 * - The legs are bent to put the ankles there (hip and knee; the foot keeps
 *   its captured rotation). Between plants a foot moves from where the last
 *   plant left it to where the next one starts.
 *
 * Nothing changes above the hips except the lowering.
 */
import type { ClipAnalysis } from "./analysis";
import { footPoints, type Annotations, type FootTrack, type Interval } from "./annotations";
import { ARM_IK, hingeAxis, limbChain, twoBone, writeRotation, type Extreme } from "./armIk";
import type { BvhClip } from "./bvh";
import { rotationOrder } from "./cleanup";
import type { AxisOrder } from "./euler";
import type { Vec3 } from "./math";
import type { PointRef, Rig } from "./rig";
import { computePose, computeTrajectories, createPose, type Pose, type Trajectories } from "./skeleton";
import { RAD, add, axisAngle, cross, dot, gaussian, len, mul, q4, qinv, qmul, rot, smoothstep, sub, v3, type Q } from "./vec";

export const FEET = {
  /** The knee bends at most this far (or as far as the capture bends it). */
  kneeMaxFlexDeg: 155,
  /** A foot point this close to where it rests is on the floor; from `liftCm` up it is off it. */
  groundCm: 1.5,
  liftCm: 4,
  /** Corrections fade in and out over this much of each plant's start and end. */
  edgeSeconds: 0.1,
  /** Smoothing (Gaussian sigma) of how far the body is lowered. */
  smoothSeconds: 0.08,
  /** Float up to this much is left alone. */
  deadbandCm: 0.5,
  /** Within this much of a plant's start and end the heel lands and the toe lifts off: not float. */
  settleSeconds: 0.15,
  /** Legs are kept this far from fully folded and fully straight when the pelvis has to move for them. */
  slackCm: 0.3,
  /**
   * Soft straightening: within this much of the leg's full length the ankle
   * gives a little instead of the knee locking straight, so the knee never
   * snaps when it bends again. The ankle stops at most about 0.4 of this short.
   */
  softCm: 0.5,
  /** Targets: a planted foot slides and floats less than this. */
  toleranceCm: 1,
  /**
   * How strongly a foot point holds the foot still, by how much it is on the
   * floor (0 to 1) raised to this power: points fully down outweigh ones
   * landing or lifting off.
   */
  holdPower: 3,
};

export interface Leg {
  foot: FootTrack;
  hip: number;
  knee: number;
  ankle: number;
  /** Knee hinge axis in the hip joint's frame. */
  hinge: Vec3;
  orders: Record<"hip" | "knee" | "ankle", { order: AxisOrder; channels: number[] }>;
  /** Heel (ankle), ball and toe tip. */
  points: PointRef[];
}

export function findLeg(clip: BvhClip, rig: Rig, foot: FootTrack): Leg | null {
  const ankleJoint = foot === "leftFoot" ? rig.leftFoot : rig.rightFoot;
  const toe = foot === "leftFoot" ? rig.leftToe : rig.rightToe;
  if (ankleJoint < 0) return null;
  const chain = limbChain(clip, ankleJoint);
  if (!chain) return null;
  const hip = rotationOrder(clip, chain.shoulder), knee = rotationOrder(clip, chain.elbow), ankle = rotationOrder(clip, chain.wrist);
  if (!hip || !knee || !ankle) return null;
  return {
    foot, hip: chain.shoulder, knee: chain.elbow, ankle: chain.wrist,
    hinge: hingeAxis(clip, chain.elbow, chain.wrist),
    orders: { hip, knee, ankle },
    points: footPoints(ankleJoint, toe),
  };
}

const kneeOpts = (opts = FEET) => ({ ...ARM_IK, elbowMaxFlexDeg: opts.kneeMaxFlexDeg, elbowMinFlexDeg: 0.5 });

/** The knee's bend in a pose, radians. */
export function kneeFlex(pose: Pose, leg: Leg): number {
  const S = v3(pose.pos, leg.hip), E = v3(pose.pos, leg.knee), W = v3(pose.pos, leg.ankle);
  const n = rot(q4(pose.rot, leg.hip), leg.hinge);
  const u = sub(E, S), v = sub(W, E);
  return Math.atan2(dot(n, cross(u, v)), dot(u, v));
}

/** The shortest hip-to-ankle distance the knee limit allows. */
export function legMinLength(clip: BvhClip, leg: Leg, opts = FEET): number {
  const a = len(clip.joints[leg.knee].offset), b = len(clip.joints[leg.ankle].offset);
  return Math.sqrt(Math.max(0, a * a + b * b + 2 * a * b * Math.cos(opts.kneeMaxFlexDeg * RAD)));
}

/**
 * Bend a leg so its ankle reaches `target` (as near as the knee allows) and
 * give the foot the world rotation `footRot`. `swivel` turns the knee with the
 * foot (radians about the vertical) when the foot is turned from the capture,
 * so the leg is not twisted at the ankle. `pose` is the frame's current pose;
 * the hip, knee and ankle channels of frame `f` in `data` are written.
 * Returns how far the ankle stays from the target.
 */
export function solveLeg(data: Float64Array, clip: BvhClip, f: number, pose: Pose, leg: Leg, target: Vec3, footRot: Q, swivel = 0, opts = FEET): number {
  const S = v3(pose.pos, leg.hip), E = v3(pose.pos, leg.knee), W = v3(pose.pos, leg.ankle);
  let Wt = target;
  const full = len(clip.joints[leg.knee].offset) + len(clip.joints[leg.ankle].offset), knee = full - opts.softCm;
  const toT = sub(target, S), d = len(toT);
  if (opts.softCm > 0 && d > knee) Wt = add(S, mul(toT, (knee + opts.softCm * (1 - Math.exp(-(d - knee) / opts.softCm))) / d));
  const parent = clip.joints[leg.hip].parent;
  const RP: Q = parent >= 0 ? q4(pose.rot, parent) : [0, 0, 0, 1];
  const RS = q4(pose.rot, leg.hip), RE = q4(pose.rot, leg.knee);
  const res = twoBone(S, E, W, RS, RE, rot(RS, leg.hinge), Wt, kneeOpts(opts));
  let { RS: rs, RE: re } = res;
  const axis = sub(res.W, S), l = len(axis);
  if (swivel !== 0 && l > 1e-6) {
    // About the hip-ankle line, by as much of the turn as that line is upright.
    const d = mul(axis, 1 / l);
    const q = axisAngle(d, swivel * d[1]);
    rs = qmul(q, rs);
    re = qmul(q, re);
  }
  writeRotation(data, clip, f, leg.hip, leg.orders.hip, qmul(qinv(RP), rs));
  writeRotation(data, clip, f, leg.knee, leg.orders.knee, qmul(qinv(rs), re));
  writeRotation(data, clip, f, leg.ankle, leg.orders.ankle, qmul(qinv(re), footRot));
  return len(sub(res.W, target));
}

/** Each foot point's height above the floor where it rests (5th percentile over the clip). */
function restHeights(tr: Trajectories, points: PointRef[], frames: number): number[] {
  return points.map((p) => {
    const src = p.end ? tr.end : tr.pos;
    const ys = Array.from({ length: frames }, (_, f) => src[(f * tr.joints + p.joint) * 3 + 1]).sort((a, b) => a - b);
    return ys[Math.floor(0.05 * (frames - 1))];
  });
}

const pointIn = (tr: Trajectories, p: PointRef, f: number): Vec3 => {
  const src = p.end ? tr.end : tr.pos;
  const k = (f * tr.joints + p.joint) * 3;
  return [src[k], src[k + 1], src[k + 2]];
};

/** 1 inside a plant, fading to 0 over `edge` frames at its start and end; 0 outside. */
function plantTaper(plants: Interval[], frames: number, edge: number): Float64Array {
  const t = new Float64Array(frames);
  for (const iv of plants) {
    for (let f = iv.start; f <= iv.end; f++) t[f] = smoothstep(Math.min(f - iv.start + 1, iv.end - f + 1) / (edge + 1));
  }
  return t;
}

const extreme = (): Extreme => ({ value: 0, frame: -1 });
const bump = (e: Extreme, v: number, f: number) => {
  if (v > e.value || e.frame < 0) {
    e.value = v;
    e.frame = f;
  }
};

/**
 * How far a planted foot floats (its lowest point above where that point
 * rests, in the middle of each plant) and how far the parts of it on the floor
 * slide during one plant.
 */
export function plantStats(tr: Trajectories, leg: Leg, refs: number[], plants: Interval[], frameTime: number, opts = FEET): { float: Extreme; slide: Extreme } {
  const float = extreme(), slide = extreme();
  const taper = plantTaper(plants, tr.pos.length / (tr.joints * 3), Math.round(opts.edgeSeconds / frameTime));
  for (const iv of plants) {
    const anchors: (Vec3 | null)[] = leg.points.map(() => null);
    for (let f = iv.start; f <= iv.end; f++) {
      let low = Infinity;
      leg.points.forEach((p, k) => {
        const q = pointIn(tr, p, f), d = q[1] - refs[k];
        low = Math.min(low, d);
        if (d < opts.groundCm) {
          if (!anchors[k]) anchors[k] = q;
          bump(slide, Math.hypot(q[0] - anchors[k]![0], q[2] - anchors[k]![2]), f);
        } else if (d > opts.liftCm) anchors[k] = null;
      });
      if (taper[f] >= 0.999) bump(float, Math.abs(low), f);
    }
  }
  return { float, slide };
}

export interface FootReport {
  foot: FootTrack;
  status: "kept" | "noLeg";
  plants: number;
  /** How far the planted foot floats above (or sinks below) the floor, before and after. */
  floatBefore: Extreme;
  floatAfter: Extreme;
  /** How far the parts of the foot on the floor slide during one plant, before and after. */
  slideBefore: Extreme;
  slideAfter: Extreme;
  /** The largest sideways move and turn (degrees) holding the foot still. */
  held: Extreme;
  turnHeld: Extreme;
  /** Frames the ankle cannot get to where the foot should be (knee limit, leg too short), and the largest miss. */
  missFrames: number;
  miss: Extreme;
  /** Largest knee bend, degrees. */
  knee: Extreme;
}

export interface GroundResult {
  clip: BvhClip;
  feet: FootReport[];
  /** How far the body is lowered in each frame, cm. */
  lowered: Float64Array;
  loweredMax: Extreme;
}

/** The root's X, Y and Z position channels within a frame's row (-1 where it has none). */
export function rootChannels(clip: BvhClip, root: number): [number, number, number] {
  const jt = clip.joints[root];
  return [0, 1, 2].map((code) => {
    const c = jt.channelCodes.indexOf(code);
    return c < 0 ? -1 : jt.channelOffset + c;
  }) as [number, number, number];
}

/** Fill NaN gaps by linear interpolation between neighbours (or the nearest value at the ends, or 0). */
function fillGaps(v: Float64Array): void {
  const n = v.length;
  let prev = -1;
  for (let f = 0; f <= n; f++) {
    if (f < n && Number.isNaN(v[f])) continue;
    const from = prev >= 0 ? v[prev] : f < n ? v[f] : 0, to = f < n ? v[f] : from;
    for (let g = prev + 1; g < f; g++) v[g] = from + ((to - from) * (g - prev)) / (f - prev);
    prev = f;
  }
}

/** A copy of the clip with planted feet on the floor and held still. */
export function groundFeet(clip: BvhClip, a: ClipAnalysis, ann: Annotations, opts = FEET): GroundResult {
  const n = clip.frameCount, dt = clip.frameTime;
  const tr = computeTrajectories(clip);
  const edge = Math.max(1, Math.round(opts.edgeSeconds / dt));
  const window = Math.max(1, Math.round(opts.settleSeconds / dt));
  const feet: FootTrack[] = ["leftFoot", "rightFoot"];
  const legs = feet.map((foot) => {
    const leg = findLeg(clip, a.rig, foot);
    const plants = ann.contacts[foot];
    const refs = leg ? restHeights(tr, leg.points, n) : [];
    const lowest = new Float64Array(n), float = new Float64Array(n);
    if (leg) {
      for (let f = 0; f < n; f++) lowest[f] = Math.min(...leg.points.map((p, k) => pointIn(tr, p, f)[1] - refs[k]));
      // How far the planted foot floats. Near a plant's start and end the heel
      // comes down and the toe lifts off, so there it counts only as far as
      // it floats where those ends begin.
      for (const iv of plants) {
        const a0 = iv.start + window, b0 = iv.end - window;
        let core = Infinity;
        if (a0 > b0) for (let f = iv.start; f <= iv.end; f++) core = Math.min(core, lowest[f]);
        for (let f = iv.start; f <= iv.end; f++) {
          float[f] = a0 > b0 ? core : f < a0 ? Math.min(lowest[f], lowest[a0]) : f > b0 ? Math.min(lowest[f], lowest[b0]) : lowest[f];
        }
      }
    }
    return { foot, leg, plants, refs, lowest, float: gaussian(float, 1, n, opts.smoothSeconds / dt / 2), taper: plantTaper(plants, n, edge) };
  });

  // Lower the body where every planted foot floats.
  const ch = rootChannels(clip, a.rig.root);
  const raw = new Float64Array(n).fill(NaN);
  for (let f = 0; f < n; f++) {
    const planted = legs.filter((l) => l.leg && l.taper[f] >= 0.5);
    if (planted.length) raw[f] = Math.max(0, Math.min(...planted.map((l) => l.float[f])) - opts.deadbandCm);
  }
  fillGaps(raw);
  const lowered = ch[1] >= 0 ? gaussian(raw, 1, n, opts.smoothSeconds / dt) : new Float64Array(n);
  const loweredMax = extreme();
  for (let f = 0; f < n; f++) if (lowered[f] > 0.05) bump(loweredMax, lowered[f], f);

  // Where each ankle goes: down onto the floor while planted, with the body
  // between plants (never below the floor), and held still: the parts of the
  // foot on the floor do not move or turn about them; on a single point (heel
  // or toes) the foot can pivot.
  const targets = legs.map((l) => {
    const dy = new Float64Array(n), hx = new Float64Array(n), hz = new Float64Array(n), turn = new Float64Array(n);
    if (!l.leg) return { dy, hx, hz, turn, swivel: turn };
    const leg = l.leg;
    // Down onto the floor while planted, with the body between plants; and
    // never below the floor. A foot point flickering near the floor in the
    // capture would make that last part jump: it is smoothed over a few frames.
    const above = new Float64Array(n);
    for (let f = 0; f < n; f++) {
      dy[f] = l.taper[f] * -l.float[f] + (1 - l.taper[f]) * -lowered[f];
      above[f] = Math.max(0, -l.lowest[f] - dy[f]);
    }
    const lift = gaussian(above, 1, n, opts.smoothSeconds / dt / 12);
    for (let f = 0; f < n; f++) dy[f] += lift[f];
    const ankleAt = (f: number) => pointIn(tr, { joint: leg.ankle, end: false }, f);
    // How much a point is on the floor (and holds the foot still).
    const onFloor = (f: number, k: number) =>
      1 - smoothstep((pointIn(tr, leg.points[k], f)[1] + dy[f] - l.refs[k] - opts.groundCm) / (opts.liftCm - opts.groundCm));
    // A foot point (x, z) with the foot turned by `t` about the vertical through the ankle and moved by (x, z).
    const placed = (f: number, k: number, t: number, x: number, z: number): [number, number] => {
      const A = ankleAt(f), d = sub(pointIn(tr, leg.points[k], f), A);
      const c = Math.cos(t), sn = Math.sin(t);
      return [A[0] + c * d[0] + sn * d[2] + x, A[2] - sn * d[0] + c * d[2] + z];
    };
    let last = -1, lastX = 0, lastZ = 0, lastT = 0;
    for (const iv of l.plants) {
      // Swing from the last plant: ease from where it left the foot to no change.
      for (let f = last + 1; f < iv.start; f++) {
        const t = last < 0 ? 1 : smoothstep((f - last) / (iv.start - last));
        hx[f] = lastX * (1 - t);
        hz[f] = lastZ * (1 - t);
        turn[f] = lastT * (1 - t);
      }
      let x = 0, z = 0, t = 0;
      for (let f = iv.start; f <= iv.end; f++) {
        if (f > iv.start) {
          const w = leg.points.map((_, k) => onFloor(f, k) ** opts.holdPower);
          const ws = w.reduce((p, q) => p + q, 0);
          if (ws > 0.01) {
            // Where the parts on the floor were, and where they would be now.
            const was = leg.points.map((_, k) => placed(f - 1, k, t, x, z));
            const now = leg.points.map((_, k) => placed(f, k, t, x, z));
            const mean = (pts: [number, number][]) => [0, 1].map((i) => pts.reduce((sm, p, k) => sm + w[k] * p[i], 0) / ws);
            const [bx, bz] = mean(was), [ax, az] = mean(now);
            // The turn that best keeps them in place (weighted 2D fit); only
            // with two points down, since on one the foot can pivot.
            let sc = 0, ss = 0;
            leg.points.forEach((_, k) => {
              const px = now[k][0] - ax, pz = now[k][1] - az, qx = was[k][0] - bx, qz = was[k][1] - bz;
              sc += w[k] * (px * qx + pz * qz);
              ss += w[k] * (pz * qx - px * qz);
            });
            const two = leg.points.length >= 2 ? [...w].sort((p, q) => q - p)[1] : 0;
            t += two * Math.atan2(ss, sc);
            const turnedNow = leg.points.map((_, k) => placed(f, k, t, x, z));
            const [cx, cz] = mean(turnedNow);
            x += bx - cx;
            z += bz - cz;
          }
        }
        hx[f] = x;
        hz[f] = z;
        turn[f] = t;
      }
      last = iv.end;
      lastX = x;
      lastZ = z;
      lastT = t;
    }
    for (let f = last + 1; f < n; f++) {
      hx[f] = lastX;
      hz[f] = lastZ;
      turn[f] = lastT;
    }
    // Frame-to-frame noise in the fit of the turn would shake the knee, which
    // sits far from the hip-ankle line when the leg is folded: the knee turns
    // with the foot smoothly. The hold itself is left exact, or the foot would slide.
    const sigma = opts.smoothSeconds / dt / 2;
    return { dy, hx, hz, turn, swivel: gaussian(turn, 1, n, sigma) };
  });
  const ankleTarget = (i: number, f: number): Vec3 =>
    add(pointIn(tr, { joint: legs[i].leg!.ankle, end: false }, f), [targets[i].hx[f], targets[i].dy[f], targets[i].hz[f]]);

  // Move the pelvis sideways where a leg could not otherwise reach its foot:
  // folded as far as the knee goes, a leg cannot follow a foot held back, so
  // the body is held back with it.
  const shift = new Float64Array(n * 2);
  if (ch[0] >= 0 && ch[2] >= 0) {
    const span = legs.map((l) => {
      if (!l.leg) return null;
      const a0 = len(clip.joints[l.leg.knee].offset), b0 = len(clip.joints[l.leg.ankle].offset);
      return { min: legMinLength(clip, l.leg, opts) + opts.slackCm, max: a0 + b0 - opts.slackCm };
    });
    const solveShift = (f: number, sx: number, sz: number): [number, number] => {
      for (let it = 0; it < 8; it++) {
        let moved = false;
        legs.forEach((l, i) => {
          const sp = span[i];
          if (!l.leg || !sp) return;
          const H0 = pointIn(tr, { joint: l.leg.hip, end: false }, f);
          const d0 = len(sub(H0, pointIn(tr, { joint: l.leg.ankle, end: false }, f)));
          const g = sub(add(H0, [sx, -lowered[f], sz]), ankleTarget(i, f));
          const d = len(g), lo = Math.min(sp.min, d0), hi = Math.max(sp.max, d0);
          if (d >= lo - 1e-6 && d <= hi + 1e-6) return;
          const want = Math.min(hi, Math.max(lo, d));
          const hl = Math.hypot(g[0], g[2]);
          if (hl < 1e-6) return;
          const step = Math.sqrt(Math.max(0, want * want - g[1] * g[1])) - hl;
          sx += (g[0] / hl) * step;
          sz += (g[2] / hl) * step;
          moved = true;
        });
        if (!moved) break;
      }
      return [sx, sz];
    };
    for (let round = 0; round < 3; round++) {
      const rawShift = new Float64Array(n * 2);
      for (let f = 0; f < n; f++) rawShift.set(solveShift(f, shift[f * 2], shift[f * 2 + 1]), f * 2);
      shift.set(gaussian(rawShift, 2, n, opts.smoothSeconds / dt));
    }
  }

  const data = new Float64Array(clip.data);
  const out: BvhClip = { ...clip, data };
  for (let f = 0; f < n; f++) {
    const row = f * clip.channelCount;
    if (ch[0] >= 0) data[row + ch[0]] += shift[f * 2];
    if (ch[1] >= 0) data[row + ch[1]] -= lowered[f];
    if (ch[2] >= 0) data[row + ch[2]] += shift[f * 2 + 1];
  }
  const inPose = createPose(clip), pose = createPose(clip);
  const misses = legs.map(() => ({ frames: 0, miss: extreme() }));
  const up: Vec3 = [0, 1, 0];
  for (let f = 0; f < n; f++) {
    computePose(clip, f, inPose);
    computePose(out, f, pose);
    legs.forEach((l, i) => {
      if (!l.leg) return;
      const target = ankleTarget(i, f);
      if (len(sub(target, v3(pose.pos, l.leg.ankle))) < 1e-9 && Math.abs(targets[i].turn[f]) < 1e-12) return;
      const footRot = qmul(axisAngle(up, targets[i].turn[f]), q4(inPose.rot, l.leg.ankle));
      const miss = solveLeg(data, clip, f, pose, l.leg, target, footRot, targets[i].swivel[f], opts);
      if (miss > opts.toleranceCm / 2) {
        misses[i].frames++;
        bump(misses[i].miss, miss, f);
      }
    });
  }

  // How it went.
  const trOut = computeTrajectories(out);
  const reports: FootReport[] = legs.map((l, i) => {
    const r: FootReport = {
      foot: l.foot, status: l.leg ? "kept" : "noLeg", plants: l.plants.length,
      floatBefore: extreme(), floatAfter: extreme(), slideBefore: extreme(), slideAfter: extreme(),
      held: extreme(), turnHeld: extreme(), missFrames: misses[i].frames, miss: misses[i].miss, knee: extreme(),
    };
    if (!l.leg) return r;
    const before = plantStats(tr, l.leg, l.refs, l.plants, dt, opts);
    const after = plantStats(trOut, l.leg, l.refs, l.plants, dt, opts);
    r.floatBefore = before.float;
    r.slideBefore = before.slide;
    r.floatAfter = after.float;
    r.slideAfter = after.slide;
    for (let f = 0; f < n; f++) {
      if (l.taper[f] > 0) {
        bump(r.held, Math.hypot(targets[i].hx[f], targets[i].hz[f]), f);
        bump(r.turnHeld, Math.abs(targets[i].turn[f]) / RAD, f);
      }
      computePose(out, f, pose);
      bump(r.knee, kneeFlex(pose, l.leg) / RAD, f);
    }
    return r;
  });
  return { clip: out, feet: reports, lowered, loweredMax };
}

