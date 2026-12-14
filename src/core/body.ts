/**
 * Whole-body fit: lower and bend the body so the hands reach the object.
 *
 * Where a hand's grasp point is beyond its arm's reach (the object is lower,
 * further or wider than what the captured motion reached for), the body
 * squats deeper (the pelvis goes down, the knees bend, the feet stay where
 * they are) and the spine bends forward, by the least combination that brings
 * each holding hand's shoulder within reach. Both ease in before the hands
 * touch the object and out after they let go. The knees bend at most 155°
 * (or as far as the capture bends them) and the spine at most 35° more than
 * captured; what is still out of reach is reported.
 *
 * With two-hand grasps both hands hold the object for as long as the holding
 * hand does: a hand that joins late in the captured motion reaches for the
 * object together with the other one, and lets go with it.
 */
import type { Hand } from "./analysis";
import { handTrack, normalize, type Annotations, type Interval } from "./annotations";
import { ARM_IK, adaptArms, findArm, writeRotation, type Arm, type ArmResult, type ArmSetup, type Extreme } from "./armIk";
import type { BvhClip } from "./bvh";
import { objectToWorld, otherHand, shiftTrack, type ObjectTrack } from "./carry";
import { rotationOrder } from "./cleanup";
import type { AxisOrder } from "./euler";
import { FEET, findLeg, legMinLength, rootChannels, solveLeg, type Leg } from "./feet";
import { palmTarget, type GraspPlan } from "./grasp";
import type { Vec3 } from "./math";
import type { Rig } from "./rig";
import type { Surface } from "./surface";
import { cachedPose, computePose, createPose, poseCache, type Pose, type PoseCache } from "./skeleton";
import { RAD, add, axisAngle, bodyToWorld, envelope, fromTo, len, mul, q4, qinv, qmul, rot, smoothstep, sub, v3, type Q } from "./vec";

export const BODY = {
  /** The spine bends forward at most this much more than captured, degrees. */
  maxLeanDeg: 35,
  /** Costs: squatting this many cm deeper weighs as much as bending this many degrees more. */
  squatScaleCm: 15,
  leanScaleDeg: 20,
  /** Squat and lean ease in and out over about twice this around the frames that need them. */
  rampSeconds: 0.3,
  /** Where the squat meets what the knees allow, it rounds the corner over about this much, cm. */
  roomSoftCm: 1.5,
  /** The hands reach with the elbow bent at least this much, and this much short of that. */
  reachElbowDeg: 12,
  marginCm: 0.5,
};

// ---------- both hands together ----------

/**
 * For two-hand grasps, the hand that is not the holding one holds whenever
 * the holding one does. Returns the contacts to move the arms by and the
 * stretches added to each hand.
 */
export function syncHands(ann: Annotations, plan: GraspPlan, holder: Hand): { ann: Annotations; added: Record<Hand, Interval[]> } {
  const added: Record<Hand, Interval[]> = { left: [], right: [] };
  if (plan.hands !== 2) return { ann, added };
  const other = otherHand(holder);
  const mine = ann.contacts[handTrack(holder)], theirs = ann.contacts[handTrack(other)];
  if (!mine.length) return { ann, added };
  const merged = normalize([...theirs, ...mine], ann.frameCount);
  // What was added: the merged stretches minus the other hand's own.
  for (const iv of merged) {
    let f = iv.start;
    for (const t of theirs.filter((x) => x.end >= iv.start && x.start <= iv.end).sort((x, y) => x.start - y.start)) {
      if (t.start > f) added[other].push({ start: f, end: t.start - 1 });
      f = Math.max(f, t.end + 1);
    }
    if (f <= iv.end) added[other].push({ start: f, end: iv.end });
  }
  return { ann: { ...ann, contacts: { ...ann.contacts, [handTrack(other)]: merged } }, added };
}

// ---------- the spine ----------

interface Spine {
  /** Joints from just above the root up to where the arms branch off, each with its rotation channels. */
  joints: { joint: number; order: { order: AxisOrder; channels: number[] } }[];
}

function ancestors(clip: BvhClip, j: number): number[] {
  const out: number[] = [];
  for (let k = j; k >= 0; k = clip.joints[k].parent) out.unshift(k);
  return out;
}

/** The spine joints between the root and the joint both arms hang from. */
export function findSpine(clip: BvhClip, rig: Rig, arms: (Arm | null)[]): Spine | null {
  const tops = arms.filter((a): a is Arm => !!a).map((a) => ancestors(clip, a.shoulder));
  if (!tops.length) return null;
  let common = tops[0];
  for (const t of tops.slice(1)) {
    let k = 0;
    while (k < common.length && k < t.length && common[k] === t[k]) k++;
    common = common.slice(0, k);
  }
  // With one arm, stop two joints above its shoulder (below the clavicle).
  if (tops.length === 1) common = common.slice(0, Math.max(1, common.length - 2));
  const start = common.indexOf(rig.root);
  const path = common.slice(start + 1);
  const joints = path.map((j) => ({ joint: j, order: rotationOrder(clip, j) })).filter((x): x is Spine["joints"][number] => !!x.order);
  return joints.length ? { joints } : null;
}

/** World rotation and position of each spine joint, and of `points` above it, with the spine bent by `lean` about `axis`. */
function leanSpine(pose: Pose, spine: Spine, axis: Vec3, lean: number, points: Vec3[]): { rots: Q[]; points: Vec3[] } {
  const m = spine.joints.length;
  const rots: Q[] = [];
  let pos = v3(pose.pos, spine.joints[0].joint);
  let qPrev: Q = [0, 0, 0, 1];
  for (let k = 0; k < m; k++) {
    const j = spine.joints[k].joint;
    if (k > 0) pos = add(pos, rot(qPrev, sub(v3(pose.pos, j), v3(pose.pos, spine.joints[k - 1].joint))));
    const q = axisAngle(axis, (lean * (k + 1)) / m);
    rots.push(qmul(q, q4(pose.rot, j)));
    qPrev = q;
  }
  const top = spine.joints[m - 1].joint;
  const topPos = pos;
  const moved = points.map((p) => add(topPos, rot(qPrev, sub(p, v3(pose.pos, top)))));
  return { rots, points: moved };
}

// ---------- fitting ----------

export interface BodySetup {
  track: ObjectTrack;
  plan: GraspPlan;
  /** Contacts the hands hold by (after `syncHands`). */
  ann: Annotations;
  /** Body facing per frame (radians, 0 = +Z). */
  yaw: Float64Array;
  /** Extra distance each hand must reach in each frame (from an earlier pass that fell short). */
  extra?: Partial<Record<Hand, Float64Array>>;
}

export interface BodyReport {
  /** Squat deeper (cm) and spine bend (degrees) added at most, and when. */
  squat: Extreme;
  lean: Extreme;
  /** Frames where a hand's grasp point stays beyond reach even squatting and bending as far as allowed, and the largest gap. */
  shortFrames: number;
  short: Extreme;
  /** Largest knee bend, degrees. */
  knee: Extreme;
  /** Frames a foot cannot stay where it was (knee limit), and the largest miss. */
  footMissFrames: number;
  footMiss: Extreme;
}

export interface BodyResult {
  clip: BvhClip;
  report: BodyReport;
  /** Squat (cm) and lean (radians) per frame. */
  squat: Float64Array;
  lean: Float64Array;
}

const extreme = (): Extreme => ({ value: 0, frame: -1 });
const bump = (e: Extreme, v: number, f: number) => {
  if (v > e.value || e.frame < 0) {
    e.value = v;
    e.frame = f;
  }
};

/** How far the pelvis can go down before a leg folds past the knee limit, keeping its ankle where it is. */
function squatRoom(pose: Pose, legs: { leg: Leg; min: number }[]): number {
  let room = Infinity;
  for (const { leg, min } of legs) {
    const g = sub(v3(pose.pos, leg.hip), v3(pose.pos, leg.ankle));
    const lo = Math.min(min, len(g));
    const h2 = g[0] * g[0] + g[2] * g[2];
    room = Math.min(room, h2 >= lo * lo ? Math.max(0, g[1]) : Math.max(0, g[1] - Math.sqrt(lo * lo - h2)));
  }
  return room;
}

/** A copy of the clip with the body lowered and bent so the holding hands reach their grasp points. */
export function fitBody(clip: BvhClip, rig: Rig, setup: BodySetup, opts = BODY, poses?: PoseCache): BodyResult {
  const posed = poses && poses.clip === clip ? poses : null;
  const n = clip.frameCount, dt = clip.frameTime;
  const { track, plan, ann, yaw } = setup;
  const report: BodyReport = { squat: extreme(), lean: extreme(), shortFrames: 0, short: extreme(), knee: extreme(), footMissFrames: 0, footMiss: extreme() };
  const squat = new Float64Array(n), lean = new Float64Array(n);
  const hands = (["left", "right"] as Hand[]).map((hand) => ({
    hand,
    arm: findArm(clip, rig, hand),
    grasp: plan.grasps.find((g) => g.hand === hand) ?? null,
    ivs: ann.contacts[handTrack(hand)],
  })).filter((h) => h.arm && h.grasp);
  const spine = findSpine(clip, rig, [findArm(clip, rig, "left"), findArm(clip, rig, "right")]);
  const legs = (["leftFoot", "rightFoot"] as const).map((foot) => findLeg(clip, rig, foot)).filter((l): l is Leg => !!l)
    .map((leg) => ({ leg, min: legMinLength(clip, leg) + FEET.slackCm }));
  const yCh = rootChannels(clip, rig.root)[1];
  if (!hands.length || yCh < 0) return { clip, report, squat, lean };

  // What each frame needs where a hand holds.
  const needSquat = new Float64Array(n), needLean = new Float64Array(n);
  const buf = createPose(clip);
  const maxLean = opts.maxLeanDeg * RAD, step = RAD;
  for (let f = 0; f < n; f++) {
    const active = hands.filter((h) => h.ivs.some((iv) => f >= iv.start && f <= iv.end));
    if (!active.length) continue;
    const pose = posed ? cachedPose(posed, f) : computePose(clip, f, buf);
    const axis = bodyToWorld(yaw[f], [1, 0, 0]); // the body's left: bending about it leans forward
    const room = squatRoom(pose, legs);
    const needs = active.map((h) => {
      const arm = h.arm!;
      const a = len(clip.joints[arm.elbow].offset), b = len(clip.joints[arm.wrist].offset);
      const reach = Math.sqrt(a * a + b * b + 2 * a * b * Math.cos(opts.reachElbowDeg * RAD)) - opts.marginCm - (setup.extra?.[h.hand]?.[f] ?? 0);
      // The wrist's target with the palm on its grasp point, facing the surface.
      const T = objectToWorld(track, f, palmTarget(h.grasp!));
      const RW = q4(pose.rot, arm.wrist);
      const into = mul(rot(q4(track.rot, f), h.grasp!.normal), -1);
      const Rd = arm.palmNormal ? qmul(fromTo(rot(RW, arm.palmNormal), into), RW) : RW;
      return { S: v3(pose.pos, arm.shoulder), Wt: sub(T, rot(Rd, arm.palmRest)), reach };
    });
    let best: { s: number; t: number; cost: number; gap: number } | null = null;
    const tryLean = (t: number) => {
      const shoulders = spine ? leanSpine(pose, spine, axis, t, needs.map((x) => x.S)).points : needs.map((x) => x.S);
      // The least squat that brings every shoulder within reach at this bend.
      let s = 0, gap = 0;
      needs.forEach((x, i) => {
        const d = sub(x.Wt, shoulders[i]);
        const h2 = d[0] * d[0] + d[2] * d[2];
        if (h2 > x.reach * x.reach) {
          s = Math.max(s, -d[1]); // as low as the target, the closest it gets
          gap = Math.max(gap, Math.sqrt(h2) - x.reach);
        } else {
          s = Math.max(s, -d[1] - Math.sqrt(x.reach * x.reach - h2));
        }
      });
      if (s > room) {
        // Squat as far as the knees allow; what is left is a gap.
        needs.forEach((x, i) => {
          const d = add(sub(x.Wt, shoulders[i]), [0, room, 0]);
          gap = Math.max(gap, len(d) - x.reach);
        });
        s = room;
      }
      const cost = (s / opts.squatScaleCm) ** 2 + (t / RAD / opts.leanScaleDeg) ** 2;
      if (!best || gap < best.gap - 0.05 || (Math.abs(gap - best.gap) <= 0.05 && cost < best.cost)) best = { s, t, cost, gap };
    };
    // Every 5 degrees, then each degree around the best.
    const coarse = 5 * step, steps = Math.round(maxLean / step);
    if (!spine) tryLean(0);
    else {
      for (let k = 0; k * 5 <= steps; k++) tryLean(k * coarse);
      const at = Math.round(best!.t / step);
      for (let k = Math.max(0, at - 4); k <= Math.min(steps, at + 4); k++) if (k % 5) tryLean(k * step);
    }
    needSquat[f] = best!.s;
    needLean[f] = best!.t;
    if (best!.gap > ARM_IK.toleranceCm / 2) {
      report.shortFrames++;
      bump(report.short, best!.gap, f);
    }
  }

  // Ease in and out, and never squat past what the knees allow.
  const ramp = Math.max(1, Math.round(opts.rampSeconds / dt));
  squat.set(envelope(needSquat, ramp));
  lean.set(spine ? envelope(needLean, ramp) : new Float64Array(n));
  for (let f = 0; f < n; f++) {
    if (squat[f] < 1e-4) squat[f] = 0;
    if (lean[f] < 1e-6) lean[f] = 0;
  }

  const data = new Float64Array(clip.data);
  const out: BvhClip = { ...clip, data };
  const inBuf = createPose(clip), outPose = createPose(clip);
  for (let f = 0; f < n; f++) {
    if (squat[f] === 0 && lean[f] === 0) continue;
    const inPose = posed ? cachedPose(posed, f) : computePose(clip, f, inBuf);
    const room = squatRoom(inPose, legs);
    // Never past what the knees allow; a soft minimum, so the pelvis does not
    // kink where the squat starts following that limit.
    const k = opts.roomSoftCm, lo = Math.min(squat[f], room);
    squat[f] = Math.max(0, lo - k * Math.log1p(Math.exp(-Math.abs(squat[f] - room) / k)));
    data[f * clip.channelCount + yCh] -= squat[f];
    if (spine && lean[f] > 0) {
      const axis = bodyToWorld(yaw[f], [1, 0, 0]);
      const { rots } = leanSpine(inPose, spine, axis, lean[f], []);
      const parent = clip.joints[spine.joints[0].joint].parent;
      let prev: Q = parent >= 0 ? q4(inPose.rot, parent) : [0, 0, 0, 1];
      spine.joints.forEach((sj, k) => {
        writeRotation(data, clip, f, sj.joint, sj.order, qmul(qinv(prev), rots[k]));
        prev = rots[k];
      });
    }
    // Feet stay where they were.
    computePose(out, f, outPose);
    for (const { leg } of legs) {
      const miss = solveLeg(data, clip, f, outPose, leg, v3(inPose.pos, leg.ankle), q4(inPose.rot, leg.ankle));
      if (miss > FEET.toleranceCm / 2) {
        report.footMissFrames++;
        bump(report.footMiss, miss, f);
      }
    }
    bump(report.squat, squat[f], f);
    bump(report.lean, lean[f] / RAD, f);
  }
  for (let f = 0; f < n; f++) {
    if (squat[f] === 0) continue;
    computePose(out, f, outPose);
    for (const { leg } of legs) {
      const S = v3(outPose.pos, leg.hip), E = v3(outPose.pos, leg.knee), W = v3(outPose.pos, leg.ankle);
      const u = sub(E, S), v = sub(W, E);
      bump(report.knee, Math.acos(Math.max(-1, Math.min(1, (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]) / (len(u) * len(v))))) / RAD, f);
    }
  }
  return { clip: out, report, squat, lean };
}

// ---------- the whole adaptation ----------

export const AVOID = {
  /** Hands kept this far out of the object while reaching for it or letting go, and the object this far from the legs and torso. */
  marginCm: 1,
  /** The push out eases in and out over about twice this. */
  rampSeconds: 0.15,
  passes: 3,
};

export interface AdaptSetup extends ArmSetup {
  /** Body facing per frame. */
  yaw: Float64Array;
  /** Squat and bend the body so the hands reach. */
  fit: boolean;
  /** Keep the hands out of the object while reaching and letting go, and the object clear of the legs and torso while held. */
  avoid: boolean;
}

export type BodyPart = "leftLeg" | "rightLeg" | "torso";

export interface AdaptResult {
  /** The object's path, moved forward where it would go into the body. */
  track: ObjectTrack;
  /** How far the object was moved forward, at most, and when. */
  moved: Extreme;
  fit: BodyResult | null;
  arms: ArmResult;
  /** How far each hand was pushed out of the object in each frame, cm. */
  push: Record<Hand, Float64Array>;
  /** The deepest a leg or the torso (the skeleton's bones) goes into the object, after moving it. */
  bodyInside: Extreme & { part: BodyPart | null };
  /** How far a collarbone turns to reach further, degrees, at most, and when. */
  collar: Extreme;
}

export interface BodyInside {
  /** The deepest a leg or the torso goes into the object. */
  worst: Extreme & { part: BodyPart | null };
  /** Per frame: how far the object would have to move forward (away from the body) to clear them, cm. */
  clear: Float64Array;
}

/**
 * How far the legs and torso (the bones, every few cm along them) go into
 * the object. The arms are checked by the arm IK.
 */
export function bodyInside(clip: BvhClip, rig: Rig, track: ObjectTrack, surface: Surface, size: Vec3, yaw: Float64Array, poses?: PoseCache): BodyInside {
  const posed = poses && poses.clip === clip ? poses : null;
  const n = clip.frameCount;
  const worst: Extreme & { part: BodyPart | null } = { value: 0, frame: -1, part: null };
  const clear = new Float64Array(n);
  const chains: { part: BodyPart; joints: number[] }[] = [];
  for (const [part, foot] of [["leftLeg", "leftFoot"], ["rightLeg", "rightFoot"]] as const) {
    const leg = findLeg(clip, rig, foot);
    if (leg) chains.push({ part, joints: [leg.hip, leg.knee, leg.ankle, ...(leg.points[1] && !leg.points[1].end ? [leg.points[1].joint] : [])] });
  }
  const torso: number[] = [];
  for (let j = rig.head; j >= 0; j = clip.joints[j].parent) torso.unshift(j);
  if (torso.length > 1) chains.push({ part: "torso", joints: torso });
  const [w0, h0, d0] = size;
  const inBox = (p: Vec3) => Math.abs(p[0]) <= w0 / 2 && p[1] >= 0 && p[1] <= h0 && Math.abs(p[2]) <= d0 / 2;
  const centre: Vec3 = [0, h0 / 2, 0];
  const radius = len(size) / 2;
  const buf = createPose(clip);
  const stepCm = 3;
  for (let f = 0; f < n; f++) {
    const pose = posed ? cachedPose(posed, f) : computePose(clip, f, buf);
    const qObj = q4(track.rot, f), pObj = v3(track.pos, f), qInv = qinv(qObj);
    const C = objectToWorld(track, f, centre);
    const back = rot(qInv, bodyToWorld(yaw[f], [0, 0, -1]));
    for (const c of chains) {
      for (let k = 1; k < c.joints.length; k++) {
        const A = v3(pose.pos, c.joints[k - 1]), B = v3(pose.pos, c.joints[k]);
        // Skip bones nowhere near the object.
        const AB = sub(B, A), l2 = Math.max(1e-9, AB[0] * AB[0] + AB[1] * AB[1] + AB[2] * AB[2]);
        const u = Math.max(0, Math.min(1, ((C[0] - A[0]) * AB[0] + (C[1] - A[1]) * AB[1] + (C[2] - A[2]) * AB[2]) / l2));
        if (len(sub(add(A, mul(AB, u)), C)) > radius) continue;
        const steps = Math.max(1, Math.ceil(len(sub(B, A)) / stepCm));
        for (let i = 0; i <= steps; i++) {
          const local = rot(qInv, sub(add(A, mul(sub(B, A), i / steps)), pObj));
          if (!inBox(local) || !surface.inside(local)) continue;
          const depth = surface.closestPoint(local, centre).distance;
          if (depth > worst.value) Object.assign(worst, { value: depth, frame: f, part: c.part });
          // Out through the back of the object, toward the body.
          const exit = surface.raycast(local, back);
          clear[f] = Math.max(clear[f], exit ? exit.distance : depth);
        }
      }
    }
  }
  return { worst, clear };
}

/**
 * Fit the body (if asked), move the arms onto the grasp points, and push the
 * hands out of the object where they pass through it. Where a hand still
 * falls short after the first fit, the body is fitted again asking that much
 * more of it.
 */
export function adaptBody(clip: BvhClip, rig: Rig, setup: AdaptSetup): AdaptResult {
  const n = clip.frameCount;
  const tol = ARM_IK.toleranceCm / 2;
  // Each motion's poses are computed once and shared by the passes below.
  const inPoses = poseCache(clip);
  let fitPoses: PoseCache = inPoses;
  const fitFor = (track: ObjectTrack, extra?: Partial<Record<Hand, Float64Array>>) => {
    const fit = setup.fit ? fitBody(clip, rig, { track, plan: setup.plan, ann: setup.ann, yaw: setup.yaw, extra }, BODY, inPoses) : null;
    fitPoses = fit ? poseCache(fit.clip) : inPoses;
    return fit;
  };
  const insideOf = (_fit: BodyResult | null, track: ObjectTrack) =>
    bodyInside(fitPoses.clip, rig, track, setup.surface, setup.size, setup.yaw, fitPoses);

  // The legs and torso do not depend on the arms: settle the body and the
  // object's path first.
  let track = setup.track;
  let fit = fitFor(track);
  let inside = insideOf(fit, track);
  const moved: Extreme = { value: 0, frame: -1 };
  const hold = track.hold;
  if (setup.avoid && hold && inside.worst.value > 0) {
    // Move the object forward (while held, and where it rests at the grab and
    // release) as far as it has to go to clear the legs and torso, eased.
    const need = new Float64Array(n);
    for (let f = 0; f < n; f++) {
      if (inside.clear[f] <= 0) continue;
      const g = Math.max(hold.start, Math.min(hold.end, f));
      need[g] = Math.max(need[g], inside.clear[f] + AVOID.marginCm);
    }
    const push = envelope(need, Math.max(1, Math.round(BODY.rampSeconds / clip.frameTime)));
    for (let f = hold.start; f <= hold.end; f++) if (push[f] > moved.value) Object.assign(moved, { value: push[f], frame: f });
    track = shiftTrack(track, setup.yaw, push);
    fit = fitFor(track);
    inside = insideOf(fit, track);
  }

  // The arms; where a hand is still short, ask that much more of the body.
  const armSetup: ArmSetup = { ...setup, track };
  let base = fit?.clip ?? clip;
  let arms = adaptArms(base, rig, armSetup, ARM_IK, fitPoses);
  if (fit) {
    const extra: Partial<Record<Hand, Float64Array>> = {};
    let any = false;
    for (const h of ["left", "right"] as Hand[]) {
      const e = new Float64Array(n);
      for (let f = 0; f < n; f++) if (arms.short[h][f] > tol) { e[f] = arms.short[h][f] + tol; any = true; }
      extra[h] = e;
    }
    if (any) {
      fit = fitFor(track, extra);
      base = fit!.clip;
      arms = adaptArms(base, rig, armSetup, ARM_IK, fitPoses);
      inside = insideOf(fit, track);
    }
  }

  // Still short with the body as low and bent as it goes: the collarbone
  // swings the shoulder towards the target, eased like the squat.
  const collar: Record<Hand, Float64Array> = { left: new Float64Array(n), right: new Float64Array(n) };
  const collarTurn: Extreme = { value: 0, frame: -1 };
  const collarRamp = Math.max(1, Math.round(BODY.rampSeconds / clip.frameTime));
  for (let pass = 0; pass < 2; pass++) {
    let any = false;
    for (const h of ["left", "right"] as Hand[]) {
      const arm = findArm(base, rig, h);
      if (!arm?.collar) continue;
      const need = new Float64Array(n);
      for (let f = 0; f < n; f++) {
        if (arms.short[h][f] <= tol) continue;
        need[f] = (arms.short[h][f] + ARM_IK.collarSlackCm) / arm.collar.length;
        any = true;
      }
      if (!need.some((x) => x > 0)) continue;
      const more = envelope(need, collarRamp);
      for (let f = 0; f < n; f++) collar[h][f] = Math.min(ARM_IK.collarMaxDeg * RAD, collar[h][f] + more[f]);
    }
    if (!any) break;
    armSetup.collar = collar;
    arms = adaptArms(base, rig, armSetup, ARM_IK, fitPoses);
  }
  for (let f = 0; f < n; f++) {
    const deg = Math.max(collar.left[f], collar.right[f]) / RAD;
    if (deg > collarTurn.value) Object.assign(collarTurn, { value: deg, frame: f });
  }

  // Hands out of the object while reaching for it and letting go.
  const push: Record<Hand, Float64Array> = { left: new Float64Array(n), right: new Float64Array(n) };
  if (setup.avoid) {
    const ramp = Math.max(1, Math.round(AVOID.rampSeconds / clip.frameTime));
    for (let pass = 0; pass < AVOID.passes; pass++) {
      let any = false;
      for (const h of ["left", "right"] as Hand[]) {
        const need = new Float64Array(n);
        for (let f = 0; f < n; f++) if (arms.pierce[h][f] > 0) { need[f] = arms.pierce[h][f] + AVOID.marginCm; any = true; }
        if (!need.some((x) => x > 0)) continue;
        const more = envelope(need, ramp);
        // Never while holding: fade out as the hand closes in on its grasp point.
        for (let f = 0; f < n; f++) push[h][f] += more[f] * smoothstep((1 - arms.weight[h][f]) / 0.35);
      }
      if (!any) break;
      arms = adaptArms(base, rig, { ...armSetup, push }, ARM_IK, fitPoses);
    }
  }
  return { track, moved, fit, arms, push, bodyInside: inside.worst, collar: collarTurn };
}
