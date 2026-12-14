/**
 * Arm IK: moves each hand that holds the object onto its grasp point.
 *
 * While a hand touches the object (its contact bars on the timeline), its
 * palm is moved to its grasp's palm target on the moving object, and the hand
 * is turned so the palm faces the surface. Every frame and every arm is solved
 * on its own, from the captured pose of that frame, so nothing drifts:
 *
 * - Hand: the smallest turn that makes the palm face the surface, so the
 *   fingers keep pointing about where they did. The fingers straighten (to
 *   the skeleton's rest pose) so the hand lies flat on the surface: captured
 *   finger angles are rough (CMU clips bend them backwards by up to 60°).
 * - Elbow: bent about its own hinge axis (measured from the capture) to give
 *   the shoulder-to-wrist distance the target needs.
 * - Shoulder: swings the arm to point at the target, keeping the elbow on the
 *   side it was on.
 *
 * The change eases in over 0.3 s before the hand touches the object, and out
 * over 0.3 s after it lets go. While easing, the hand keeps its captured
 * motion, shifted by part of the move it needs at the touch (or the release),
 * so it reaches the object at the speed it reached the original one.
 *
 * Limits: the elbow bends at most 150° and never locks straight. The wrist
 * bends at most 80° from the forearm line (or as far as the capture already
 * bends it): first the hand turns about the palm normal, which keeps the palm
 * on the surface; only if that is not enough does the palm tilt off it. The
 * forearm turns at most 90° either way from neutral (palm facing the body's
 * middle with the elbow bent), measured and reported.
 *
 * Only the shoulder, elbow and wrist joints of the holding arms change. A hand
 * whose target is beyond the arm's reach stops short, and the report says by
 * how much: bending or lowering the body to reach further is milestone 5.
 */
import type { Hand } from "./analysis";
import { handTrack, type Annotations, type Interval } from "./annotations";
import type { BvhClip } from "./bvh";
import { CARRY, objectToWorld, type ObjectTrack } from "./carry";
import { localRotations, rotationOrder } from "./cleanup";
import { quatToEulerNear, type AxisOrder } from "./euler";
import { GRASP, palmTarget, type GraspPlan } from "./grasp";
import type { Vec3 } from "./math";
import type { PointRef, Rig } from "./rig";
import { cachedPose, computePose, createPose, type Pose, type PoseCache } from "./skeleton";
import type { Surface } from "./surface";
import {
  RAD, add, angle, at, axisAngle, clamp, cross, dot, fromTo, len, lerp3, mul, nlerp, norm, perp, q4, qinv, qmul, rot,
  signedAngle, smoothstep, sub, v3, type Q,
} from "./vec";

export const ARM_IK = {
  blendSeconds: 0.3,
  /**
   * Letting go, the hand stays on the grasp point by the contact weight to
   * this power (weight 1 to 0 over the blend), so it leaves at the object's
   * speed and is back on the captured path soon after.
   */
  releasePower: 6,
  /**
   * Where a hand is still out of reach with the body squatting and bending as
   * far as it goes, the collarbone turns up to this far, degrees, swinging the
   * shoulder towards the target, and enough more for this much slack, cm.
   */
  collarMaxDeg: 25,
  collarSlackCm: 1,
  elbowMaxFlexDeg: 150,
  /** The elbow never straightens beyond this (a locked straight arm has no stable solution). */
  elbowMinFlexDeg: 1,
  wristMaxBendDeg: 80,
  /** Forearm rotation from neutral, either way (pronation, supination). Measured, not enforced. */
  forearmMaxTurnDeg: 90,
  /** Frames where the elbow bends at least this much tell its hinge axis. */
  hingeFlexDeg: 20,
  /** Upper arm and forearm: the first two segments up from the hand longer than this. */
  minSegmentCm: 12,
  /** A palm this close to its target counts as on it. */
  toleranceCm: 0.5,
  /** Passes when tilting the palm to keep the wrist within its limit. */
  iterations: 4,
};

// ---------- finding the arm ----------

export interface Arm {
  hand: Hand;
  shoulder: number;
  elbow: number;
  wrist: number;
  /** The rig's hand joint and fingertip: the palm centre is halfway between them. */
  handJoint: number;
  tip: PointRef;
  thumb: PointRef | null;
  /** Along the hand towards the fingertip, in the wrist joint's frame. */
  along: Vec3;
  /** Out of the palm, in the wrist joint's frame; null when there is no thumb to tell the palm side. */
  palmNormal: Vec3 | null;
  /** Elbow hinge axis in the upper arm's (shoulder joint's) frame; the elbow bends positively about it. */
  hinge: Vec3;
  orders: Record<"shoulder" | "elbow" | "wrist", { order: AxisOrder; channels: number[] }>;
  /** Finger joints between the wrist and the fingertip, straightened while the hand holds. */
  fingers: { joint: number; order: { order: AxisOrder; channels: number[] } }[];
  /** The palm centre with straight fingers, in the wrist joint's frame. */
  palmRest: Vec3;
  /** The collarbone above the shoulder, which can swing it towards a target out of reach; `length` from it to the shoulder, cm. */
  collar: { joint: number; order: { order: AxisOrder; channels: number[] }; length: number } | null;
}

/** A point below `from` in the rest pose, in `from`'s frame. Null if it is not below `from`. */
function restFrom(clip: BvhClip, from: number, ref: PointRef): Vec3 | null {
  const J = clip.joints;
  let p: Vec3 = ref.end && J[ref.joint].endSite ? [...J[ref.joint].endSite!] : [0, 0, 0];
  for (let j = ref.joint; j !== from; j = J[j].parent) {
    if (j < 0) return null;
    p = add(p, J[j].offset);
  }
  return p;
}

/** The thumb's tip: the furthest point in the first chain below `wrist` named like a thumb. */
function thumbOf(clip: BvhClip, wrist: number): PointRef | null {
  const J = clip.joints;
  const find = (j: number): number => {
    for (const c of J[j].children) {
      if (/thumb/i.test(J[c].name)) return c;
      const r = find(c);
      if (r >= 0) return r;
    }
    return -1;
  };
  const top = find(wrist);
  if (top < 0) return null;
  let best: PointRef | null = null, bestLen = -1;
  const walk = (j: number) => {
    for (const r of J[j].endSite ? [{ joint: j, end: true }, { joint: j, end: false }] : [{ joint: j, end: false }]) {
      const l = len(restFrom(clip, wrist, r) ?? [0, 0, 0]);
      if (l > bestLen) { bestLen = l; best = r; }
    }
    J[j].children.forEach(walk);
  };
  walk(top);
  return best;
}

/**
 * A limb's hinge axis (elbow, knee) in the frame of the joint above it,
 * averaged over frames where the hinge is clearly bent.
 */
export function hingeAxis(clip: BvhClip, elbow: number, wrist: number, opts = ARM_IK): Vec3 {
  const u = clip.joints[elbow].offset, w = clip.joints[wrist].offset;
  const lE = localRotations(clip, elbow);
  let sum: Vec3 = [0, 0, 0];
  for (let f = 0; f < clip.frameCount; f++) {
    const v = rot(lE.subarray(f * 4, f * 4 + 4), w);
    if (angle(u, v) > opts.hingeFlexDeg * RAD) sum = add(sum, norm(cross(u, v)));
  }
  if (len(sum) > 1e-6) return norm(sum);
  // Never clearly bent: assume the forearm bends forward (+Z).
  const guess = cross(u, [0, 0, 1]);
  return len(guess) > 1e-6 ? norm(guess) : [1, 0, 0];
}

/**
 * The three joints of a limb above `from` (a hand or foot joint): the first
 * joint whose own bone and whose parent's bone are both longer than
 * `minSegmentCm` is the wrist (ankle), its parent the elbow (knee), and that
 * one's parent the shoulder (hip).
 */
export function limbChain(clip: BvhClip, from: number, minSegmentCm = ARM_IK.minSegmentCm): { shoulder: number; elbow: number; wrist: number } | null {
  const J = clip.joints;
  const L = (j: number) => len(J[j].offset);
  for (let w = from; w > 0; w = J[w].parent) {
    const e = J[w].parent, s = e > 0 ? J[e].parent : -1;
    if (s < 0) break;
    if (L(w) > minSegmentCm && L(e) > minSegmentCm) return { shoulder: s, elbow: e, wrist: w };
  }
  return null;
}

/** Shoulder, elbow and wrist joints of one arm, and the hand's shape, or null if the rig does not have them. */
export function findArm(clip: BvhClip, rig: Rig, hand: Hand, opts = ARM_IK): Arm | null {
  const handJoint = hand === "left" ? rig.leftHand : rig.rightHand;
  const tip = hand === "left" ? rig.leftTip : rig.rightTip;
  if (handJoint < 0 || !tip) return null;
  const J = clip.joints;
  const chain = limbChain(clip, handJoint, opts.minSegmentCm);
  if (!chain) return null;
  const shoulder = rotationOrder(clip, chain.shoulder), elbow = rotationOrder(clip, chain.elbow), wrist = rotationOrder(clip, chain.wrist);
  if (!shoulder || !elbow || !wrist) return null;
  const tipRest = restFrom(clip, chain.wrist, tip);
  if (!tipRest || len(tipRest) < 1) return null;
  const along = norm(tipRest);
  const thumb = thumbOf(clip, chain.wrist);
  let palmNormal: Vec3 | null = null;
  const thumbRest = thumb ? restFrom(clip, chain.wrist, thumb) : null;
  if (thumbRest && len(perp(thumbRest, along)) > 0.5) {
    const t = norm(perp(thumbRest, along));
    // Fingers forward, palm down: the thumb is towards the body's middle.
    palmNormal = hand === "right" ? cross(t, along) : cross(along, t);
  }
  const fingers: Arm["fingers"] = [];
  for (let j = tip.joint; j !== chain.wrist && j > 0; j = J[j].parent) {
    const o = rotationOrder(clip, j);
    if (o) fingers.unshift({ joint: j, order: o });
  }
  const handRest = restFrom(clip, chain.wrist, { joint: handJoint, end: false }) ?? [0, 0, 0];
  // A collarbone: the shoulder's parent, with rotations, carrying only this
  // arm, some way from the shoulder (CMU lclavicle, Mixamo LeftShoulder).
  const c = J[chain.shoulder].parent, collarOrder = c >= 0 ? rotationOrder(clip, c) : null;
  const collarLength = len(J[chain.shoulder].offset);
  const collar = c >= 0 && J[c].parent >= 0 && collarOrder && J[c].children.length === 1 && collarLength >= 5
    ? { joint: c, order: collarOrder, length: collarLength } : null;
  return {
    hand, ...chain, handJoint, tip, thumb, along, palmNormal,
    hinge: hingeAxis(clip, chain.elbow, chain.wrist, opts),
    orders: { shoulder, elbow, wrist },
    fingers,
    palmRest: lerp3(handRest, tipRest, CARRY.palmAlong),
    collar,
  };
}

// ---------- solving one arm in one frame ----------

export interface ArmPose {
  /** World rotations of the shoulder, elbow and wrist joints, and the elbow and wrist positions. */
  RS: Q;
  RE: Q;
  E: Vec3;
  W: Vec3;
  /** How far the wrist target is beyond what the arm can do (too far, or too close to the shoulder), cm. */
  short: number;
}

/**
 * Bend the elbow and swing the shoulder so the wrist reaches `Wt` (or as near
 * as the arm allows). `S, E, W` and `RS, RE` are the captured pose, `n` the
 * hinge axis in world space.
 */
export function twoBone(S: Vec3, E: Vec3, W: Vec3, RS: Q, RE: Q, n: Vec3, Wt: Vec3, opts = ARM_IK): ArmPose {
  const u = sub(E, S), v = sub(W, E);
  const a = len(u), b = len(v);
  const flex0 = Math.atan2(dot(n, cross(u, v)), dot(u, v));
  // Never bend or straighten past the limits, nor force a captured pose back inside them.
  const lo = Math.min(opts.elbowMinFlexDeg * RAD, flex0), hi = Math.max(opts.elbowMaxFlexDeg * RAD, flex0);
  const dT = sub(Wt, S);
  const dist = len(dT);
  const reach = (phi: number) => len(add(u, rot(axisAngle(n, phi - flex0), v)));
  const want = clamp(dist, reach(hi), reach(lo));
  // Law of cosines, then a few Newton steps in case the elbow is not an exact hinge.
  let phi = Math.acos(clamp((want * want - a * a - b * b) / (2 * a * b), -1, 1));
  phi = clamp(phi, lo, hi);
  for (let k = 0; k < 4; k++) {
    const r = reach(phi) - want;
    if (Math.abs(r) < 1e-5) break;
    const d = (reach(phi + 1e-4) - reach(phi)) / 1e-4;
    if (Math.abs(d) < 1e-9) break;
    phi = clamp(phi - r / d, lo, hi);
  }
  const Qe = axisAngle(n, phi - flex0);
  const W1 = add(u, rot(Qe, v)); // wrist relative to the shoulder, after bending
  let Q: Q = [0, 0, 0, 1];
  if (dist > 1e-6) {
    const ax1 = norm(W1), axT = mul(dT, 1 / dist);
    Q = fromTo(ax1, axT);
    // Swivel about the shoulder-wrist line so the elbow stays on its side.
    const side = norm(cross(ax1, n));
    const keep = perp(side, axT);
    if (len(keep) > 1e-3) Q = qmul(axisAngle(axT, signedAngle(rot(Q, side), norm(keep), axT)), Q);
  }
  const QE = qmul(Q, Qe);
  const E1 = add(S, rot(Q, u));
  return { RS: qmul(Q, RS), RE: qmul(QE, RE), E: E1, W: add(E1, rot(QE, v)), short: Math.abs(dist - want) };
}

/**
 * Forearm rotation from neutral, radians: 0 with the palm facing the body's
 * middle (along the elbow's hinge axis), positive turning the palm down
 * (pronation), negative up (supination).
 */
function forearmTurn(arm: Arm, RS: Q, E: Vec3, W: Vec3, RW: Q): number {
  const d = norm(sub(W, E));
  const medial = mul(rot(RS, arm.hinge), arm.hand === "right" ? -1 : 1);
  const r = signedAngle(norm(perp(medial, d)), norm(perp(rot(RW, arm.palmNormal!), d)), d);
  return arm.hand === "right" ? -r : r;
}

/** Write a joint's local rotation into a frame's channels, as the Euler angles nearest the clip's own. */
export function writeRotation(data: Float64Array, clip: BvhClip, f: number, joint: number, o: { order: AxisOrder; channels: number[] }, q: Q) {
  const row = f * clip.channelCount + clip.joints[joint].channelOffset;
  const ref = o.channels.map((c) => clip.data[row + c]);
  const angles = quatToEulerNear(q, o.order, ref);
  o.channels.forEach((c, k) => (data[row + c] = angles[k]));
}

// ---------- the whole clip ----------

export interface ArmSetup {
  track: ObjectTrack;
  plan: GraspPlan;
  ann: Annotations;
  surface: Surface;
  /** Object bounding box (width, height, depth), bottom centre at the origin. */
  size: Vec3;
  floorY: number;
  /** Move each hand this far (cm) out along its grasp's surface normal in each frame, to keep it out of the object. */
  push?: Partial<Record<Hand, Float64Array>>;
  /** Turn each arm's collarbone this far (radians) in each frame, swinging the shoulder towards the hand's target. */
  collar?: Partial<Record<Hand, Float64Array>>;
}

/** The largest value of something and the frame it happens in (-1: never measured). */
export interface Extreme {
  value: number;
  frame: number;
}

export type HandPart = "forearm" | "hand" | "fingers";

export interface HandReport {
  hand: Hand;
  /** "unused": the grasp does not use this hand. "noArm": its shoulder, elbow and wrist were not found. */
  status: "moved" | "unused" | "noArm";
  /** Frames the hand holds the object (its contact bars). */
  holdFrames: number;
  /** Palm to its target while holding, where the arm can reach it. */
  reach: Extreme;
  /** Frames holding where the target is beyond the arm's reach, and the largest gap left there. */
  outOfReach: number;
  shortBy: Extreme;
  /** How far the palm is from resting on the surface (palm offset off it) while holding, where the arm can reach. */
  surface: Extreme;
  /** How far the palm slides over the object during one hold, where the arm can reach. */
  slip: Extreme;
  /** Angle between the palm's normal and the direction into the surface while holding, degrees. */
  palmAngle: Extreme;
  /** Deepest point of the hand or forearm inside the object while holding it. */
  inside: Extreme & { part: HandPart | null };
  /** The same while reaching for it or letting go (easing in and out). */
  insideNear: Extreme & { part: HandPart | null };
  /** The same while the IK leaves the hand where the capture has it. */
  insideElsewhere: Extreme & { part: HandPart | null };
  /** Deepest point of the hand below the floor while the IK moves it (beyond where the capture has it). */
  belowFloor: Extreme;
  /**
   * Largest elbow bend, wrist bend (from the forearm line) and forearm
   * rotation from neutral (either way), degrees, while moved.
   */
  elbow: Extreme;
  wristBend: Extreme;
  forearmTurn: Extreme;
  /** Frames where a joint is past its limit (and past where the capture has it), and the first such. */
  limitFrames: number;
  limitFirst: Extreme & { joint: "elbow" | "wrist" | "forearm" | null };
  /** Largest change of the palm's position from the input motion. */
  moved: Extreme;
}

export interface ArmResult {
  clip: BvhClip;
  hands: HandReport[];
  /** How much the IK moves each hand in each frame, 0 to 1. */
  weight: Record<Hand, Float64Array>;
  /** Per frame: how far each hand's target is beyond reach, and how deep the hand or forearm is inside the object while not holding it, cm. */
  short: Record<Hand, Float64Array>;
  pierce: Record<Hand, Float64Array>;
}

/**
 * 1 while in an interval, easing to 0 over `blend` frames on either side.
 * `anchor` is the frame of the nearest interval each frame eases towards
 * (the frame itself inside an interval, -1 where the weight is 0).
 */
export function contactWeights(ivs: Interval[], frames: number, blend: number): { weight: Float64Array; anchor: Int32Array } {
  const weight = new Float64Array(frames);
  const anchor = new Int32Array(frames).fill(-1);
  for (const iv of ivs) {
    for (let f = Math.max(0, iv.start - blend); f <= Math.min(frames - 1, iv.end + blend); f++) {
      const out = f < iv.start ? iv.start - f : f > iv.end ? f - iv.end : 0;
      const w = smoothstep(1 - out / (blend + 1));
      if (w > weight[f]) {
        weight[f] = w;
        anchor[f] = clamp(f, iv.start, iv.end);
      }
    }
  }
  return { weight, anchor };
}

/** Which way the palm faces in a frame, in the actor's frame (x left, y up, z forward, at facing `yaw`), or null without a known palm side. */
export function palmFacing(clip: BvhClip, arm: Arm | null, frame: number, yaw: number): Vec3 | null {
  if (!arm?.palmNormal) return null;
  const pose = computePose(clip, frame);
  const p = rot(q4(pose.rot, arm.wrist), arm.palmNormal);
  const c = Math.cos(-yaw), s = Math.sin(-yaw);
  return [c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2]];
}

const extreme = (): Extreme => ({ value: 0, frame: -1 });
const bump = (e: Extreme, v: number, f: number) => {
  if (v > e.value || e.frame < 0) {
    e.value = v;
    e.frame = f;
  }
};

/** A copy of the clip with the holding hands moved onto their grasp points, and how well that worked. */
export function adaptArms(clip: BvhClip, rig: Rig, setup: ArmSetup, opts = ARM_IK, poses?: PoseCache): ArmResult {
  const { track, plan, ann, surface, size, floorY } = setup;
  const posed = poses && poses.clip === clip ? poses : null;
  const n = clip.frameCount;
  const blend = Math.max(1, Math.round(opts.blendSeconds / clip.frameTime));
  const data = new Float64Array(clip.data);
  const out: BvhClip = { ...clip, data };
  const hands: Hand[] = ["left", "right"];

  const setupHand = (hand: Hand) => {
    const grasp = plan.grasps.find((g) => g.hand === hand) ?? null;
    const arm = findArm(clip, rig, hand, opts);
    const handJoint = hand === "left" ? rig.leftHand : rig.rightHand;
    const tip = hand === "left" ? rig.leftTip : rig.rightTip;
    const ivs = ann.contacts[handTrack(hand)];
    const { weight, anchor } = grasp && arm ? contactWeights(ivs, n, blend) : { weight: new Float64Array(n), anchor: new Int32Array(n).fill(-1) };
    const report: HandReport = {
      hand,
      status: !grasp ? "unused" : arm ? "moved" : "noArm",
      holdFrames: 0, reach: extreme(), outOfReach: 0, shortBy: extreme(), surface: extreme(), slip: extreme(), palmAngle: extreme(),
      inside: { ...extreme(), part: null }, insideNear: { ...extreme(), part: null }, insideElsewhere: { ...extreme(), part: null },
      belowFloor: extreme(), elbow: extreme(), wristBend: extreme(), forearmTurn: extreme(), limitFrames: 0,
      limitFirst: { ...extreme(), joint: null }, moved: extreme(),
    };
    return {
      hand, grasp, arm, handJoint, tip, ivs, weight, anchor, report, slipStart: null as Vec3 | null, slipIv: -1, prevSpin: 0,
      push: setup.push?.[hand] ?? null, collar: setup.collar?.[hand] ?? null, short: new Float64Array(n), pierce: new Float64Array(n),
    };
  };
  const H = hands.map(setupHand);

  const inBuf = createPose(clip), outPose = createPose(clip), refPose = createPose(clip);
  const palmOf = (pose: Pose, h: (typeof H)[number]): Vec3 | null => {
    if (h.handJoint < 0 || !h.tip) return null;
    const w = v3(pose.pos, h.handJoint);
    return lerp3(w, at(pose, h.tip), CARRY.palmAlong);
  };
  // Captured palm and wrist rotation at the contact frames hands ease towards.
  const anchors = new Map<string, { palm: Vec3; rw: Q }>();
  const anchorPose = (h: (typeof H)[number], f: number) => {
    const key = `${h.hand}:${f}`;
    let r = anchors.get(key);
    if (!r) {
      const ref = posed ? cachedPose(posed, f) : computePose(clip, f, refPose);
      r = { palm: palmOf(ref, h)!, rw: q4(ref.rot, h.arm!.wrist) };
      anchors.set(key, r);
    }
    return r;
  };
  const [w0, h0, d0] = size;
  const inBox = (p: Vec3) => Math.abs(p[0]) <= w0 / 2 && p[1] >= 0 && p[1] <= h0 && Math.abs(p[2]) <= d0 / 2;
  const centre: Vec3 = [0, h0 / 2, 0];

  for (let f = 0; f < n; f++) {
    const inPose = posed ? cachedPose(posed, f) : computePose(clip, f, inBuf);
    const qObj = q4(track.rot, f), pObj = v3(track.pos, f);
    const toLocal = (p: Vec3) => rot(qinv(qObj), sub(p, pObj));
    let changed = false;
    const solved: Partial<Record<Hand, { origBend: number; origFlex: number; origTurn: number; short: number }>> = {};

    for (const h of H) {
      const w = h.weight[f], pushed = h.push?.[f] ?? 0;
      if ((w <= 0 && pushed <= 0) || !h.arm || !h.grasp) {
        h.prevSpin = 0;
        continue;
      }
      const arm = h.arm;
      let S = v3(inPose.pos, arm.shoulder), E = v3(inPose.pos, arm.elbow), W = v3(inPose.pos, arm.wrist);
      const parent = clip.joints[arm.shoulder].parent;
      let RP: Q = parent >= 0 ? q4(inPose.rot, parent) : [0, 0, 0, 1];
      let RS = q4(inPose.rot, arm.shoulder), RE = q4(inPose.rot, arm.elbow), RW = q4(inPose.rot, arm.wrist);
      const P0 = palmOf(inPose, h)!;
      // Where the palm sits on the hand as the fingers straighten.
      const palmLocal = lerp3(rot(qinv(RW), sub(P0, W)), arm.palmRest, w);
      // The move the hand needs where it touches the object (at the nearest contact frame).
      let Pd = P0;
      let Rd: Q = RW;
      if (w > 0) {
        // The hand keeps the captured motion, moved by what it needs where it
        // touches the object (the nearest contact frame).
        const fa = h.anchor[f];
        const ref = fa === f ? { palm: P0, rw: RW } : anchorPose(h, fa);
        const into = mul(rot(q4(track.rot, fa), h.grasp.normal), -1);
        const T = objectToWorld(track, fa < f ? f : fa, palmTarget(h.grasp));
        Pd = add(P0, mul(sub(T, ref.palm), w));
        // Letting go: on the grasp point at first, then quickly back on the
        // captured path, so the hand leaves at the object's speed.
        if (fa < f) Pd = sub(Pd, mul(sub(P0, ref.palm), w ** opts.releasePower));
        if (arm.palmNormal) Rd = nlerp(RW, qmul(fromTo(rot(ref.rw, arm.palmNormal), into), RW), w);
      }
      // Out of the object along the grasp's normal.
      if (pushed > 0) Pd = add(Pd, mul(rot(qObj, h.grasp.normal), pushed));

      // Where the arm is too short, the collarbone swings the shoulder towards
      // the target (the whole arm turns with it).
      const turn = h.collar?.[f] ?? 0;
      if (turn > 0 && arm.collar) {
        const C = v3(inPose.pos, arm.collar.joint);
        const from = sub(S, C), to = sub(Pd, C), axis = cross(from, to);
        if (len(axis) > 1e-9) {
          const q = axisAngle(norm(axis), Math.min(turn, angle(from, to)));
          const about = (p: Vec3) => add(C, rot(q, sub(p, C)));
          const above = clip.joints[arm.collar.joint].parent;
          writeRotation(data, clip, f, arm.collar.joint, arm.collar.order, qmul(qinv(q4(inPose.rot, above)), qmul(q, RP)));
          S = about(S); E = about(E); W = about(W);
          RP = qmul(q, RP); RS = qmul(q, RS); RE = qmul(q, RE); RW = qmul(q, RW);
        }
      }

      const n = rot(RS, arm.hinge);
      const origBend = arm.palmNormal ? angle(sub(W, E), rot(RW, arm.along)) : 0;
      const bendMax = Math.max(opts.wristMaxBendDeg * RAD, origBend);
      const solve = (R: Q) => twoBone(S, E, W, RS, RE, n, sub(Pd, rot(R, palmLocal)), opts);
      const bendOf = (R: Q, a: ArmPose) => angle(sub(a.W, a.E), rot(R, arm.along));
      let res = solve(Rd);
      let spin = 0;
      if (arm.palmNormal && bendOf(Rd, res) > bendMax + 1e-3) {
        // Turn the hand about the palm normal (the palm stays on the surface)
        // by the least angle that brings the wrist within its limit, near the
        // previous frame's turn so the choice does not flip.
        const pn = rot(Rd, arm.palmNormal);
        const spun = (a: number) => qmul(axisAngle(pn, a), Rd);
        const bendAt = (a: number) => {
          const R = spun(a);
          return bendOf(R, solve(R));
        };
        const step = 10 * RAD;
        let best: number | null = null, least = 0, leastBend = Infinity;
        // Try turns from the cheapest (least turn, nearest the last frame's)
        // and take the first that works.
        const cost = (a: number) => Math.abs(a) + Math.abs(a - h.prevSpin);
        const tries = Array.from({ length: 37 }, (_, i) => (i - 18) * step).sort((p, q) => cost(p) - cost(q));
        for (const a of tries) {
          const b = bendAt(a);
          if (b < leastBend) { leastBend = b; least = a; }
          if (b <= bendMax) { best = a; break; }
        }
        if (best !== null) {
          // Refine towards no turn.
          let ok = best, bad = best - Math.sign(best) * step;
          if (best !== 0 && bendAt(bad) > bendMax) {
            for (let k = 0; k < 12; k++) {
              const m = (ok + bad) / 2;
              if (bendAt(m) <= bendMax) ok = m;
              else bad = m;
            }
          }
          spin = ok;
          Rd = spun(spin);
          res = solve(Rd);
        } else {
          // Not enough: turn as far as helps most (golden-section search
          // around the best sample), then tilt the palm off the surface
          // towards the forearm.
          const g = (Math.sqrt(5) - 1) / 2;
          let lo = least - step, hi = least + step;
          let c = hi - g * (hi - lo), d = lo + g * (hi - lo), bc = bendAt(c), bd = bendAt(d);
          for (let k = 0; k < 24; k++) {
            if (bc < bd) { hi = d; d = c; bd = bc; c = hi - g * (hi - lo); bc = bendAt(c); }
            else { lo = c; c = d; bc = bd; d = lo + g * (hi - lo); bd = bendAt(d); }
          }
          spin = (lo + hi) / 2;
          Rd = spun(spin);
          res = solve(Rd);
          for (let it = 0; it < opts.iterations; it++) {
            const forearm = norm(sub(res.W, res.E)), hand = rot(Rd, arm.along);
            const over = angle(hand, forearm) - bendMax;
            const axis = norm(cross(hand, forearm));
            if (over <= 1e-3 || len(axis) === 0) break;
            Rd = qmul(axisAngle(axis, over), Rd);
            res = solve(Rd);
          }
        }
      }
      h.prevSpin = spin;
      writeRotation(data, clip, f, arm.shoulder, arm.orders.shoulder, qmul(qinv(RP), res.RS));
      writeRotation(data, clip, f, arm.elbow, arm.orders.elbow, qmul(qinv(res.RS), res.RE));
      writeRotation(data, clip, f, arm.wrist, arm.orders.wrist, qmul(qinv(res.RE), Rd));
      for (const fg of arm.fingers) {
        const lf = qmul(qinv(q4(inPose.rot, clip.joints[fg.joint].parent)), q4(inPose.rot, fg.joint));
        writeRotation(data, clip, f, fg.joint, fg.order, nlerp(lf, [0, 0, 0, 1], w));
      }
      solved[h.hand] = {
        origBend,
        origFlex: Math.atan2(dot(n, cross(sub(E, S), sub(W, E))), dot(sub(E, S), sub(W, E))),
        origTurn: arm.palmNormal ? Math.abs(forearmTurn(arm, RS, E, W, RW)) : 0,
        short: res.short,
      };
      h.short[f] = res.short;
      changed = true;
    }

    if (changed) computePose(out, f, outPose);
    const pose = changed ? outPose : inPose;

    for (const h of H) {
      const r = h.report;
      const palm = palmOf(pose, h);
      if (!palm) continue;
      const palmIn = palmOf(inPose, h)!;
      bump(r.moved, len(sub(palm, palmIn)), f);
      const arm = h.arm;
      const holding = h.ivs.some((iv) => f >= iv.start && f <= iv.end);

      const ivIndex = h.ivs.findIndex((iv) => f >= iv.start && f <= iv.end);
      if (h.grasp && holding) {
        r.holdFrames++;
        const T = objectToWorld(track, f, palmTarget(h.grasp));
        const d = len(sub(palm, T));
        if ((solved[h.hand]?.short ?? 0) > opts.toleranceCm / 2) {
          r.outOfReach++;
          bump(r.shortBy, d, f);
        } else {
          bump(r.reach, d, f);
          const local = toLocal(palm);
          bump(r.surface, Math.abs(surface.closestPoint(local, centre).distance - GRASP.palmOffsetCm), f);
          if (h.slipIv !== ivIndex || !h.slipStart) {
            h.slipStart = local;
            h.slipIv = ivIndex;
          }
          bump(r.slip, len(sub(local, h.slipStart)), f);
        }
        if (arm?.palmNormal) {
          const pn = rot(q4(pose.rot, arm.wrist), arm.palmNormal);
          bump(r.palmAngle, angle(pn, mul(rot(qObj, h.grasp.normal), -1)) / RAD, f);
        }
      }

      const s = solved[h.hand];
      if (arm && s) {
        const S = v3(pose.pos, arm.shoulder), E = v3(pose.pos, arm.elbow), W = v3(pose.pos, arm.wrist);
        const n = rot(q4(pose.rot, arm.shoulder), arm.hinge);
        const flex = Math.atan2(dot(n, cross(sub(E, S), sub(W, E))), dot(sub(E, S), sub(W, E)));
        bump(r.elbow, flex / RAD, f);
        let over: HandReport["limitFirst"]["joint"] = flex > Math.max(opts.elbowMaxFlexDeg * RAD, s.origFlex) + 1e-3 ? "elbow" : null;
        if (arm.palmNormal) {
          const bend = angle(sub(W, E), rot(q4(pose.rot, arm.wrist), arm.along));
          bump(r.wristBend, bend / RAD, f);
          const turn = Math.abs(forearmTurn(arm, q4(pose.rot, arm.shoulder), E, W, q4(pose.rot, arm.wrist)));
          bump(r.forearmTurn, turn / RAD, f);
          if (!over && bend > Math.max(opts.wristMaxBendDeg * RAD, s.origBend) + 1e-3) over = "wrist";
          if (!over && turn > Math.max(opts.forearmMaxTurnDeg * RAD, s.origTurn) + 1e-3) over = "forearm";
        }
        if (over) {
          r.limitFrames++;
          if (r.limitFirst.frame < 0) r.limitFirst = { value: 0, frame: f, joint: over };
        }
      }

      // Hand and forearm inside the object?
      if (!arm) continue;
      const E = v3(pose.pos, arm.elbow), W = v3(pose.pos, arm.wrist), Hj = v3(pose.pos, arm.handJoint);
      const points: [Vec3, HandPart][] = [
        [lerp3(E, W, 0.25), "forearm"], [lerp3(E, W, 0.5), "forearm"], [lerp3(E, W, 0.75), "forearm"],
        [W, "hand"], [lerp3(W, Hj, 0.5), "hand"], [Hj, "hand"], [palm, "hand"],
        [at(pose, arm.tip), "fingers"],
      ];
      if (arm.thumb) points.push([at(pose, arm.thumb), "fingers"]);
      const target = holding && h.grasp ? r.inside : h.weight[f] > 0 ? r.insideNear : r.insideElsewhere;
      if (h.weight[f] > 0) {
        const tipIn = at(inPose, arm.tip), tipOut = at(pose, arm.tip);
        const low = Math.min(tipOut[1], palm[1], arm.thumb ? at(pose, arm.thumb)[1] : Infinity);
        const lowIn = Math.min(tipIn[1], palmIn[1], arm.thumb ? at(inPose, arm.thumb)[1] : Infinity);
        bump(r.belowFloor, Math.max(0, Math.min(floorY, lowIn) - low), f);
      }
      for (const [p, part] of points) {
        const local = toLocal(p);
        if (!inBox(local) || !surface.inside(local)) continue;
        const depth = surface.closestPoint(local, centre).distance;
        if (!(holding && h.grasp)) h.pierce[f] = Math.max(h.pierce[f], depth);
        if (depth > target.value || target.frame < 0) {
          target.value = depth;
          target.frame = f;
          target.part = part;
        }
      }
    }
  }
  return {
    clip: out,
    hands: H.map((h) => h.report),
    weight: { left: H[0].weight, right: H[1].weight },
    short: { left: H[0].short, right: H[1].short },
    pierce: { left: H[0].pierce, right: H[1].pierce },
  };
}
