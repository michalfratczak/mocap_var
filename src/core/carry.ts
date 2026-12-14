/**
 * How the object moves through the clip.
 *
 * Before the holding hand grabs it, the object rests on the floor where that
 * hand reaches. While held it hangs from the hand: its anchor (the grasp
 * point's palm target, or the middle of both for two hands) follows the
 * holding hand's palm. It moves with the hand from the grab; the difference
 * between resting on the floor and hanging from the hand (the grasp is higher
 * or lower than the hand reached) fades out over the Lift phase, and back in
 * over the Set-down phase, where it ends upright on the floor. Without a
 * set-down it stays where it is let go.
 *
 * For two-hand grasps the anchor is offset from the holding palm to the middle
 * of both hands, as measured while both hands hold in the original motion
 * (in the body's frame, so it turns with the body). That keeps a wide box
 * centred in front of the actor rather than hanging off one hand.
 *
 * "Keep upright" (the default) never tilts the object: held in two hands it
 * turns with the body's facing, held in one it turns about the vertical with
 * the hand (as a bottle does), so the wrist need not turn back. Otherwise it
 * follows the holding hand's (smoothed) rotation fully.
 *
 * Nothing here changes the actor: the hands are moved onto their grasp points
 * in milestone 4. `handGaps` measures how far each hand has to move.
 */
import type { ClipAnalysis, Hand } from "./analysis";
import { handTrack, type Annotations, type Interval } from "./annotations";
import type { BvhClip } from "./bvh";
import { smoothRotations } from "./cleanup";
import { anchorOf, palmTarget, type GraspPlan } from "./grasp";
import { qMul, qRotate, type Vec3 } from "./math";
import { computePose, createPose } from "./skeleton";

export const CARRY = {
  /** Smoothing (Gaussian sigma) of the body's facing, the palms and the hand rotations. */
  yawSmoothSeconds: 0.15,
  palmSmoothSeconds: 0.03,
  handRotSmoothSeconds: 0.08,
  /** Blend length when there is no Lift or Set-down phase to use. */
  blendSeconds: 0.6,
  /** Palm centre: this far from the wrist joint towards the fingertip. */
  palmAlong: 0.5,
  /** Without hips to measure, an object with no holding hand rests this far in front of the actor. */
  frontCm: 40,
};

export const otherHand = (h: Hand): Hand => (h === "left" ? "right" : "left");

/** Per-frame body measurements the object motion needs. Computed once per motion. */
export interface BodyMotion {
  frames: number;
  frameTime: number;
  floorY: number;
  /** Facing angle about the vertical, radians (0 = facing +Z), unwrapped and smoothed. */
  yaw: Float64Array;
  /** Root (pelvis) position, 3 per frame. */
  root: Float64Array;
  /** Palm centre of each hand, 3 per frame, smoothed. */
  palm: Record<Hand, Float64Array | null>;
  /** World rotation of each hand joint, 4 per frame, smoothed. */
  handRot: Record<Hand, Float64Array | null>;
}

function gaussian(src: Float64Array, stride: number, frames: number, sigma: number): Float64Array {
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

/** The joint where a leg leaves the pelvis: first joint on the way from the root to `foot` that sits away from the root. */
function hipOf(clip: BvhClip, foot: number): number {
  if (foot < 0) return -1;
  const chain: number[] = [];
  for (let j = foot; j > 0; j = clip.joints[j].parent) chain.unshift(j);
  let off: Vec3 = [0, 0, 0];
  for (const j of chain) {
    const o = clip.joints[j].offset;
    off = [off[0] + o[0], off[1] + o[1], off[2] + o[2]];
    if (Math.hypot(...off) > 3) return j;
  }
  return -1;
}

export function bodyMotion(clip: BvhClip, a: ClipAnalysis): BodyMotion {
  const n = clip.frameCount, dt = clip.frameTime, rig = a.rig;
  const hipL = hipOf(clip, rig.leftFoot), hipR = hipOf(clip, rig.rightFoot);
  const hands: Record<Hand, { joint: number; tip: { joint: number; end: boolean } | null }> = {
    left: { joint: rig.leftHand, tip: rig.leftTip },
    right: { joint: rig.rightHand, tip: rig.rightTip },
  };
  const rawYaw = new Float64Array(n), root = new Float64Array(n * 3);
  const palmRaw: Record<Hand, Float64Array> = { left: new Float64Array(n * 3), right: new Float64Array(n * 3) };
  const rotRaw: Record<Hand, Float64Array> = { left: new Float64Array(n * 4), right: new Float64Array(n * 4) };
  const pose = createPose(clip), fwd = new Float64Array(3);
  let prevYaw = 0;
  for (let f = 0; f < n; f++) {
    computePose(clip, f, pose);
    root.set(pose.pos.subarray(rig.root * 3, rig.root * 3 + 3), f * 3);
    let yaw: number;
    if (hipL >= 0 && hipR >= 0) {
      // right = hipR - hipL; forward = up x right = (rz, 0, -rx)
      const rx = pose.pos[hipR * 3] - pose.pos[hipL * 3], rz = pose.pos[hipR * 3 + 2] - pose.pos[hipL * 3 + 2];
      yaw = Math.atan2(rz, -rx);
    } else {
      qRotate(pose.rot, rig.root * 4, 0, 0, 1, fwd, 0);
      yaw = Math.atan2(fwd[0], fwd[2]);
    }
    if (f > 0) yaw += 2 * Math.PI * Math.round((prevYaw - yaw) / (2 * Math.PI));
    rawYaw[f] = prevYaw = yaw;
    for (const h of ["left", "right"] as const) {
      const { joint, tip } = hands[h];
      if (joint < 0) continue;
      const w = joint * 3;
      const t = tip ? (tip.end ? pose.end : pose.pos) : pose.pos;
      const tj = tip ? tip.joint * 3 : w;
      for (let k = 0; k < 3; k++) palmRaw[h][f * 3 + k] = pose.pos[w + k] + CARRY.palmAlong * (t[tj + k] - pose.pos[w + k]);
      const q = rotRaw[h], o = f * 4;
      q.set(pose.rot.subarray(joint * 4, joint * 4 + 4), o);
      if (f > 0 && q[o] * q[o - 4] + q[o + 1] * q[o - 3] + q[o + 2] * q[o - 2] + q[o + 3] * q[o - 1] < 0) {
        for (let k = 0; k < 4; k++) q[o + k] = -q[o + k];
      }
    }
  }
  const sig = (s: number) => s / dt;
  const palm = (h: Hand) => (hands[h].joint < 0 ? null : gaussian(palmRaw[h], 3, n, sig(CARRY.palmSmoothSeconds)));
  const rot = (h: Hand) => (hands[h].joint < 0 ? null : smoothRotations(rotRaw[h], n, sig(CARRY.handRotSmoothSeconds)));
  return {
    frames: n,
    frameTime: dt,
    floorY: a.floorY,
    yaw: gaussian(rawYaw, 1, n, sig(CARRY.yawSmoothSeconds)),
    root,
    palm: { left: palm("left"), right: palm("right") },
    handRot: { left: rot("left"), right: rot("right") },
  };
}

// ---------- small quaternion helpers on plain arrays ----------

type Q = [number, number, number, number];
const qYaw = (t: number): Q => [0, Math.sin(t / 2), 0, Math.cos(t / 2)];
const qmul = (a: ArrayLike<number>, b: ArrayLike<number>): Q => {
  const o: Q = [0, 0, 0, 1];
  qMul(a, 0, b, 0, o, 0);
  return o;
};
const qinv = (q: ArrayLike<number>): Q => [-q[0], -q[1], -q[2], q[3]];
const rotate = (q: ArrayLike<number>, v: Vec3): Vec3 => {
  const o: Vec3 = [0, 0, 0];
  qRotate(q, 0, v[0], v[1], v[2], o, 0);
  return o;
};
/** Heading of a rotation: the angle its local +Z makes about the vertical. */
const headingOf = (q: ArrayLike<number>): number => {
  const z = rotate(q, [0, 0, 1]);
  return Math.atan2(z[0], z[2]);
};
function nlerp(a: ArrayLike<number>, b: ArrayLike<number>, w: number): Q {
  const s = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0 ? -1 : 1;
  const q: Q = [0, 1, 2, 3].map((i) => (1 - w) * a[i] + w * s * b[i]) as Q;
  const len = Math.hypot(...q);
  return q.map((x) => x / len) as Q;
}
const smoothstep = (t: number) => {
  const x = Math.max(0, Math.min(1, t));
  return x * x * (3 - 2 * x);
};

// ---------- object motion ----------

export interface CarrySetup {
  /** Object local bounding box size (width, height, depth), bottom centre at the origin. */
  size: Vec3;
  plan: GraspPlan;
  /** Object turn relative to the actor's facing at the grab, degrees. */
  yawDeg: number;
  keepUpright: boolean;
  /** Whether the clip has a set-down (the object ends on the floor). */
  setsDown: boolean;
}

export interface ObjectTrack {
  /** Object position (bottom centre) and rotation per frame: 3 and 4 values. */
  pos: Float64Array;
  rot: Float64Array;
  holder: Hand | null;
  hold: Interval | null;
  /** The frame the resting object is placed for (the grab). */
  grab: number;
  /** The object blends from resting to held over [hold.start, liftEnd], and back over [placeStart, hold.end]. */
  liftEnd: number;
  placeStart: number;
  /** Two-hand grasps: offset from the holding palm to the anchor, in the body's frame (x left, y up, z forward). */
  anchorOffset: Vec3;
}

/** The hand that carries the object and its longest contact interval. */
export function holdOf(ann: Annotations, preferred: Hand | null): { holder: Hand; hold: Interval } | null {
  for (const h of preferred ? [preferred, otherHand(preferred)] : (["right", "left"] as Hand[])) {
    const list = ann.contacts[handTrack(h)];
    if (list.length) return { holder: h, hold: list.reduce((m, r) => (r.end - r.start > m.end - m.start ? r : m)) };
  }
  return null;
}

/** A vector given in the body frame (x left, y up, z forward) at facing `yaw`, in world space. */
function bodyToWorld(yaw: number, v: Vec3): Vec3 {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return [c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]];
}
function worldToBody(yaw: number, v: Vec3): Vec3 {
  return bodyToWorld(-yaw, v);
}

export function objectTrack(body: BodyMotion, ann: Annotations, preferred: Hand | null, setup: CarrySetup, fallbackGrab = 0): ObjectTrack {
  const n = body.frames, floorY = body.floorY;
  const pos = new Float64Array(n * 3), rot = new Float64Array(n * 4);
  const userYaw = (setup.yawDeg * Math.PI) / 180;
  const anchorLocal = anchorOf(setup.plan);
  const [w, h, d] = setup.size;
  const corners: Vec3[] = [];
  for (const x of [-w / 2, w / 2]) for (const y of [0, h]) for (const z of [-d / 2, d / 2]) corners.push([x, y, z]);

  const held = holdOf(ann, preferred);
  const holder = held?.holder ?? preferred;
  const palmH = holder ? body.palm[holder] : null;
  const hold = held && palmH ? held.hold : null;
  const grab = hold ? hold.start : Math.max(0, Math.min(n - 1, fallbackGrab));

  // Offset from the holding palm to the anchor, in the body frame.
  let anchorOffset: Vec3 = [0, 0, 0];
  if (setup.plan.hands === 2 && holder && palmH) {
    const palmO = body.palm[otherHand(holder)];
    const sum: Vec3 = [0, 0, 0];
    let count = 0;
    if (hold && palmO) {
      for (const iv of ann.contacts[handTrack(otherHand(holder))]) {
        for (let f = Math.max(iv.start, hold.start); f <= Math.min(iv.end, hold.end); f++) {
          const half: Vec3 = [0, 1, 2].map((k) => (palmO[f * 3 + k] - palmH[f * 3 + k]) / 2) as Vec3;
          const b = worldToBody(body.yaw[f], half);
          sum[0] += b[0]; sum[1] += b[1]; sum[2] += b[2];
          count++;
        }
      }
    }
    if (count > 0) anchorOffset = [sum[0] / count, sum[1] / count, sum[2] / count];
    else {
      // Only one hand ever holds: centre the object on the body's midline, sideways only.
      const off = worldToBody(body.yaw[grab], [0, 1, 2].map((k) => palmH[grab * 3 + k] - body.root[grab * 3 + k]) as Vec3);
      anchorOffset = [-off[0], 0, 0];
    }
  }

  const anchorWorld = (f: number): Vec3 => {
    if (!palmH) {
      const fwd = bodyToWorld(body.yaw[f], [0, 0, CARRY.frontCm]);
      return [body.root[f * 3] + fwd[0], floorY, body.root[f * 3 + 2] + fwd[2]];
    }
    const o = bodyToWorld(body.yaw[f], anchorOffset);
    return [palmH[f * 3] + o[0], palmH[f * 3 + 1] + o[1], palmH[f * 3 + 2] + o[2]];
  };
  const placeAt = (anchor: Vec3, q: ArrayLike<number>): Vec3 => {
    const r = rotate(q, anchorLocal);
    return [anchor[0] - r[0], anchor[1] - r[1], anchor[2] - r[2]];
  };

  // Resting before the grab: upright, bottom on the floor, anchor under the holding palm.
  const qA = qYaw(body.yaw[grab] + userYaw);
  const pA = placeAt(anchorWorld(grab), qA);
  pA[1] = floorY;

  if (!hold || !holder) {
    for (let f = 0; f < n; f++) {
      pos.set(pA, f * 3);
      rot.set(qA, f * 4);
    }
    return { pos, rot, holder: holder ?? null, hold: null, grab, liftEnd: grab, placeStart: grab, anchorOffset };
  }

  const handRot = body.handRot[holder];
  const qGrabInv = handRot ? qinv(handRot.subarray(grab * 4, grab * 4 + 4)) : null;
  // One-hand objects kept upright turn about the vertical with the hand: the
  // pure turn closest to the hand's rotation since the grab, unwrapped.
  const handYaw = new Float64Array(n);
  if (handRot && qGrabInv) {
    let prev = 0;
    for (let f = 0; f < n; f++) {
      const t = qmul(handRot.subarray(f * 4, f * 4 + 4), qGrabInv);
      const [x, y, z, w] = t;
      // Closest rotation about Y to t's matrix: atan2(m02 - m20, m00 + m22).
      const m02 = 2 * (x * z + y * w), m20 = 2 * (x * z - y * w);
      const m00 = 1 - 2 * (y * y + z * z), m22 = 1 - 2 * (x * x + y * y);
      let a = Math.atan2(m02 - m20, m00 + m22);
      a += 2 * Math.PI * Math.round((prev - a) / (2 * Math.PI));
      handYaw[f] = prev = a;
    }
    const g = handYaw[grab];
    for (let f = 0; f < n; f++) handYaw[f] -= g;
  }
  const attachedRot = (f: number): Q => {
    if (!handRot || !qGrabInv) return qYaw(body.yaw[f] + userYaw);
    if (!setup.keepUpright) return qmul(qmul(handRot.subarray(f * 4, f * 4 + 4), qGrabInv), qA);
    if (setup.plan.hands === 1) return qYaw(body.yaw[grab] + userYaw + handYaw[f]);
    return qYaw(body.yaw[f] + userYaw);
  };

  // Resting after the release: upright where it was let go, on the floor if the clip sets it down.
  const qEnd = attachedRot(hold.end);
  const qB = qYaw(headingOf(qEnd));
  const pB = placeAt(anchorWorld(hold.end), qEnd);
  pB[1] = setup.setsDown ? floorY : Math.max(floorY, pB[1]);

  // Blend windows, from the phases where they exist.
  const blend = Math.round(CARRY.blendSeconds / body.frameTime);
  const mid = Math.floor((hold.start + hold.end) / 2);
  const liftPhase = ann.phases.find((p) => p.kind === "lift" && p.start <= hold.start + 1 && p.end >= hold.start);
  const liftEnd = Math.max(hold.start, Math.min(liftPhase ? liftPhase.end : hold.start + blend, mid));
  const lets = setup.setsDown || hold.end < n - 1;
  const placePhase = ann.phases.find((p) => p.kind === "place" && p.end >= hold.end - 1 && p.start <= hold.end);
  const placeStart = !lets ? hold.end + 1 : Math.min(hold.end, Math.max(placePhase ? placePhase.start : hold.end - blend, mid + 1));

  // The object moves with the hand from the grab; only the offset between
  // resting and hanging fades, so it never lags behind the hand.
  const pGrab = placeAt(anchorWorld(hold.start), attachedRot(hold.start));
  const offA: Vec3 = [0, 1, 2].map((k) => pA[k] - pGrab[k]) as Vec3;
  const pRelease = placeAt(anchorWorld(hold.end), qEnd);
  const offB: Vec3 = [0, 1, 2].map((k) => pB[k] - pRelease[k]) as Vec3;

  const lowest = (q: ArrayLike<number>) => Math.min(...corners.map((c) => rotate(q, c)[1]));
  for (let f = 0; f < n; f++) {
    let p: Vec3, q: Q;
    if (f < hold.start) {
      p = pA; q = qA;
    } else if (f > hold.end) {
      p = pB; q = qB;
    } else {
      q = attachedRot(f);
      p = placeAt(anchorWorld(f), q);
      if (f < liftEnd) {
        const t = 1 - smoothstep((f - hold.start) / (liftEnd - hold.start));
        p = [p[0] + t * offA[0], p[1] + t * offA[1], p[2] + t * offA[2]];
      } else if (f === hold.start) {
        p = pA;
      }
      if (lets && f > placeStart) {
        const t = 1 - smoothstep((hold.end - f) / (hold.end - placeStart));
        p = [p[0] + t * offB[0], p[1] + t * offB[1], p[2] + t * offB[2]];
        q = nlerp(q, qB, t);
      } else if (lets && f === hold.end) {
        p = pB; q = qB;
      }
      const low = p[1] + lowest(q);
      if (low < floorY) p = [p[0], p[1] + floorY - low, p[2]];
    }
    pos.set(p, f * 3);
    rot.set(q, f * 4);
  }
  return { pos, rot, holder, hold, grab, liftEnd, placeStart, anchorOffset };
}

/**
 * The track with the object moved forward (along the body's facing) by
 * `push[f]` cm while it is held. Before the grab and after the release it
 * rests where the push leaves it at those frames.
 */
export function shiftTrack(track: ObjectTrack, yaw: Float64Array, push: Float64Array): ObjectTrack {
  if (!track.hold) return track;
  const pos = new Float64Array(track.pos);
  const { start, end } = track.hold;
  for (let f = 0; f < pos.length / 3; f++) {
    const g = Math.max(start, Math.min(end, f));
    if (push[g] === 0) continue;
    const d = bodyToWorld(yaw[g], [0, 0, push[g]]);
    pos[f * 3] += d[0];
    pos[f * 3 + 2] += d[2];
  }
  return { ...track, pos };
}

/** A point given in the object's local frame, in world space at frame f. */
export function objectToWorld(track: ObjectTrack, f: number, p: Vec3): Vec3 {
  const r = rotate(track.rot.subarray(f * 4, f * 4 + 4), p);
  return [track.pos[f * 3] + r[0], track.pos[f * 3 + 1] + r[1], track.pos[f * 3 + 2] + r[2]];
}

export interface HandGap {
  hand: Hand;
  /** Whether the grasp uses this hand. */
  used: boolean;
  /** Distance from the palm to its grasp's palm target in each frame the hand holds; NaN elsewhere. */
  series: Float64Array;
  /** Largest distance while holding, and when. */
  max: number;
  maxFrame: number;
  /** Distance in the first frame the hand holds. */
  atStart: number;
  startFrame: number;
}

/** How far each hand is from where its grasp needs it, while it holds. */
export function handGaps(body: BodyMotion, track: ObjectTrack, plan: GraspPlan, ann: Annotations): HandGap[] {
  return (["left", "right"] as Hand[]).map((hand) => {
    const series = new Float64Array(body.frames).fill(NaN);
    const grasp = plan.grasps.find((g) => g.hand === hand);
    const palm = body.palm[hand];
    const ivs = ann.contacts[handTrack(hand)];
    const gap: HandGap = { hand, used: !!grasp, series, max: 0, maxFrame: -1, atStart: NaN, startFrame: ivs[0]?.start ?? -1 };
    if (!grasp || !palm) return gap;
    const target = palmTarget(grasp);
    for (const iv of ivs) {
      for (let f = iv.start; f <= iv.end; f++) {
        const t = objectToWorld(track, f, target);
        const dd = Math.hypot(palm[f * 3] - t[0], palm[f * 3 + 1] - t[1], palm[f * 3 + 2] - t[2]);
        series[f] = dd;
        if (dd > gap.max) {
          gap.max = dd;
          gap.maxFrame = f;
        }
      }
    }
    if (gap.startFrame >= 0) gap.atStart = series[gap.startFrame];
    return gap;
  });
}

