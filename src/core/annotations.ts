/**
 * Timeline annotations: motion phases, and when each hand touches the object
 * and each foot is planted. Detected automatically, then editable. Lengths in
 * cm, times in frames (inclusive ranges).
 *
 * Hands. The pickup hand (lowest hand of the first reach) holds the object
 * from when it arrives at the object to when it leaves it after setting it
 * down. A hand "arrives" when it is within 4 cm of its lowest point and slower
 * than 35 cm/s. The other hand counts as holding while the two hands move
 * together: the vector between them, seen from the body's facing direction,
 * changes slower than 30 cm/s for at least 0.4 s. (Measuring it in a hand's
 * own frame was tried; CMU wrist rotations are too noisy for that.)
 *
 * Feet. A foot is planted when its heel, ball or toe tip is still (slower than
 * 25 cm/s) and within 12 cm of that point's lowest height in the clip. The
 * height limit is loose on purpose: in CMU 69_70 the whole foot floats 8-10 cm
 * above the floor during both squats although it does not move.
 * Gaps and blips shorter than 0.08 s are ignored.
 *
 * Phases. Split at the hand contacts and where the pelvis leaves or returns to
 * standing height (within 5 cm of its median).
 */
import { groupReaches, pointAt, type ClipAnalysis, type Hand, type Reach } from "./analysis";
import type { BvhClip } from "./bvh";
import { qRotate } from "./math";
import type { PointRef } from "./rig";
import { computePose, createPose, computeTrajectories, type Trajectories } from "./skeleton";

export interface Interval {
  start: number;
  end: number;
}

export type HandTrack = "leftHand" | "rightHand";
export type FootTrack = "leftFoot" | "rightFoot";
export type ContactTrack = HandTrack | FootTrack;
export const CONTACT_TRACKS: ContactTrack[] = ["leftHand", "rightHand", "leftFoot", "rightFoot"];
export const handTrack = (h: Hand): HandTrack => (h === "left" ? "leftHand" : "rightHand");

export type PhaseKind = "approach" | "reach" | "lift" | "carry" | "place" | "after" | "motion";
export const PHASE_LABELS: Record<PhaseKind, string> = {
  approach: "Approach",
  reach: "Reach down",
  lift: "Lift",
  carry: "Carry",
  place: "Set down",
  after: "After release",
  motion: "Motion",
};

export interface Phase extends Interval {
  kind: PhaseKind;
}

export interface Annotations {
  frameCount: number;
  /** Contiguous, in order, covering frame 0 to frameCount - 1. */
  phases: Phase[];
  /** Per track: sorted, non-overlapping. */
  contacts: Record<ContactTrack, Interval[]>;
}

export const DETECT = {
  handArriveCm: 4,
  handArriveSpeed: 35,
  rigidSpeed: 30,
  rigidSmoothSeconds: 0.08,
  rigidMinSeconds: 0.4,
  rigidGapSeconds: 0.15,
  /** The other hand's arrival and its first stretch of moving with the object merge across gaps this short. */
  otherHandBridgeSeconds: 0.5,
  footPlantCm: 12,
  footSpeed: 25,
  footMinSeconds: 0.08,
  standingCm: 5,
};

// ---------- series helpers ----------

function series(tr: Trajectories, ref: PointRef, frames: number): Float64Array {
  const s = new Float64Array(frames * 3);
  for (let f = 0; f < frames; f++) s.set(pointAt(tr, ref, f), f * 3);
  return s;
}

function smooth3(s: Float64Array, half: number): Float64Array {
  const n = s.length / 3, out = new Float64Array(s.length);
  for (let f = 0; f < n; f++) {
    for (let c = 0; c < 3; c++) {
      let sum = 0, cnt = 0;
      for (let k = Math.max(0, f - half); k <= Math.min(n - 1, f + half); k++) { sum += s[k * 3 + c]; cnt++; }
      out[f * 3 + c] = sum / cnt;
    }
  }
  return out;
}

/** Speed per frame (units per second), central differences. */
function speed(s: Float64Array, dt: number): Float64Array {
  const n = s.length / 3, out = new Float64Array(n);
  for (let f = 0; f < n; f++) {
    const a = Math.max(0, f - 1), b = Math.min(n - 1, f + 1);
    if (a === b) continue;
    out[f] = Math.hypot(s[b * 3] - s[a * 3], s[b * 3 + 1] - s[a * 3 + 1], s[b * 3 + 2] - s[a * 3 + 2]) / ((b - a) * dt);
  }
  return out;
}

/** Runs of true, after closing gaps up to `maxGap` frames and dropping runs shorter than `minLen`. */
export function runs(mask: ArrayLike<boolean>, minLen: number, maxGap: number): Interval[] {
  const out: Interval[] = [];
  for (let f = 0; f < mask.length; f++) {
    if (!mask[f]) continue;
    const last = out[out.length - 1];
    if (last && f - last.end - 1 <= maxGap) last.end = f;
    else out.push({ start: f, end: f });
  }
  return out.filter((r) => r.end - r.start + 1 >= minLen);
}

function intersect(a: Interval, b: Interval): Interval | null {
  const s = Math.max(a.start, b.start), e = Math.min(a.end, b.end);
  return s <= e ? { start: s, end: e } : null;
}

// ---------- feet ----------

/** Heel (ankle joint), ball (toe joint) and toe tip of a foot. */
export function footPoints(ankle: number, toe: PointRef | null): PointRef[] {
  if (ankle < 0) return [];
  const pts: PointRef[] = [{ joint: ankle, end: false }];
  if (toe) {
    if (toe.end && toe.joint !== ankle) pts.push({ joint: toe.joint, end: false });
    pts.push(toe);
  }
  return pts;
}

interface FootSeries {
  pts: Float64Array[];
  /** Each point's lowest height in the clip (5th percentile). */
  refs: number[];
}

function footSeries(tr: Trajectories, points: PointRef[], n: number): FootSeries {
  const pts = points.map((p) => smooth3(series(tr, p, n), 2));
  const refs = pts.map((s) => {
    const ys = Array.from({ length: n }, (_, f) => s[f * 3 + 1]).sort((a, b) => a - b);
    return ys[Math.floor(0.05 * (n - 1))];
  });
  return { pts, refs };
}

function detectFoot(clip: BvhClip, tr: Trajectories, points: PointRef[]): Interval[] {
  if (points.length === 0) return [];
  const n = clip.frameCount, dt = clip.frameTime;
  const { pts, refs } = footSeries(tr, points, n);
  const v = pts.map((s) => speed(s, dt));
  const mask = Array.from({ length: n }, (_, f) =>
    pts.some((s, k) => s[f * 3 + 1] - refs[k] < DETECT.footPlantCm && v[k][f] < DETECT.footSpeed));
  const m = Math.max(1, Math.round(DETECT.footMinSeconds / dt));
  return runs(mask, m, m);
}

export interface FootFloat {
  foot: FootTrack;
  /** How far the foot's lowest point is above where it normally rests, cm. */
  cm: number;
  frame: number;
}

/** The highest a planted foot floats above its usual resting height, per foot. */
export function footFloat(clip: BvhClip, a: ClipAnalysis, ann: Annotations, tr: Trajectories = computeTrajectories(clip)): FootFloat[] {
  const out: FootFloat[] = [];
  const n = clip.frameCount;
  for (const [foot, pointsOf] of [
    ["leftFoot", footPoints(a.rig.leftFoot, a.rig.leftToe)],
    ["rightFoot", footPoints(a.rig.rightFoot, a.rig.rightToe)],
  ] as const) {
    if (pointsOf.length === 0) continue;
    const { pts, refs } = footSeries(tr, pointsOf, n);
    let best: FootFloat = { foot, cm: 0, frame: 0 };
    for (const iv of ann.contacts[foot]) {
      for (let f = iv.start; f <= iv.end; f++) {
        const lowest = Math.min(...pts.map((s, k) => s[f * 3 + 1] - refs[k]));
        if (lowest > best.cm) best = { foot, cm: lowest, frame: f };
      }
    }
    out.push(best);
  }
  return out;
}

// ---------- hands ----------

/** Frames around a reach where the hand is at the object: near its lowest point and slow. */
function dwell(tip: Float64Array, v: Float64Array, r: Reach): Interval {
  const n = v.length, yMax = r.point[1] + DETECT.handArriveCm;
  const ok = (f: number) => tip[f * 3 + 1] <= yMax && v[f] <= DETECT.handArriveSpeed;
  let s = r.frame, e = r.frame;
  while (s > 0 && ok(s - 1)) s--;
  while (e < n - 1 && ok(e + 1)) e++;
  return { start: s, end: e };
}

/**
 * Where the two hands move together: speed of the vector between them, seen
 * from the body's facing direction (root rotation about the vertical only).
 */
function rigidWith(clip: BvhClip, rootJoint: number, holderJoint: number, otherJoint: number): Interval[] {
  const n = clip.frameCount, dt = clip.frameTime;
  const rel = new Float64Array(n * 3);
  const pose = createPose(clip), fwd = new Float64Array(3);
  for (let f = 0; f < n; f++) {
    computePose(clip, f, pose);
    qRotate(pose.rot, rootJoint * 4, 0, 0, 1, fwd, 0);
    const yaw = Math.atan2(fwd[0], fwd[2]);
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const h = holderJoint * 3, o = otherJoint * 3;
    const dx = pose.pos[o] - pose.pos[h], dy = pose.pos[o + 1] - pose.pos[h + 1], dz = pose.pos[o + 2] - pose.pos[h + 2];
    rel[f * 3] = c * dx - s * dz;
    rel[f * 3 + 1] = dy;
    rel[f * 3 + 2] = s * dx + c * dz;
  }
  const v = speed(smooth3(rel, Math.max(1, Math.round(DETECT.rigidSmoothSeconds / dt))), dt);
  const mask = Array.from(v, (x) => x < DETECT.rigidSpeed);
  return runs(mask, Math.round(DETECT.rigidMinSeconds / dt), Math.round(DETECT.rigidGapSeconds / dt));
}

function detectHands(clip: BvhClip, tr: Trajectories, a: ClipAnalysis): Record<HandTrack, Interval[]> {
  const result: Record<HandTrack, Interval[]> = { leftHand: [], rightHand: [] };
  const rig = a.rig;
  if (!a.pickup || !rig.leftTip || !rig.rightTip || rig.leftHand < 0 || rig.rightHand < 0) return result;
  const n = clip.frameCount, dt = clip.frameTime;
  const tips = {
    left: smooth3(series(tr, rig.leftTip, n), 2),
    right: smooth3(series(tr, rig.rightTip, n), 2),
  };
  const speeds = { left: speed(tips.left, dt), right: speed(tips.right, dt) };
  const dw = (r: Reach) => dwell(tips[r.hand], speeds[r.hand], r);

  const groups = groupReaches(a.reaches);
  const pickGroup = groups.find((g) => g.includes(a.pickup!))!;
  const setGroup = a.setDown ? groups.find((g) => g.includes(a.setDown!)) ?? null : null;
  const holder = a.pickup.hand, other: Hand = holder === "left" ? "right" : "left";
  const at = (g: Reach[] | null, h: Hand) => g?.find((r) => r.hand === h) ?? null;
  const joint = (h: Hand) => (h === "left" ? rig.leftHand : rig.rightHand);
  const rigid = rigidWith(clip, rig.root, joint(holder), joint(other));

  // The pickup hand holds from arriving at the object to leaving it after the set-down.
  const holdPick = dw(a.pickup);
  let end = n - 1;
  const holderSet = at(setGroup, holder), otherSet = at(setGroup, other), otherPick = at(pickGroup, other);
  if (holderSet) end = dw(holderSet).end;
  else if (otherSet) end = dw(otherSet).end;
  else if (otherPick) {
    // Two-handed pickup, no set-down found: hold while the hands move together.
    const run = rigid.find((r) => r.start <= holdPick.end + Math.round(0.5 / dt) && r.end >= holdPick.end);
    if (run) end = run.end;
  }
  const hold: Interval = { start: holdPick.start, end: Math.max(end, holdPick.end) };
  result[handTrack(holder)] = [hold];

  // The other hand holds while it moves with the pickup hand, plus its own arrival and departure.
  let ivs = rigid.map((r) => intersect(r, hold)).filter((r): r is Interval => !!r && r.end - r.start + 1 >= Math.round(DETECT.rigidMinSeconds / dt));
  const join = (iv: Interval, extra: Interval) => ({ start: Math.min(iv.start, extra.start), end: Math.max(iv.end, extra.end) });
  const bridge = Math.round(DETECT.otherHandBridgeSeconds / dt);
  if (otherPick) {
    const d = dw(otherPick);
    ivs = ivs.length && ivs[0].start <= d.end + bridge ? [join(ivs[0], d), ...ivs.slice(1)] : [d, ...ivs];
  }
  if (otherSet) {
    const d = dw(otherSet);
    const last = ivs[ivs.length - 1];
    ivs = last && last.end >= d.start - bridge ? [...ivs.slice(0, -1), join(last, d)] : [...ivs, d];
  }
  result[handTrack(other)] = normalize(ivs, n);
  return result;
}

// ---------- phases ----------

function detectPhases(clip: BvhClip, tr: Trajectories, a: ClipAnalysis, hands: Record<HandTrack, Interval[]>): Phase[] {
  const n = clip.frameCount, dt = clip.frameTime;
  if (!a.pickup) return [{ kind: "motion", start: 0, end: n - 1 }];
  const hold = hands[handTrack(a.pickup.hand)][0];
  const rootY = (f: number) => tr.pos[(f * tr.joints + a.rig.root) * 3 + 1] - a.floorY;
  const standing = (f: number) => rootY(f) >= a.rootHeight - DETECT.standingCm;
  const fallback = Math.round(0.75 / dt);

  let reach = hold.start;
  while (reach > 0 && !standing(reach - 1)) reach--;
  if (reach === hold.start) reach = Math.max(0, hold.start - fallback);
  let lift = hold.start + 1;
  while (lift < hold.end && !standing(lift)) lift++;
  if (lift <= hold.start + 1) lift = Math.min(hold.end, hold.start + fallback);

  const phases: Phase[] = [];
  const push = (kind: PhaseKind, start: number, end: number) => {
    if (end >= start) phases.push({ kind, start, end });
  };
  push("approach", 0, reach - 1);
  push("reach", reach, hold.start - 1);
  if (a.setDown) {
    const setDownGroupStart = a.setDown.frame;
    let place = Math.min(setDownGroupStart, hold.end);
    while (place > lift && !standing(place - 1)) place--;
    if (place === Math.min(setDownGroupStart, hold.end)) place = Math.max(lift, place - fallback);
    push("lift", hold.start, lift - 1);
    push("carry", lift, place - 1);
    push("place", place, hold.end);
  } else {
    push("lift", hold.start, lift - 1);
    push("carry", lift, hold.end);
  }
  push("after", hold.end + 1, n - 1);
  return phases;
}

// ---------- public API ----------

export function detectAnnotations(clip: BvhClip, a: ClipAnalysis, tr: Trajectories = computeTrajectories(clip)): Annotations {
  const hands = detectHands(clip, tr, a);
  return {
    frameCount: clip.frameCount,
    phases: detectPhases(clip, tr, a, hands),
    contacts: {
      ...hands,
      leftFoot: detectFoot(clip, tr, footPoints(a.rig.leftFoot, a.rig.leftToe)),
      rightFoot: detectFoot(clip, tr, footPoints(a.rig.rightFoot, a.rig.rightToe)),
    },
  };
}

/** Sorted, clamped to the clip, overlapping or touching intervals merged. */
export function normalize(ivs: Interval[], frameCount: number): Interval[] {
  const sorted = ivs
    .map((r) => ({ start: Math.max(0, Math.min(frameCount - 1, r.start)), end: Math.max(0, Math.min(frameCount - 1, r.end)) }))
    .filter((r) => r.end >= r.start)
    .sort((x, y) => x.start - y.start);
  const out: Interval[] = [];
  for (const r of sorted) {
    const last = out[out.length - 1];
    if (last && r.start <= last.end + 1) last.end = Math.max(last.end, r.end);
    else out.push({ ...r });
  }
  return out;
}

export function inContact(a: Annotations, track: ContactTrack, frame: number): boolean {
  return a.contacts[track].some((r) => frame >= r.start && frame <= r.end);
}

export function phaseAt(a: Annotations, frame: number): Phase | null {
  return a.phases.find((p) => frame >= p.start && frame <= p.end) ?? null;
}

// ---------- editing (pure: each returns a new Annotations) ----------

/** Move the boundary between phases i and i+1 so phase i+1 starts at `frame`. Each phase keeps at least one frame. */
export function movePhaseBoundary(a: Annotations, i: number, frame: number): Annotations {
  const p = a.phases[i], q = a.phases[i + 1];
  if (!p || !q) return a;
  const f = Math.max(p.start + 1, Math.min(q.end, Math.round(frame)));
  const phases = a.phases.map((x) => ({ ...x }));
  phases[i].end = f - 1;
  phases[i + 1].start = f;
  return { ...a, phases };
}

/** Replace interval `index` on a track, kept inside the clip and clear of its neighbours. */
export function setInterval(a: Annotations, track: ContactTrack, index: number, iv: Interval): Annotations {
  const list = a.contacts[track];
  if (!list[index]) return a;
  const lo = index > 0 ? list[index - 1].end + 1 : 0;
  const hi = index < list.length - 1 ? list[index + 1].start - 1 : a.frameCount - 1;
  let start = Math.round(iv.start), end = Math.round(iv.end);
  start = Math.max(lo, Math.min(start, hi));
  end = Math.max(start, Math.min(end, hi));
  const next = list.map((x, k) => (k === index ? { start, end } : x));
  return { ...a, contacts: { ...a.contacts, [track]: next } };
}

/** Move a whole interval by `delta` frames, stopping at neighbours and the clip ends. */
export function shiftInterval(a: Annotations, track: ContactTrack, index: number, original: Interval, delta: number): Annotations {
  const list = a.contacts[track];
  if (!list[index]) return a;
  const lo = index > 0 ? list[index - 1].end + 1 : 0;
  const hi = index < list.length - 1 ? list[index + 1].start - 1 : a.frameCount - 1;
  const len = original.end - original.start;
  const start = Math.max(lo, Math.min(hi - len, original.start + Math.round(delta)));
  return setInterval(a, track, index, { start, end: start + len });
}

/** Add an interval centred on `frame` in the free space around it. Returns null if that frame is taken. */
export function addInterval(a: Annotations, track: ContactTrack, frame: number, halfLength: number): { annotations: Annotations; index: number } | null {
  const list = a.contacts[track];
  const f = Math.round(frame);
  if (list.some((r) => f >= r.start && f <= r.end)) return null;
  const before = list.filter((r) => r.end < f).pop();
  const after = list.find((r) => r.start > f);
  const start = Math.max(before ? before.end + 1 : 0, f - halfLength);
  const end = Math.min(after ? after.start - 1 : a.frameCount - 1, f + halfLength);
  const next = [...list, { start, end }].sort((x, y) => x.start - y.start);
  return { annotations: { ...a, contacts: { ...a.contacts, [track]: next } }, index: next.findIndex((r) => r.start === start) };
}

export function removeInterval(a: Annotations, track: ContactTrack, index: number): Annotations {
  return { ...a, contacts: { ...a.contacts, [track]: a.contacts[track].filter((_, k) => k !== index) } };
}
