/**
 * Finds the body parts the tool needs (hands, head, sides) by joint name.
 * Knows the CMU names (lhand, rfingers, ...) and common alternatives
 * (LeftHand, hand_l, ...).
 */
import type { BvhClip } from "./bvh";

export type Side = "left" | "right" | "center";

/** A point on the body: a joint's position, or its End Site when `end` is true. */
export interface PointRef {
  joint: number;
  end: boolean;
}

export interface Rig {
  root: number;
  head: number;
  leftHand: number;
  rightHand: number;
  /** Fingertip-most point of each hand, used to find where the hand touches things. */
  leftTip: PointRef | null;
  rightTip: PointRef | null;
  /** Ankle joints, -1 if not found. */
  leftFoot: number;
  rightFoot: number;
  /** Toe tips (End Site below the foot). */
  leftToe: PointRef | null;
  rightToe: PointRef | null;
  side: Side[];
}

const LEFT_HAND = [/^l_?hand$/i, /^left_?hand$/i, /^hand_?l$/i, /^l_?wrist$/i, /^left_?wrist$/i];
const RIGHT_HAND = [/^r_?hand$/i, /^right_?hand$/i, /^hand_?r$/i, /^r_?wrist$/i, /^right_?wrist$/i];
const HEAD = [/^head$/i, /head/i];
const LEFT_FOOT = [/^l_?foot$/i, /^left_?foot$/i, /^foot_?l$/i, /^l_?ankle$/i, /^left_?ankle$/i];
const RIGHT_FOOT = [/^r_?foot$/i, /^right_?foot$/i, /^foot_?r$/i, /^r_?ankle$/i, /^right_?ankle$/i];

function find(clip: BvhClip, patterns: RegExp[]): number {
  for (const p of patterns) {
    const i = clip.joints.findIndex((j) => p.test(j.name));
    if (i >= 0) return i;
  }
  return -1;
}

export function sideOf(name: string, names: Set<string>): Side {
  if (/left/i.test(name) || /(^|_)l$/i.test(name) || /^l_/i.test(name)) return "left";
  if (/right/i.test(name) || /(^|_)r$/i.test(name) || /^r_/i.test(name)) return "right";
  // CMU style: "lfemur" / "rfemur" when the mirrored name exists.
  const c = name[0];
  if ((c === "l" || c === "r") && names.has((c === "l" ? "r" : "l") + name.slice(1))) {
    return c === "l" ? "left" : "right";
  }
  return "center";
}

/** The fingertip-most End Site below `hand`, preferring a finger chain. */
function tipOf(clip: BvhClip, hand: number): PointRef | null {
  if (hand < 0) return null;
  const leaves: number[] = [];
  const walk = (j: number) => {
    const jt = clip.joints[j];
    if (jt.endSite) leaves.push(j);
    jt.children.forEach(walk);
  };
  walk(hand);
  const finger = leaves.find((j) => /finger|index|middle/i.test(clip.joints[j].name) && !/thumb/i.test(clip.joints[j].name));
  const pick = finger ?? leaves.find((j) => !/thumb/i.test(clip.joints[j].name)) ?? leaves[0];
  return pick === undefined ? { joint: hand, end: false } : { joint: pick, end: true };
}

export function resolveRig(clip: BvhClip): Rig {
  const names = new Set(clip.joints.map((j) => j.name));
  const leftHand = find(clip, LEFT_HAND);
  const rightHand = find(clip, RIGHT_HAND);
  const leftFoot = find(clip, LEFT_FOOT);
  const rightFoot = find(clip, RIGHT_FOOT);
  return {
    root: 0,
    head: find(clip, HEAD),
    leftHand,
    rightHand,
    leftTip: tipOf(clip, leftHand),
    rightTip: tipOf(clip, rightHand),
    leftFoot,
    rightFoot,
    leftToe: tipOf(clip, leftFoot),
    rightToe: tipOf(clip, rightFoot),
    side: clip.joints.map((j) => sideOf(j.name, names)),
  };
}
