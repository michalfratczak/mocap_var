/**
 * The actor's look, shared by the 3D view and the GLB export: one capsule per
 * bone (parent joint to child joint, and joint to End Site), a ball on each
 * joint, a head, coloured by side.
 */
import type { BvhClip } from "./bvh";
import type { PointRef, Rig, Side } from "./rig";

export const SIDE_COLORS: Record<Side, string> = {
  left: "#2f6db5",
  right: "#d9822b",
  center: "#6b7280",
};

/** Bone radius in cm, by joint name. Order matters: first match wins. */
const RADII: [RegExp, number][] = [
  [/thumb/i, 1.4],
  [/finger|index|middle|ring|pinky/i, 1.6],
  [/hand|wrist/i, 2.2],
  [/radius|forearm|lowerarm|elbow/i, 2.6],
  [/humerus|upperarm|arm|shoulder/i, 3.2],
  [/clavicle|collar/i, 2.6],
  [/toe/i, 2.2],
  [/foot|ankle/i, 2.8],
  [/femur|thigh|upleg/i, 4.4],
  [/tibia|shin|calf|leg|knee/i, 3.4],
  [/hip/i, 3.6],
  [/neck/i, 3.0],
  [/back|spine|thorax|chest|torso|pelvis|root/i, 5.0],
];

export function radiusFor(name: string): number {
  for (const [re, r] of RADII) if (re.test(name)) return r;
  return 2.5;
}

export interface BoneSegment {
  from: PointRef;
  to: PointRef;
  /** cm */
  radius: number;
  side: Side;
}

/** One segment per distinct bone: parent joint -> child joint, and joint -> End Site (not the head's: it gets a ball). */
export function boneSegments(clip: BvhClip, rig: Rig): BoneSegment[] {
  const out: BoneSegment[] = [];
  const seen = new Set<string>();
  clip.joints.forEach((jt, j) => {
    if (jt.parent >= 0) {
      const key = `${jt.parent}:${jt.offset.map((v) => v.toFixed(4)).join(",")}`;
      if (!seen.has(key) && Math.hypot(...jt.offset) > 1e-6) {
        seen.add(key);
        out.push({
          from: { joint: jt.parent, end: false }, to: { joint: j, end: false },
          radius: radiusFor(clip.joints[jt.parent].name), side: rig.side[jt.parent],
        });
      }
    }
    if (jt.endSite && j !== rig.head) {
      out.push({ from: { joint: j, end: false }, to: { joint: j, end: true }, radius: radiusFor(jt.name), side: rig.side[j] });
    }
  });
  return out;
}

/** Ball radius on each joint (0 for none): as wide as its widest bone. */
export function jointRadii(clip: BvhClip, segments: BoneSegment[]): number[] {
  const r = new Array<number>(clip.joints.length).fill(0);
  for (const s of segments) {
    for (const j of [s.from.joint, s.to.end ? -1 : s.to.joint]) if (j >= 0) r[j] = Math.max(r[j], s.radius);
  }
  return r.map((x) => x * 1.05);
}

/** The head ball between the head joint and its End Site: centre (0 to 1 along) and radius from the head's length. */
export function headBall(length: number): { along: number; radius: number } {
  return { along: 0.55, radius: Math.min(12, Math.max(7, length * 0.6)) };
}
