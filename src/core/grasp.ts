/**
 * Where the hands hold the object.
 *
 * Object local frame: cm, Y up, bottom centre at the origin. With the object's
 * turn at 0, local +X points to the actor's left and +Z away from the actor.
 *
 * One hand when the object is at most 15 cm across (its wider horizontal
 * side) and at most 40 cm tall; otherwise two hands. One hand holds the object
 * where its palm faces when it grabs in the captured motion, so the wrist
 * hardly has to turn: a short object (up to 12 cm tall) anywhere on the side
 * or top the palm faces, a taller one on the side the palm faces, a little
 * below half its height. Without that (no thumb in the skeleton to tell the
 * palm side), a short object is taken from the top and a taller one from the
 * side facing the actor. Two hands take the sides facing the actor's left and
 * right, at half height. Each grasp point is where a ray from that direction
 * first hits the mesh, so curved and uneven objects are held on their real
 * surface, not their bounding box.
 */
import type { Hand } from "./analysis";
import type { Vec3 } from "./math";
import type { Surface } from "./surface";

export const GRASP = {
  /** Widest an object can be across for one hand. */
  oneHandMaxAcrossCm: 15,
  oneHandMaxHeightCm: 40,
  /** One hand takes objects up to this tall from the top. */
  topGraspMaxHeightCm: 12,
  /** The palm centre sits this far off the surface (half a hand's thickness). */
  palmOffsetCm: 2,
  /** Grasp heights, as a fraction of the object's height. */
  twoHandHeight: 0.5,
  oneHandHeight: 0.45,
};

export type GraspMode = "auto" | "one" | "two";

export interface Grasp {
  hand: Hand;
  /** On the surface, object local frame. */
  point: Vec3;
  /** Outward unit normal of the surface there. */
  normal: Vec3;
  edited: boolean;
}

export interface GraspPlan {
  hands: 1 | 2;
  /** What the size rule picks, whatever the mode. */
  autoHands: 1 | 2;
  reason: string;
  grasps: Grasp[];
}

const fmt = (v: number) => (Math.round(v * 10) / 10).toString();

/** How many hands an object of this size (width, height, depth in cm) needs, and why. */
export function handsForSize(size: Vec3): { hands: 1 | 2; reason: string } {
  const [w, h, d] = size;
  const across = Math.max(w, d);
  if (across > GRASP.oneHandMaxAcrossCm) {
    return { hands: 2, reason: `${fmt(across)} cm across is too wide for one hand (up to ${GRASP.oneHandMaxAcrossCm} cm).` };
  }
  if (h > GRASP.oneHandMaxHeightCm) {
    return { hands: 2, reason: `${fmt(h)} cm tall is too big for one hand (up to ${GRASP.oneHandMaxHeightCm} cm).` };
  }
  return { hands: 1, reason: `${fmt(across)} cm across fits in one hand (up to ${GRASP.oneHandMaxAcrossCm} cm).` };
}

/** A horizontal direction given in the actor's frame (x left, z forward), in the object's local frame. */
export function fromBody(yawDeg: number, bx: number, bz: number): Vec3 {
  return fromBody3(yawDeg, [bx, 0, bz]);
}

/** A direction given in the actor's frame (x left, y up, z forward), in the object's local frame. */
export function fromBody3(yawDeg: number, v: Vec3): Vec3 {
  const t = (-yawDeg * Math.PI) / 180;
  const c = Math.cos(t), s = Math.sin(t);
  return [c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]];
}

/** Grasp where a ray towards `centre` along the unit `dir` (the way the palm faces) first hits the object. */
function graspAlong(surface: Surface, size: Vec3, hand: Hand, dir: Vec3, centre: Vec3): Grasp {
  const r = Math.hypot(...size) + 10;
  const hit = surface.raycast([centre[0] - dir[0] * r, centre[1] - dir[1] * r, centre[2] - dir[2] * r], dir);
  const g = hit ?? surface.closestPoint([centre[0] - (dir[0] * size[0]) / 2, centre[1] - (dir[1] * size[1]) / 2, centre[2] - (dir[2] * size[2]) / 2], centre);
  return { hand, point: g.point, normal: g.normal, edited: false };
}

/** Grasp where a horizontal ray, coming from direction `from` at height `y`, first hits the object. */
function graspFrom(surface: Surface, size: Vec3, hand: Hand, from: Vec3, y: number): Grasp {
  const r = Math.hypot(size[0], size[2]) + 10;
  const hit = surface.raycast([from[0] * r, y, from[2] * r], [-from[0], 0, -from[2]]);
  const g = hit ?? surface.closestPoint([(from[0] * size[0]) / 2, y, (from[2] * size[2]) / 2], [0, size[1] / 2, 0]);
  return { hand, point: g.point, normal: g.normal, edited: false };
}

function graspTop(surface: Surface, size: Vec3, hand: Hand): Grasp {
  const hit = surface.raycast([0, size[1] + 10, 0], [0, -1, 0]);
  const g = hit ?? surface.closestPoint([0, size[1], 0], [0, size[1] / 2, 0]);
  return { hand, point: g.point, normal: g.normal, edited: false };
}

/**
 * Plan the grasps for an object of `size` (its local bounding box) turned
 * `yawDeg` relative to the actor. `holder` is the hand that picks it up, and
 * `palm` the way its palm faces when it grabs, in the actor's frame (x left,
 * y up, z forward), if known.
 */
export function planGrasps(surface: Surface, size: Vec3, holder: Hand, mode: GraspMode, yawDeg: number, palm: Vec3 | null = null): GraspPlan {
  const auto = handsForSize(size);
  const hands = mode === "auto" ? auto.hands : mode === "one" ? 1 : 2;
  const reason = mode === "auto"
    ? auto.reason
    : `Set by you. By size it would be ${auto.hands === 1 ? "one hand" : "two hands"}: ${auto.reason}`;
  const h = size[1];
  if (hands === 1) {
    const short = h <= GRASP.topGraspMaxHeightCm;
    const p = palm ? fromBody3(yawDeg, palm) : null;
    const flat = p ? Math.hypot(p[0], p[2]) : 0;
    let g: Grasp;
    if (p && short) g = graspAlong(surface, size, holder, p, [0, h / 2, 0]);
    else if (p && flat > 0.3) g = graspFrom(surface, size, holder, [-p[0] / flat, 0, -p[2] / flat], h * GRASP.oneHandHeight);
    else if (short || p) g = graspTop(surface, size, holder);
    else g = graspFrom(surface, size, holder, fromBody(yawDeg, 0, -1), h * GRASP.oneHandHeight);
    return { hands, autoHands: auto.hands, reason, grasps: [g] };
  }
  const y = h * GRASP.twoHandHeight;
  return {
    hands,
    autoHands: auto.hands,
    reason,
    grasps: [
      graspFrom(surface, size, "right", fromBody(yawDeg, -1, 0), y),
      graspFrom(surface, size, "left", fromBody(yawDeg, 1, 0), y),
    ],
  };
}

/** Replace planned grasps with the user's edited ones, hand by hand. */
export function withEdits(plan: GraspPlan, edits: Partial<Record<Hand, Grasp>>): GraspPlan {
  return { ...plan, grasps: plan.grasps.map((g) => edits[g.hand] ?? g) };
}

/** Where the palm centre should be for a grasp (object local). */
export function palmTarget(g: Grasp): Vec3 {
  const o = GRASP.palmOffsetCm;
  return [g.point[0] + g.normal[0] * o, g.point[1] + g.normal[1] * o, g.point[2] + g.normal[2] * o];
}

/** The point the object hangs from: the one grasp's palm target, or the middle of two. */
export function anchorOf(plan: GraspPlan): Vec3 {
  const ts = plan.grasps.map(palmTarget);
  if (ts.length === 1) return ts[0];
  return [(ts[0][0] + ts[1][0]) / 2, (ts[0][1] + ts[1][1]) / 2, (ts[0][2] + ts[1][2]) / 2];
}
