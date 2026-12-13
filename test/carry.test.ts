import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { analyzeClip } from "../src/core/analysis";
import { detectAnnotations, type Annotations } from "../src/core/annotations";
import { parseBvh } from "../src/core/bvh";
import { bodyMotion, handGaps, objectToWorld, objectTrack, type CarrySetup, type ObjectTrack } from "../src/core/carry";
import { applyCleanup, detectJitter } from "../src/core/cleanup";
import { GRASP, palmTarget, planGrasps, withEdits } from "../src/core/grasp";
import type { Vec3 } from "../src/core/math";
import { Surface } from "../src/core/surface";

const load = (n: string) => parseBvh(readFileSync(fileURLToPath(new URL(`fixtures/${n}.bvh`, import.meta.url)), "utf8"));

/** A test object as the app places it: bottom centre at the origin. */
function placed(geo: THREE.BufferGeometry): { surface: Surface; size: Vec3 } {
  geo.computeBoundingBox();
  const b = geo.boundingBox!;
  geo.translate(-(b.min.x + b.max.x) / 2, -b.min.y, -(b.min.z + b.max.z) / 2);
  const s = b.getSize(new THREE.Vector3());
  const surface = new Surface(geo);
  surface.setTransform(new THREE.Matrix4());
  return { surface, size: [s.x, s.y, s.z] };
}
const bottle = () => new THREE.LatheGeometry(
  [[0, 0], [3.6, 0], [4, 1], [4, 20], [3.2, 24], [1.4, 27], [1.4, 31], [0, 31]].map(([x, y]) => new THREE.Vector2(x, y)), 32);
const near = (a: ArrayLike<number>, b: ArrayLike<number>, tol: number) => {
  for (let i = 0; i < b.length; i++) expect(Math.abs(a[i] - b[i])).toBeLessThan(tol);
};

describe("surface queries", () => {
  it("works through a unit, up-axis and position change", () => {
    // In file units (dm), Z up: 4 wide, 3 tall (z), 2 deep (y).
    const s = new Surface(new THREE.BoxGeometry(4, 2, 3));
    s.setTransform(new THREE.Matrix4().makeTranslation(0, 15, 0)
      .multiply(new THREE.Matrix4().makeRotationX(-Math.PI / 2))
      .multiply(new THREE.Matrix4().makeScale(10, 10, 10)));
    // Local: 40 wide, 30 tall, 20 deep, bottom at y = 0.
    const side = s.raycast([-50, 10, 0], [1, 0, 0])!;
    near(side.point, [-20, 10, 0], 1e-4);
    near(side.normal, [-1, 0, 0], 1e-6);
    expect(side.distance).toBeCloseTo(30, 4);
    const top = s.raycast([5, 100, 5], [0, -1, 0])!;
    near(top.point, [5, 30, 5], 1e-4);
    near(top.normal, [0, 1, 0], 1e-6);
    expect(top.distance).toBeCloseTo(70, 4);
    const c = s.closestPoint([0, 15, 25], [0, 15, 0]);
    near(c.point, [0, 15, 10], 1e-4);
    near(c.normal, [0, 0, 1], 1e-6);
    expect(c.distance).toBeCloseTo(15, 4);
    expect(s.raycast([-50, 40, 0], [1, 0, 0])).toBeNull();
  });

  it("merges every mesh in an object, keeping their placement", () => {
    const root = new THREE.Group();
    const a = new THREE.Mesh(new THREE.BoxGeometry(10, 10, 10));
    const b = new THREE.Mesh(new THREE.BoxGeometry(10, 10, 10));
    a.position.x = -30;
    b.position.x = 30;
    const holder = new THREE.Group();
    holder.add(b);
    root.add(a, holder);
    root.position.set(500, 0, 0); // the root's own placement is not part of its content
    const s = Surface.fromObject(root);
    s.setTransform(new THREE.Matrix4());
    expect(s.triangles).toBe(24);
    near(s.raycast([-100, 0, 0], [1, 0, 0])!.point, [-35, 0, 0], 1e-4);
    near(s.raycast([100, 0, 0], [-1, 0, 0])!.point, [35, 0, 0], 1e-4);
  });
});

describe("grasp planning", () => {
  it("holds a 10 cm cube with one hand, from the top", () => {
    const { surface, size } = placed(new THREE.BoxGeometry(10, 10, 10));
    const p = planGrasps(surface, size, "right", "auto", 0);
    expect(p.hands).toBe(1);
    expect(p.reason).toMatch(/fits in one hand/);
    expect(p.grasps).toHaveLength(1);
    expect(p.grasps[0].hand).toBe("right");
    near(p.grasps[0].point, [0, 10, 0], 1e-4);
    near(p.grasps[0].normal, [0, 1, 0], 1e-6);
    near(palmTarget(p.grasps[0]), [0, 10 + GRASP.palmOffsetCm, 0], 1e-4);
  });

  it("holds a bottle with one hand, on the side facing the actor", () => {
    const { surface, size } = placed(bottle());
    const p = planGrasps(surface, size, "left", "auto", 0);
    expect(p.hands).toBe(1);
    const g = p.grasps[0];
    expect(g.hand).toBe("left");
    expect(g.point[1]).toBeCloseTo(31 * GRASP.oneHandHeight, 4);
    expect(g.point[2]).toBeGreaterThan(-4.01);
    expect(g.point[2]).toBeLessThan(-3.9);
    expect(g.normal[2]).toBeLessThan(-0.98);
  });

  it("holds wide objects with two hands, at the actor's left and right", () => {
    for (const [geo, half, y] of [
      [new THREE.BoxGeometry(40, 30, 30), 20, 15],
      [new THREE.BoxGeometry(70, 5, 40), 35, 2.5],
      [new THREE.SphereGeometry(12, 64, 32), 12, 12],
    ] as const) {
      const { surface, size } = placed(geo);
      const p = planGrasps(surface, size, "right", "auto", 0);
      expect(p.hands).toBe(2);
      expect(p.reason).toMatch(/too wide/);
      const r = p.grasps.find((g) => g.hand === "right")!, l = p.grasps.find((g) => g.hand === "left")!;
      expect(r.point[0]).toBeCloseTo(-half, 1); // the actor's right is local -X
      expect(l.point[0]).toBeCloseTo(half, 1);
      expect(r.point[1]).toBeCloseTo(y, 4);
      expect(r.normal[0]).toBeLessThan(-0.98);
      expect(l.normal[0]).toBeGreaterThan(0.98);
    }
  });

  it("uses two hands for a tall object", () => {
    const { surface, size } = placed(new THREE.CylinderGeometry(6, 6, 60, 24));
    const p = planGrasps(surface, size, "right", "auto", 0);
    expect(p.hands).toBe(2);
    expect(p.reason).toMatch(/too big/);
  });

  it("grips the faces that face the actor's sides when the object is turned", () => {
    const { surface, size } = placed(new THREE.BoxGeometry(40, 30, 30));
    const p = planGrasps(surface, size, "right", "auto", 90);
    near(p.grasps.find((g) => g.hand === "right")!.point, [0, 15, -15], 1e-3);
    near(p.grasps.find((g) => g.hand === "left")!.point, [0, 15, 15], 1e-3);
  });

  it("follows a forced mode, and the user's edits", () => {
    const { surface, size } = placed(new THREE.BoxGeometry(40, 30, 30));
    const one = planGrasps(surface, size, "right", "one", 0);
    expect(one.hands).toBe(1);
    expect(one.autoHands).toBe(2);
    expect(one.reason).toMatch(/^Set by you/);
    near(one.grasps[0].point, [0, 30 * GRASP.oneHandHeight, -15], 1e-3);
    const two = planGrasps(surface, size, "right", "two", 0);
    const edited = withEdits(two, { left: { hand: "left", point: [20, 25, 5], normal: [1, 0, 0], edited: true } });
    expect(edited.grasps.find((g) => g.hand === "left")!.point).toEqual([20, 25, 5]);
    expect(edited.grasps.find((g) => g.hand === "right")).toEqual(two.grasps.find((g) => g.hand === "right"));
  });
});

describe("object motion in 69_70", () => {
  const raw = load("69_70");
  const clip = applyCleanup(raw, detectJitter(raw));
  const a = analyzeClip(clip);
  const ann = detectAnnotations(clip, a);
  const body = bodyMotion(clip, a);
  const n = clip.frameCount;
  const box = placed(new THREE.BoxGeometry(40, 30, 30));
  const cube = placed(new THREE.BoxGeometry(10, 10, 10));
  const setup = (o: typeof box, over: Partial<CarrySetup> = {}): CarrySetup => ({
    size: o.size, plan: planGrasps(o.surface, o.size, "right", "auto", 0), yawDeg: 0, keepUpright: true, setsDown: true, ...over,
  });
  const boxSetup = setup(box);
  const track = objectTrack(body, ann, "right", boxSetup);
  const P = (t: ObjectTrack, f: number): Vec3 => [t.pos[f * 3], t.pos[f * 3 + 1], t.pos[f * 3 + 2]];
  const lowest = (t: ObjectTrack, f: number, size: Vec3) => {
    let low = Infinity;
    for (const x of [-size[0] / 2, size[0] / 2]) for (const y of [0, size[1]]) for (const z of [-size[2] / 2, size[2] / 2]) {
      low = Math.min(low, objectToWorld(t, f, [x, y, z])[1]);
    }
    return low;
  };

  it("measures the actor turning", () => {
    const turn = Math.abs(body.yaw[n - 1] - body.yaw[0]) * (180 / Math.PI);
    expect(turn).toBeGreaterThan(80);
    expect(turn).toBeLessThan(180);
  });

  it("rests on the floor at the pickup until the right hand grabs it", () => {
    expect(track.holder).toBe("right");
    expect(track.hold).toEqual(ann.contacts.rightHand[0]);
    for (let f = 0; f <= track.hold!.start; f++) near(P(track, f), P(track, 0), 1e-9);
    expect(P(track, 0)[1]).toBeCloseTo(a.floorY, 9);
    const pick = a.pickup!.point;
    expect(Math.hypot(P(track, 0)[0] - pick[0], P(track, 0)[2] - pick[2])).toBeLessThan(25);
  });

  it("ends on the floor at the set-down", () => {
    for (let f = track.hold!.end; f < n; f++) near(P(track, f), P(track, n - 1), 1e-9);
    expect(P(track, n - 1)[1]).toBeCloseTo(a.floorY, 9);
    const set = a.setDown!.point;
    expect(Math.hypot(P(track, n - 1)[0] - set[0], P(track, n - 1)[2] - set[2])).toBeLessThan(25);
  });

  it("moves smoothly, stays upright and never goes through the floor", () => {
    for (let f = 0; f < n; f++) {
      if (f > 0) expect(Math.hypot(...([0, 1, 2].map((k) => track.pos[f * 3 + k] - track.pos[f * 3 - 3 + k])) as Vec3)).toBeLessThan(2.5);
      const up = objectToWorld({ ...track, pos: new Float64Array(n * 3) }, f, [0, 1, 0]);
      near(up, [0, 1, 0], 1e-9);
      expect(lowest(track, f, box.size)).toBeGreaterThan(a.floorY - 1e-9);
    }
  });

  it("is carried with the box centred between the hands, so each hand must move out to a side", () => {
    expect(track.anchorOffset[0]).toBeGreaterThan(3); // anchor is to the left of the right palm
    expect(track.anchorOffset[0]).toBeLessThan(12);
    const gaps = handGaps(body, track, boxSetup.plan, ann);
    for (const g of gaps) {
      expect(g.used).toBe(true);
      expect(g.max).toBeGreaterThan(10); // hands about 14 cm apart, box sides 44 cm apart
      expect(g.max).toBeLessThan(25);
    }
  });

  it("keeps a small object in the hand: the gap never grows beyond the one at the grab", () => {
    const s = setup(cube);
    expect(s.plan.hands).toBe(1);
    const t = objectTrack(body, ann, "right", s);
    const [left, right] = handGaps(body, t, s.plan, ann);
    expect(left.used).toBe(false);
    expect(right.atStart).toBeLessThan(6);
    expect(right.max).toBeLessThanOrEqual(right.atStart + 1e-6);
    for (let f = t.liftEnd; f < t.placeStart; f++) expect(right.series[f]).toBeLessThan(1e-6);
  });

  it("follows edits to the hand contacts", () => {
    const later = Math.round(0.3 / clip.frameTime);
    const iv = ann.contacts.rightHand[0];
    const edited: Annotations = { ...ann, contacts: { ...ann.contacts, rightHand: [{ start: iv.start + later, end: iv.end }] } };
    const t = objectTrack(body, edited, "right", boxSetup);
    expect(t.hold!.start).toBe(iv.start + later);
    near(P(t, iv.start + later - 1), P(t, 0), 1e-9);

    const none: Annotations = { ...ann, contacts: { ...ann.contacts, rightHand: [], leftHand: [] } };
    const still = objectTrack(body, none, "right", boxSetup, a.pickup!.frame);
    expect(still.hold).toBeNull();
    for (let f = 0; f < n; f++) near(P(still, f), P(still, 0), 1e-9);
  });

  it("tilts with the hand when not kept upright, and still lands upright", () => {
    const t = objectTrack(body, ann, "right", setup(box, { keepUpright: false }));
    let maxTilt = 0, maxStep = 0;
    for (let f = 0; f < n; f++) {
      const up = objectToWorld({ ...t, pos: new Float64Array(n * 3) }, f, [0, 1, 0]);
      maxTilt = Math.max(maxTilt, Math.acos(Math.min(1, up[1])) * (180 / Math.PI));
      if (f > 0) {
        const d = Math.abs(t.rot[f * 4] * t.rot[f * 4 - 4] + t.rot[f * 4 + 1] * t.rot[f * 4 - 3] + t.rot[f * 4 + 2] * t.rot[f * 4 - 2] + t.rot[f * 4 + 3] * t.rot[f * 4 - 1]);
        maxStep = Math.max(maxStep, 2 * Math.acos(Math.min(1, d)) * (180 / Math.PI));
      }
    }
    expect(maxTilt).toBeGreaterThan(5);
    expect(maxStep).toBeLessThan(5);
    near(objectToWorld({ ...t, pos: new Float64Array(n * 3) }, n - 1, [0, 1, 0]), [0, 1, 0], 1e-9);
  });
});

describe("object motion in 115_01", () => {
  it("stays where it is let go when there is no set-down", () => {
    const clip = load("115_01");
    const a = analyzeClip(clip);
    const ann = detectAnnotations(clip, a);
    const box = placed(new THREE.BoxGeometry(40, 30, 30));
    const plan = planGrasps(box.surface, box.size, a.pickup!.hand, "auto", 0);
    const t = objectTrack(bodyMotion(clip, a), ann, a.pickup!.hand, { size: box.size, plan, yawDeg: 0, keepUpright: true, setsDown: !!a.setDown });
    expect(a.setDown).toBeNull();
    const f = clip.frameCount - 1;
    expect(t.hold!.end).toBeLessThan(f);
    expect(t.pos[f * 3 + 1] - a.floorY).toBeGreaterThan(20);
  });
});
