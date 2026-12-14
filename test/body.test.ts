import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { analyzeClip } from "../src/core/analysis";
import { detectAnnotations } from "../src/core/annotations";
import { ARM_IK, findArm, palmFacing } from "../src/core/armIk";
import { AVOID, BODY, adaptBody, findSpine, syncHands, type AdaptResult } from "../src/core/body";
import { parseBvh } from "../src/core/bvh";
import { bodyMotion, holdOf, objectTrack } from "../src/core/carry";
import { applyCleanup, detectJitter } from "../src/core/cleanup";
import { FEET, groundFeet } from "../src/core/feet";
import { planGrasps, type GraspPlan } from "../src/core/grasp";
import type { Vec3 } from "../src/core/math";
import { computeTrajectories } from "../src/core/skeleton";
import { Surface } from "../src/core/surface";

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
const lathe = (pts: number[][]) => new THREE.LatheGeometry(pts.map(([x, y]) => new THREE.Vector2(x, y)), 32);

/** The five objects of the plan, plus the sample bottle. */
const OBJECTS: Record<string, () => THREE.BufferGeometry> = {
  "10 cm cube": () => new THREE.BoxGeometry(10, 10, 10),
  "bottle": () => lathe([[0, 0], [3.6, 0], [4, 1], [4, 20], [3.2, 24], [1.4, 27], [1.4, 31], [0, 31]]),
  "40x30x30 box": () => new THREE.BoxGeometry(40, 30, 30),
  "60 cm vase": () => lathe([[0, 0], [7, 0], [10, 8], [12, 25], [11.8, 30], [10, 40], [6, 52], [5, 56], [7, 60], [0, 60]]),
  "70x5x40 tray": () => new THREE.BoxGeometry(70, 5, 40),
  "ball": () => new THREE.SphereGeometry(12, 32, 16),
};

/** The whole adaptation as the app runs it, for one clip and every object. */
function adaptAll(name: string, fit = true) {
  const raw = parseBvh(readFileSync(fileURLToPath(new URL(`fixtures/${name}.bvh`, import.meta.url)), "utf8"));
  const clip = applyCleanup(raw, detectJitter(raw));
  const a = analyzeClip(clip);
  const ann = detectAnnotations(clip, a);
  const ground = groundFeet(clip, a, ann).clip;
  const body = bodyMotion(ground, a);
  const held = holdOf(ann, a.pickup?.hand ?? null)!;
  const palm = palmFacing(ground, findArm(ground, a.rig, held.holder), held.hold.start, body.yaw[held.hold.start]);
  const results: Record<string, AdaptResult & { plan: GraspPlan; added: number }> = {};
  for (const k of Object.keys(OBJECTS)) {
    const o = placed(OBJECTS[k]());
    const plan = planGrasps(o.surface, o.size, held.holder, "auto", 0, palm);
    const track = objectTrack(body, ann, held.holder, { size: o.size, plan, yawDeg: 0, keepUpright: true, setsDown: !!a.setDown }, a.pickup?.frame ?? 0);
    const sync = syncHands(ann, plan, held.holder);
    const r = adaptBody(ground, a.rig, {
      track, plan, ann: sync.ann, surface: o.surface, size: o.size, floorY: a.floorY, yaw: body.yaw, fit, avoid: true,
    });
    results[k] = { ...r, plan, added: sync.added.left.length + sync.added.right.length };
  }
  return { clip, ground, a, ann, held, results };
}

describe("both hands hold together", () => {
  const raw = parseBvh(readFileSync(fileURLToPath(new URL("fixtures/69_70.bvh", import.meta.url)), "utf8"));
  const clip = applyCleanup(raw, detectJitter(raw));
  const a = analyzeClip(clip);
  const ann = detectAnnotations(clip, a);
  const held = holdOf(ann, "right")!;
  const box = placed(OBJECTS["40x30x30 box"]()), cube = placed(OBJECTS["10 cm cube"]());

  it("makes the other hand hold whenever the holding hand does, for two-hand grasps", () => {
    const plan = planGrasps(box.surface, box.size, "right", "two", 0, null);
    const sync = syncHands(ann, plan, "right");
    // In 69_70 the left hand joins late: it now holds from the pickup.
    expect(sync.added.left.length).toBeGreaterThan(0);
    expect(sync.added.right).toEqual([]);
    const covers = (f: number) => sync.ann.contacts.leftHand.some((iv) => f >= iv.start && f <= iv.end);
    for (let f = held.hold.start; f <= held.hold.end; f++) expect(covers(f), `frame ${f}`).toBe(true);
    // Nothing else changes.
    expect(sync.ann.contacts.rightHand).toEqual(ann.contacts.rightHand);
    expect(sync.ann.phases).toEqual(ann.phases);
  });

  it("leaves one-hand grasps alone", () => {
    const plan = planGrasps(cube.surface, cube.size, "right", "auto", 0, null);
    expect(plan.hands).toBe(1);
    const sync = syncHands(ann, plan, "right");
    expect(sync.ann).toBe(ann);
    expect(sync.added).toEqual({ left: [], right: [] });
  });

  it("finds the CMU spine between the pelvis and the shoulders", () => {
    const spine = findSpine(clip, a.rig, [findArm(clip, a.rig, "left"), findArm(clip, a.rig, "right")])!;
    expect(spine.joints.map((j) => clip.joints[j.joint].name)).toEqual(["lowerback", "upperback", "thorax"]);
  });
});

for (const name of ["69_70", "115_01"]) {
  describe(`whole body in ${name}`, () => {
    const { clip, ground, a, results } = adaptAll(name);
    const all = Object.entries(results);
    // In 69_70 the tray's far edge lies beyond even the deepest squat (the
    // knees already bend as far as they go there); everything else is reached.
    const unreachable = (k: string) => name === "69_70" && k === "70x5x40 tray";

    it("puts every hand on its grasp point, squatting and bending as needed", () => {
      for (const [k, r] of all) {
        for (const h of r.arms.hands.filter((x) => x.status === "moved")) {
          expect(h.reach.value, `${k} ${h.hand}`).toBeLessThan(ARM_IK.toleranceCm);
          expect(h.slip.value, `${k} ${h.hand}`).toBeLessThan(ARM_IK.toleranceCm);
          if (!unreachable(k)) expect(h.outOfReach, `${k} ${h.hand}`).toBe(0);
        }
      }
      expect(results["70x5x40 tray"].arms.hands.some((h) => h.outOfReach > 0)).toBe(name === "69_70");
    });

    it("keeps the body within its limits", () => {
      for (const [k, r] of all) {
        const b = r.fit!.report;
        expect(b.lean.value, k).toBeLessThanOrEqual(BODY.maxLeanDeg + 1e-6);
        expect(b.footMissFrames, k).toBe(0);
        for (const h of r.arms.hands) if (!unreachable(k)) expect(h.limitFrames, `${k} ${h.hand}`).toBe(0);
      }
    });

    it("keeps the hands and forearms out of the object, holding or not", () => {
      for (const [k, r] of all) {
        for (const h of r.arms.hands.filter((x) => x.status === "moved")) {
          expect(h.inside.value, `${k} ${h.hand}`).toBeLessThanOrEqual(ARM_IK.toleranceCm);
          expect(h.insideNear.value, `${k} ${h.hand}`).toBeLessThanOrEqual(AVOID.marginCm);
          expect(h.insideElsewhere.value, `${k} ${h.hand}`).toBeLessThanOrEqual(AVOID.marginCm);
        }
      }
    });

    it("keeps the object out of the legs and torso", () => {
      for (const [k, r] of all) expect(r.bodyInside.value, `${k} ${r.bodyInside.part}`).toBeLessThanOrEqual(ARM_IK.toleranceCm);
    });

    it("keeps planted feet where they were", () => {
      // The body fit bends the legs to keep each ankle where grounding put it.
      const before = computeTrajectories(ground);
      const J = clip.joints.length;
      for (const [k, r] of all) {
        const after = computeTrajectories(r.arms.clip);
        let worst = 0;
        for (const j of [a.rig.leftFoot, a.rig.rightFoot]) {
          for (let f = 0; f < clip.frameCount; f++) {
            const i = (f * J + j) * 3;
            worst = Math.max(worst, Math.hypot(after.pos[i] - before.pos[i], after.pos[i + 1] - before.pos[i + 1], after.pos[i + 2] - before.pos[i + 2]));
          }
        }
        expect(worst, k).toBeLessThan(FEET.toleranceCm / 2);
      }
    });

    it("squats and bends smoothly", () => {
      const J = clip.joints.length;
      const accel = (P: Float64Array, f: number, j: number) =>
        Math.hypot(...[0, 1, 2].map((k) => P[(f * J + j) * 3 + k] - 2 * P[((f - 1) * J + j) * 3 + k] + P[((f - 2) * J + j) * 3 + k]));
      const before = computeTrajectories(ground);
      const watch = [a.rig.root, a.rig.head, a.rig.leftHand, a.rig.rightHand];
      for (const [k, r] of all) {
        const after = computeTrajectories(r.arms.clip);
        let worst = 0, at = "";
        for (const j of watch) {
          for (let f = 2; f < clip.frameCount; f++) {
            const d = accel(after.pos, f, j) - accel(before.pos, f, j);
            if (d > worst) [worst, at] = [d, `${clip.joints[j].name} at ${(f * clip.frameTime).toFixed(2)} s`];
          }
        }
        // cm per frame squared: at most a 70 cm/s change of speed from one
        // frame to the next (the worst is a hand stopping on the resting
        // object as it grabs it, or setting off with it).
        expect(worst, `${k}: ${at}`).toBeLessThan(0.6);
        let dl = 0;
        for (let f = 1; f < clip.frameCount; f++) dl = Math.max(dl, Math.abs(r.fit!.lean[f] - r.fit!.lean[f - 1]));
        expect(dl * 180 / Math.PI, k).toBeLessThan(1.5);
      }
    });
  });
}

describe("small objects in 69_70", () => {
  const { results } = adaptAll("69_70");

  it("leave the body about as captured", () => {
    for (const k of ["10 cm cube", "bottle"]) {
      const r = results[k];
      expect(r.fit!.report.squat.value, k).toBeLessThan(1);
      expect(r.fit!.report.lean.value, k).toBeLessThan(5);
      expect(r.moved.value, k).toBe(0);
      expect(r.added, k).toBe(0);
    }
  });

  it("move a big object forward only as far as it must go to clear the legs", () => {
    const box = results["40x30x30 box"];
    expect(box.moved.value).toBeGreaterThan(5);
    expect(box.moved.value).toBeLessThan(30);
    expect(box.bodyInside.value).toBeLessThanOrEqual(ARM_IK.toleranceCm);
  });
});

