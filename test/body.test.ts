import { describe, expect, it } from "vitest";
import { analyzeClip } from "../src/core/analysis";
import { detectAnnotations } from "../src/core/annotations";
import { ARM_IK, findArm } from "../src/core/armIk";
import { AVOID, BODY, findSpine, syncHands } from "../src/core/body";
import { holdOf } from "../src/core/carry";
import { applyCleanup, detectJitter } from "../src/core/cleanup";
import { FEET } from "../src/core/feet";
import { planGrasps } from "../src/core/grasp";
import { computeTrajectories } from "../src/core/skeleton";
import { adaptAll, loadClip, OBJECTS, placed } from "./pipeline";

describe("both hands hold together", () => {
  const raw = loadClip("69_70");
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

    it("puts every hand on its grasp point, squatting and bending as needed", () => {
      for (const [k, r] of all) {
        for (const h of r.arms.hands.filter((x) => x.status === "moved")) {
          expect(h.reach.value, `${k} ${h.hand}`).toBeLessThan(ARM_IK.toleranceCm / 2);
          expect(h.slip.value, `${k} ${h.hand}`).toBeLessThan(ARM_IK.toleranceCm / 2);
          expect(h.outOfReach, `${k} ${h.hand}`).toBe(0);
        }
      }
    });

    it("turns a collarbone only where squatting and bending are not enough", () => {
      // In 69_70 the knees already bend as far as they go when the tray is
      // picked up from the floor, and the spine is bent the full 35° more:
      // the left collarbone makes up the last few centimetres.
      for (const [k, r] of all) {
        if (name === "69_70" && k === "70x5x40 tray") {
          expect(r.collar.value, k).toBeGreaterThan(5);
          expect(r.collar.value, k).toBeLessThanOrEqual(ARM_IK.collarMaxDeg + 1e-6);
        } else expect(r.collar.value, k).toBe(0);
      }
    });

    it("keeps the body within its limits", () => {
      for (const [k, r] of all) {
        const b = r.fit!.report;
        expect(b.lean.value, k).toBeLessThanOrEqual(BODY.maxLeanDeg + 1e-6);
        expect(b.footMissFrames, k).toBe(0);
        for (const h of r.arms.hands) expect(h.limitFrames, `${k} ${h.hand}`).toBe(0);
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

