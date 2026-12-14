import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { analyzeClip } from "../src/core/analysis";
import { detectAnnotations } from "../src/core/annotations";
import { parseBvh } from "../src/core/bvh";
import { applyCleanup, detectJitter } from "../src/core/cleanup";
import { FEET, findLeg, groundFeet, kneeFlex, legMinLength, solveLeg } from "../src/core/feet";
import type { Vec3 } from "../src/core/math";
import { computePose, computeTrajectories, createPose } from "../src/core/skeleton";
import { RAD, add, len, q4, sub, v3 } from "../src/core/vec";

const load = (n: string) => {
  const raw = parseBvh(readFileSync(fileURLToPath(new URL(`fixtures/${n}.bvh`, import.meta.url)), "utf8"));
  const clip = applyCleanup(raw, detectJitter(raw));
  const a = analyzeClip(clip);
  return { clip, a, ann: detectAnnotations(clip, a) };
};

describe("legs", () => {
  const { clip, a } = load("69_70");

  it("finds the CMU hip, knee and ankle, and the heel, ball and toe tip", () => {
    for (const [foot, side] of [["leftFoot", "l"], ["rightFoot", "r"]] as const) {
      const leg = findLeg(clip, a.rig, foot)!;
      expect([leg.hip, leg.knee, leg.ankle].map((j) => clip.joints[j].name)).toEqual([`${side}femur`, `${side}tibia`, `${side}foot`]);
      expect(leg.points.map((p) => `${clip.joints[p.joint].name}${p.end ? " end" : ""}`)).toEqual([`${side}foot`, `${side}toes`, `${side}toes end`]);
    }
  });

  it("puts the ankle on any target the knee allows, keeping the foot's rotation", () => {
    const leg = findLeg(clip, a.rig, "leftFoot")!;
    const pose = createPose(clip), after = createPose(clip);
    const f = 310; // squatting down, the knee bent about 110°
    computePose(clip, f, pose);
    expect(kneeFlex(pose, leg) / RAD).toBeGreaterThan(90);
    const S = v3(pose.pos, leg.hip), W = v3(pose.pos, leg.ankle), footRot = q4(pose.rot, leg.ankle);
    const full = len(clip.joints[leg.knee].offset) + len(clip.joints[leg.ankle].offset);
    for (const d of [[0, 5, 0], [3, 8, -4], [-6, 2, 5], [0, -3, 2]] as Vec3[]) {
      const data = new Float64Array(clip.data);
      const target = add(W, d);
      const dist = len(sub(target, S));
      expect(dist).toBeGreaterThan(legMinLength(clip, leg));
      expect(dist).toBeLessThan(full - FEET.softCm);
      const miss = solveLeg(data, clip, f, pose, leg, target, footRot);
      computePose({ ...clip, data }, f, after);
      expect(miss).toBeLessThan(1e-6);
      expect(len(sub(v3(after.pos, leg.ankle), target))).toBeLessThan(1e-6);
      const r = q4(after.rot, leg.ankle);
      expect(Math.abs(r[0] * footRot[0] + r[1] * footRot[1] + r[2] * footRot[2] + r[3] * footRot[3])).toBeGreaterThan(1 - 1e-9);
    }
  });

  it("never locks the knee straight: the ankle gives a little short of full length", () => {
    const leg = findLeg(clip, a.rig, "leftFoot")!;
    const pose = createPose(clip), after = createPose(clip);
    computePose(clip, 310, pose);
    const S = v3(pose.pos, leg.hip), W = v3(pose.pos, leg.ankle);
    const full = len(clip.joints[leg.knee].offset) + len(clip.joints[leg.ankle].offset);
    const dir = sub(W, S).map((x) => x / len(sub(W, S))) as Vec3;
    let prevFlex = Infinity;
    for (const over of [-0.3, 0, 0.3, 1]) {
      const data = new Float64Array(clip.data);
      const target = add(S, dir.map((x) => x * (full + over)) as Vec3);
      const miss = solveLeg(data, clip, 310, pose, leg, target, q4(pose.rot, leg.ankle));
      computePose({ ...clip, data }, 310, after);
      const flex = kneeFlex(after, leg) / RAD;
      expect(flex).toBeGreaterThan(0.5);
      expect(flex).toBeLessThan(prevFlex);
      prevFlex = flex;
      if (over <= 0) expect(miss).toBeLessThan(0.4 * FEET.softCm);
      else expect(miss).toBeLessThan(over + FEET.softCm);
    }
  });

  it("stops at the knee limit rather than folding the leg further", () => {
    const leg = findLeg(clip, a.rig, "rightFoot")!;
    const pose = createPose(clip), after = createPose(clip);
    computePose(clip, 100, pose);
    const S = v3(pose.pos, leg.hip), W = v3(pose.pos, leg.ankle);
    const data = new Float64Array(clip.data);
    // Right up against the hip: closer than the folded leg reaches.
    const miss = solveLeg(data, clip, 100, pose, leg, add(S, sub(W, S).map((x) => x * 0.1) as Vec3), q4(pose.rot, leg.ankle));
    computePose({ ...clip, data }, 100, after);
    expect(miss).toBeGreaterThan(1);
    expect(kneeFlex(after, leg) / RAD).toBeLessThan(FEET.kneeMaxFlexDeg + 0.01);
    expect(len(sub(v3(after.pos, leg.ankle), S))).toBeCloseTo(legMinLength(clip, leg), 3);
  });
});

describe("planted feet on the floor in 69_70", () => {
  const { clip, a, ann } = load("69_70");
  const g = groundFeet(clip, a, ann);

  it("brings floating feet down to the floor and holds them still", () => {
    for (const r of g.feet) {
      expect(r.status).toBe("kept");
      // The capture floats up to 7-10 cm and slides up to 3-5 cm.
      expect(r.floatBefore.value, r.foot).toBeGreaterThan(5);
      expect(r.slideBefore.value, r.foot).toBeGreaterThan(3);
      expect(r.floatAfter.value, r.foot).toBeLessThanOrEqual(FEET.toleranceCm + 0.05);
      // The heel is the ankle joint, 8 cm above the sole: rising onto the
      // ball it moves forward a little without sliding.
      expect(r.slideAfter.value, r.foot).toBeLessThanOrEqual(FEET.toleranceCm + 0.05);
      expect(r.missFrames, r.foot).toBe(0);
    }
  });

  it("lowers the body where both feet float, and only there", () => {
    expect(g.loweredMax.value).toBeGreaterThan(5);
    expect(g.loweredMax.value).toBeLessThan(10);
    // Squatting for the pickup, around 3 s.
    expect(Math.abs(g.loweredMax.frame * clip.frameTime - 3)).toBeLessThan(0.3);
    expect(g.lowered[0]).toBe(0);
  });

  it("changes only the root and the legs", () => {
    const legJoints = new Set<number>([a.rig.root]);
    for (const foot of ["leftFoot", "rightFoot"] as const) {
      const leg = findLeg(clip, a.rig, foot)!;
      [leg.hip, leg.knee, leg.ankle].forEach((j) => legJoints.add(j));
    }
    clip.joints.forEach((jt, j) => {
      if (legJoints.has(j)) return;
      for (let f = 0; f < clip.frameCount; f++) {
        for (let c = 0; c < jt.channels.length; c++) {
          const i = f * clip.channelCount + jt.channelOffset + c;
          expect(g.clip.data[i], jt.name).toBe(clip.data[i]);
        }
      }
    });
  });

  it("moves the body without jumps", () => {
    const before = computeTrajectories(clip), after = computeTrajectories(g.clip);
    const J = clip.joints.length;
    const accel = (P: Float64Array, f: number, j: number) =>
      Math.hypot(...[0, 1, 2].map((k) => P[(f * J + j) * 3 + k] - 2 * P[((f - 1) * J + j) * 3 + k] + P[((f - 2) * J + j) * 3 + k]));
    let worst = 0;
    for (let j = 0; j < J; j++) {
      for (let f = 2; f < clip.frameCount; f++) worst = Math.max(worst, accel(after.pos, f, j) - accel(before.pos, f, j));
    }
    // cm per frame squared. Not as tight as for the hands: the capture's own
    // knees snap from straight, and its foot points flicker below the floor.
    expect(worst).toBeLessThan(1);
  });
});

describe("planted feet on the floor in 115_01", () => {
  const { clip, a, ann } = load("115_01");
  const g = groundFeet(clip, a, ann);

  it("leaves feet that already stay put about as they are", () => {
    expect(g.loweredMax.value).toBeLessThan(0.5);
    for (const r of g.feet) {
      expect(r.slideAfter.value, r.foot).toBeLessThan(0.3);
      expect(r.floatAfter.value, r.foot).toBeLessThan(0.5);
      expect(r.missFrames).toBe(0);
    }
    const before = computeTrajectories(clip), after = computeTrajectories(g.clip);
    let worst = 0;
    for (let i = 0; i < before.pos.length; i++) worst = Math.max(worst, Math.abs(after.pos[i] - before.pos[i]));
    expect(worst).toBeLessThan(3);
  });
});
