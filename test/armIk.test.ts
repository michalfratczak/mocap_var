import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { analyzeClip } from "../src/core/analysis";
import { detectAnnotations, type Annotations } from "../src/core/annotations";
import { ARM_IK, adaptArms, contactWeights, findArm, palmFacing, twoBone, type HandReport } from "../src/core/armIk";
import { parseBvh, type BvhClip } from "../src/core/bvh";
import { bodyMotion, holdOf, objectTrack } from "../src/core/carry";
import { applyCleanup, detectJitter } from "../src/core/cleanup";
import { planGrasps } from "../src/core/grasp";
import type { Vec3 } from "../src/core/math";
import { computeTrajectories } from "../src/core/skeleton";
import { Surface } from "../src/core/surface";

const load = (n: string) => parseBvh(readFileSync(fileURLToPath(new URL(`fixtures/${n}.bvh`, import.meta.url)), "utf8"));
const near = (a: ArrayLike<number>, b: ArrayLike<number>, tol: number) => {
  for (let i = 0; i < b.length; i++) expect(Math.abs(a[i] - b[i])).toBeLessThan(tol);
};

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

describe("arm joints", () => {
  const clip = load("69_70");
  const a = analyzeClip(clip);

  it("finds the CMU shoulder, elbow and wrist, the fingers, and the palm side", () => {
    for (const [hand, side] of [["right", "r"], ["left", "l"]] as const) {
      const arm = findArm(clip, a.rig, hand)!;
      expect(clip.joints[arm.shoulder].name).toBe(`${side}humerus`);
      expect(clip.joints[arm.elbow].name).toBe(`${side}radius`);
      expect(clip.joints[arm.wrist].name).toBe(`${side}wrist`);
      expect(arm.fingers.map((f) => clip.joints[f.joint].name)).toEqual([`${side}hand`, `${side}fingers`]);
      // Rest pose: arms out to the sides, palms down.
      near(arm.along, [hand === "right" ? -1 : 1, 0, 0], 1e-9);
      near(arm.palmNormal!, [0, -1, 0], 1e-9);
    }
  });

  it("sees both palms facing the body's middle while carrying", () => {
    const body = bodyMotion(clip, a);
    const f = Math.round(5 / clip.frameTime);
    const right = palmFacing(clip, findArm(clip, a.rig, "right"), f, body.yaw[f])!;
    const left = palmFacing(clip, findArm(clip, a.rig, "left"), f, body.yaw[f])!;
    expect(right[0]).toBeGreaterThan(0.5); // towards the actor's left
    expect(left[0]).toBeLessThan(-0.5);
  });
});

describe("two-bone arm solver", () => {
  // Upper arm 30 cm straight down, forearm 25 cm bent 20 degrees forward.
  const S: Vec3 = [0, 0, 0], E: Vec3 = [0, -30, 0];
  const b = (20 * Math.PI) / 180;
  const W: Vec3 = [0, -30 - 25 * Math.cos(b), 25 * Math.sin(b)];
  const I: [number, number, number, number] = [0, 0, 0, 1];
  const hinge: Vec3 = [-1, 0, 0];
  const rot = (q: number[], v: Vec3): Vec3 => {
    const m = new THREE.Vector3(...v).applyQuaternion(new THREE.Quaternion(q[0], q[1], q[2], q[3]));
    return [m.x, m.y, m.z];
  };
  const dist = (p: Vec3, q: Vec3) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);

  it("leaves the arm alone when the target is where the wrist is", () => {
    const r = twoBone(S, E, W, I, I, hinge, W);
    near(r.E, E, 1e-9);
    near(r.W, W, 1e-9);
    expect(r.short).toBeLessThan(1e-9);
  });

  it("reaches every target in reach exactly, keeping the bones and the hinge", () => {
    let seed = 7;
    const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647) * 2 - 1;
    const maxReach = Math.hypot(30 + 25 * Math.cos((1 * Math.PI) / 180), 25 * Math.sin((1 * Math.PI) / 180));
    for (let i = 0; i < 200; i++) {
      const t: Vec3 = [rnd() * 60, rnd() * 60, rnd() * 60];
      const r = twoBone(S, E, W, I, I, hinge, t);
      expect(dist(S, r.E)).toBeCloseTo(30, 6);
      expect(dist(r.E, r.W)).toBeCloseTo(25, 6);
      // The elbow stays a hinge: both bones stay perpendicular to the turned hinge axis.
      const n = rot(r.RS, hinge);
      const u = [r.E[0] - S[0], r.E[1] - S[1], r.E[2] - S[2]], v = [r.W[0] - r.E[0], r.W[1] - r.E[1], r.W[2] - r.E[2]];
      expect(Math.abs(n[0] * u[0] + n[1] * u[1] + n[2] * u[2])).toBeLessThan(1e-6);
      expect(Math.abs(n[0] * v[0] + n[1] * v[1] + n[2] * v[2])).toBeLessThan(1e-6);
      // Bones follow the rotations returned.
      near(r.E, rot(r.RS, E), 1e-6);
      near(r.W, [r.E[0] + rot(r.RE, [W[0] - E[0], W[1] - E[1], W[2] - E[2]])[0], r.E[1] + rot(r.RE, [W[0] - E[0], W[1] - E[1], W[2] - E[2]])[1], r.E[2] + rot(r.RE, [W[0] - E[0], W[1] - E[1], W[2] - E[2]])[2]], 1e-6);
      const d = dist(S, t);
      const minReach = Math.sqrt(30 ** 2 + 25 ** 2 + 2 * 30 * 25 * Math.cos((150 * Math.PI) / 180));
      if (d > minReach + 1e-6 && d < maxReach - 1e-6) {
        expect(dist(r.W, t)).toBeLessThan(1e-6);
        expect(r.short).toBeLessThan(1e-6);
      } else {
        // Out of reach: points at the target, as far as the arm allows.
        expect(r.short).toBeCloseTo(Math.abs(d - Math.min(Math.max(d, minReach), maxReach)), 6);
        const dir = [t[0] / d, t[1] / d, t[2] / d], wl = dist(S, r.W);
        near(r.W, [dir[0] * wl, dir[1] * wl, dir[2] * wl], 1e-6);
      }
    }
  });
});

describe("contact weights", () => {
  it("are 1 in contact, ease to 0 over the blend, and point at the nearest contact frame", () => {
    const { weight, anchor } = contactWeights([{ start: 50, end: 60 }], 100, 10);
    for (let f = 50; f <= 60; f++) {
      expect(weight[f]).toBe(1);
      expect(anchor[f]).toBe(f);
    }
    expect(weight[39]).toBe(0);
    expect(weight[71]).toBe(0);
    expect(anchor[39]).toBe(-1);
    for (let f = 41; f < 50; f++) {
      expect(weight[f]).toBeGreaterThan(weight[f - 1]);
      expect(anchor[f]).toBe(50);
    }
    for (let f = 61; f <= 70; f++) {
      expect(weight[f]).toBeLessThan(weight[f - 1]);
      expect(anchor[f]).toBe(60);
    }
  });
});

describe("grasp where the palm faces", () => {
  const bottle = placed(OBJECTS.bottle());
  const cube = placed(OBJECTS["10 cm cube"]());
  const g = (o: typeof cube, palm: Vec3) => planGrasps(o.surface, o.size, "right", "auto", 0, palm).grasps[0];

  it("holds a tall object on the side the palm faces", () => {
    // The bottle has 32 flat sides, so its normals are up to 5.6 degrees off.
    near(g(bottle, [0, 0, 1]).normal, [0, 0, -1], 0.11); // palm forward: hand on the near side
    near(g(bottle, [1, -0.2, 0]).normal, [-1, 0, 0], 0.11); // palm towards the left: hand on the right side
    expect(g(bottle, [0, 0, 1]).point[1]).toBeCloseTo(31 * 0.45, 6);
    near(g(bottle, [0.1, -1, 0]).normal, [0, 1, 0], 1e-6); // palm down: from the top
  });

  it("holds a short object where the palm meets it, top or side", () => {
    const p = g(cube, [-0.22, -0.51, -0.83]); // 69_70's right palm at the grab: back and down
    near(p.normal, [0, 0, 1], 1e-6); // the far side, near its top
    expect(p.point[1]).toBeGreaterThan(7);
    near(g(cube, [0, -1, 0.1]).normal, [0, 1, 0], 1e-6);
  });
});

describe("hands on the object in 69_70", () => {
  const raw = load("69_70");
  const clip = applyCleanup(raw, detectJitter(raw));
  const a = analyzeClip(clip);
  const ann = detectAnnotations(clip, a);
  const body = bodyMotion(clip, a);
  const held = holdOf(ann, "right")!;
  const palm = palmFacing(clip, findArm(clip, a.rig, held.holder), held.hold.start, body.yaw[held.hold.start]);
  const run = (name: string, annotations: Annotations = ann) => {
    const o = placed(OBJECTS[name]());
    const plan = planGrasps(o.surface, o.size, "right", "auto", 0, palm);
    const track = objectTrack(body, annotations, "right", { size: o.size, plan, yawDeg: 0, keepUpright: true, setsDown: true });
    return { plan, track, ...adaptArms(clip, a.rig, { track, plan, ann: annotations, surface: o.surface, size: o.size, floorY: a.floorY }) };
  };
  const results = Object.fromEntries(Object.keys(OBJECTS).map((k) => [k, run(k)]));
  const used = (k: string): HandReport[] => results[k].hands.filter((h) => h.status === "moved");
  const armJoints = new Set<number>();
  for (const hand of ["left", "right"] as const) {
    const arm = findArm(clip, a.rig, hand)!;
    [arm.shoulder, arm.elbow, arm.wrist, ...arm.fingers.map((f) => f.joint)].forEach((j) => armJoints.add(j));
  }
  const changedJoints = (out: BvhClip, f0 = 0, f1 = clip.frameCount - 1) => {
    const set = new Set<number>();
    for (let f = f0; f <= f1; f++) {
      clip.joints.forEach((jt, j) => {
        for (let c = 0; c < jt.channels.length; c++) {
          const i = f * clip.channelCount + jt.channelOffset + c;
          if (out.data[i] !== clip.data[i]) set.add(j);
        }
      });
    }
    return set;
  };

  it("uses one hand for the cube and bottle, two for the rest", () => {
    for (const k of Object.keys(OBJECTS)) expect(used(k).length).toBe(/cube|bottle/.test(k) ? 1 : 2);
  });

  it("keeps each palm on its grasp point, without sliding, wherever the arm can reach", () => {
    for (const k of Object.keys(OBJECTS)) {
      for (const r of used(k)) {
        expect(r.holdFrames).toBeGreaterThan(0);
        expect(r.reach.value, `${k} ${r.hand}`).toBeLessThan(ARM_IK.toleranceCm);
        expect(r.surface.value, `${k} ${r.hand}`).toBeLessThan(ARM_IK.toleranceCm);
        expect(r.slip.value, `${k} ${r.hand}`).toBeLessThan(ARM_IK.toleranceCm);
      }
    }
    // Two-hand objects the arms can always reach, the palms flat on the surface.
    for (const k of ["40x30x30 box", "60 cm vase"]) {
      for (const r of used(k)) {
        expect(r.outOfReach).toBe(0);
        expect(r.palmAngle.value).toBeLessThan(0.5);
      }
    }
  });

  it("keeps every joint within its limits", () => {
    for (const k of Object.keys(OBJECTS)) {
      for (const r of used(k)) {
        expect(r.limitFrames, `${k} ${r.hand}`).toBe(0);
        expect(r.elbow.value).toBeLessThan(ARM_IK.elbowMaxFlexDeg);
        expect(r.wristBend.value).toBeLessThan(ARM_IK.wristMaxBendDeg + 0.1);
        expect(r.forearmTurn.value).toBeLessThan(ARM_IK.forearmMaxTurnDeg);
      }
    }
  });

  it("never puts the hand or forearm inside the object while holding it", () => {
    for (const k of Object.keys(OBJECTS)) {
      for (const r of used(k)) expect(r.inside.value, `${k} ${r.hand} ${r.inside.part}`).toBeLessThanOrEqual(ARM_IK.toleranceCm);
    }
  });

  it("changes only the holding arms, and only around their contacts", () => {
    const box = results["40x30x30 box"];
    for (const j of changedJoints(box.clip)) expect(armJoints.has(j), clip.joints[j].name).toBe(true);
    for (let f = 0; f < clip.frameCount; f++) {
      if (box.weight.left[f] > 0 || box.weight.right[f] > 0) continue;
      for (let c = 0; c < clip.channelCount; c++) expect(box.clip.data[f * clip.channelCount + c]).toBe(clip.data[f * clip.channelCount + c]);
    }
    // Eases in over 0.3 s before the right hand touches the box.
    const start = ann.contacts.rightHand[0].start, blend = Math.round(ARM_IK.blendSeconds / clip.frameTime);
    expect(box.weight.right[start - blend - 1]).toBe(0);
    expect(box.weight.right[start - 1]).toBeGreaterThan(0.99);
  });

  it("leaves the motion about the same for a small object", () => {
    const cube = results["10 cm cube"];
    const [left, right] = cube.hands;
    expect(left.status).toBe("unused");
    expect(right.moved.value).toBeLessThan(4);
    const leftArm = findArm(clip, a.rig, "left")!;
    for (const j of [leftArm.shoulder, leftArm.elbow, leftArm.wrist]) expect(changedJoints(cube.clip).has(j)).toBe(false);
  });

  it("moves the hands without jumps", () => {
    const J = clip.joints.length;
    const accel = (P: Float64Array, f: number, j: number) =>
      Math.hypot(...[0, 1, 2].map((k) => P[(f * J + j) * 3 + k] - 2 * P[((f - 1) * J + j) * 3 + k] + P[((f - 2) * J + j) * 3 + k]));
    const before = computeTrajectories(clip);
    for (const k of Object.keys(OBJECTS)) {
      const after = computeTrajectories(results[k].clip);
      let worst = 0;
      for (const j of [a.rig.leftHand, a.rig.rightHand]) {
        for (let f = 2; f < clip.frameCount; f++) worst = Math.max(worst, accel(after.pos, f, j) - accel(before.pos, f, j));
      }
      // cm per frame squared: at most a 60 cm/s change of speed from one frame to the next.
      expect(worst, k).toBeLessThan(0.5);
    }
  });

  it("reports targets beyond the arm's reach rather than stretching the arm", () => {
    // The tray's far edge, 35 cm out to the right on the floor, is out of the squatting actor's reach.
    const right = results["70x5x40 tray"].hands[1];
    expect(right.outOfReach).toBeGreaterThan(0);
    expect(right.shortBy.value).toBeGreaterThan(5);
    expect(right.elbow.value).toBeGreaterThan(0);
  });

  it("changes nothing without hand contacts", () => {
    const none: Annotations = { ...ann, contacts: { ...ann.contacts, leftHand: [], rightHand: [] } };
    const r = run("40x30x30 box", none);
    expect(Array.from(r.clip.data)).toEqual(Array.from(clip.data));
    for (const h of r.hands) expect(h.holdFrames).toBe(0);
  });
});
