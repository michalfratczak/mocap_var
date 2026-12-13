import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { analyzeClip } from "../src/core/analysis";
import {
  addInterval, detectAnnotations, footFloat, inContact, movePhaseBoundary, normalize, removeInterval,
  setInterval, shiftInterval, type Annotations,
} from "../src/core/annotations";
import { jointIndex, parseBvh, type BvhClip } from "../src/core/bvh";
import { applyCleanup, detectJitter, localRotations } from "../src/core/cleanup";
import { eulerToQuat, quatAngle, quatToEuler, type AxisOrder } from "../src/core/euler";
import { computePose } from "../src/core/skeleton";

const load = (n: string) => parseBvh(readFileSync(fileURLToPath(new URL(`fixtures/${n}.bvh`, import.meta.url)), "utf8"));
const sec = (clip: BvhClip, f: number) => f * clip.frameTime;
const frame = (clip: BvhClip, s: number) => Math.round(s / clip.frameTime);

describe("Euler conversion", () => {
  const orders = (["XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX"] as const).map((name) => ({
    name, order: [...name].map((c) => "XYZ".indexOf(c)) as AxisOrder,
  }));
  // Angles are compared to 0.0001 degrees; measuring the angle between two
  // quaternions with acos is itself only good to about 0.000003 degrees.
  it.each(orders)("round-trips both solutions for $name", ({ order }) => {
    let seed = 7;
    const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647) * 360 - 180;
    for (let i = 0; i < 200; i++) {
      const angles = [rnd(), rnd() / 2.2, rnd()];
      const q = eulerToQuat(order, angles);
      for (const sol of quatToEuler(q, order)) {
        expect(quatAngle(eulerToQuat(order, sol), 0, q, 0)).toBeLessThan(1e-4);
      }
    }
  });
  it.each(orders)("handles gimbal lock for $name", ({ order }) => {
    for (const beta of [90, -90]) {
      const q = eulerToQuat(order, [30, beta, 20]);
      const [sol] = quatToEuler(q, order);
      expect(quatAngle(eulerToQuat(order, sol), 0, q, 0)).toBeLessThan(1e-4);
    }
  });
});

describe("jitter clean-up", () => {
  const raw = load("69_70");
  const regions = detectJitter(raw);
  const cleaned = applyCleanup(raw, regions);

  it("finds only the left foot and toe noise at 7.1-7.6 s in 69_70", () => {
    expect(regions.length).toBeGreaterThan(0);
    for (const r of regions) {
      expect(["lfoot", "ltoes"]).toContain(raw.joints[r.joint].name);
      expect(sec(raw, r.start)).toBeGreaterThan(7.0);
      expect(sec(raw, r.end)).toBeLessThan(7.7);
    }
    expect(Math.max(...regions.map((r) => r.peakDeg))).toBeGreaterThan(15);
  });

  it("finds nothing in 115_01", () => {
    expect(detectJitter(load("115_01"))).toEqual([]);
  });

  it("removes the shaking and leaves nothing to find", () => {
    expect(detectJitter(cleaned)).toEqual([]);
    const toes = jointIndex(raw, "ltoes");
    const maxStep = (c: BvhClip) => {
      const q = localRotations(c, toes);
      let m = 0;
      for (let f = frame(c, 7.1); f < frame(c, 7.6); f++) m = Math.max(m, quatAngle(q, f * 4, q, (f + 1) * 4));
      return m;
    };
    expect(maxStep(cleaned)).toBeLessThan(maxStep(raw) * 0.5);
  });

  it("changes nothing outside the regions and their 0.1 s blend", () => {
    const margin = frame(raw, 0.1);
    const touched = new Set<number>();
    for (const r of regions) for (let f = r.start - margin; f <= r.end + margin; f++) touched.add(f);
    for (let f = 0; f < raw.frameCount; f++) {
      if (touched.has(f)) continue;
      const row = f * raw.channelCount;
      for (let c = 0; c < raw.channelCount; c++) expect(cleaned.data[row + c]).toBe(raw.data[row + c]);
    }
    // And the rest of the body is untouched even inside the regions.
    const p0 = computePose(raw, frame(raw, 7.25)), p1 = computePose(cleaned, frame(raw, 7.25));
    expect(p1.pos.slice(0, jointIndex(raw, "lfoot") * 3)).toEqual(p0.pos.slice(0, jointIndex(raw, "lfoot") * 3));
  });
});

describe("contact and phase detection: 69_70", () => {
  const clip = applyCleanup(load("69_70"), detectJitter(load("69_70")));
  const a = analyzeClip(clip);
  const ann = detectAnnotations(clip, a);
  const span = (track: keyof Annotations["contacts"]) => ann.contacts[track].map((r) => [sec(clip, r.start), sec(clip, r.end)]);

  it("has the right hand holding from the pickup to the set-down", () => {
    const [[s, e], ...rest] = span("rightHand");
    expect(rest).toEqual([]);
    expect(s).toBeGreaterThan(2.8);
    expect(s).toBeLessThan(3.1);
    expect(e).toBeGreaterThan(7.25);
    expect(e).toBeLessThan(7.5);
  });

  it("has the left hand joining only for the carry", () => {
    const [[s, e], ...rest] = span("leftHand");
    expect(rest).toEqual([]);
    expect(s).toBeGreaterThan(3.8);
    expect(s).toBeLessThan(4.3);
    expect(e).toBeGreaterThan(6.0);
    expect(e).toBeLessThan(6.6);
  });

  it("splits the clip into the six phases in order, with no gaps", () => {
    expect(ann.phases.map((p) => p.kind)).toEqual(["approach", "reach", "lift", "carry", "place", "after"]);
    expect(ann.phases[0].start).toBe(0);
    expect(ann.phases[ann.phases.length - 1].end).toBe(clip.frameCount - 1);
    for (let i = 1; i < ann.phases.length; i++) expect(ann.phases[i].start).toBe(ann.phases[i - 1].end + 1);
    const lift = ann.phases.find((p) => p.kind === "lift")!;
    expect(lift.start).toBe(ann.contacts.rightHand[0].start);
  });

  it("keeps both feet planted through both squats, and finds the walking steps", () => {
    for (const t of [3.1, 7.25]) {
      expect(inContact(ann, "leftFoot", frame(clip, t))).toBe(true);
      expect(inContact(ann, "rightFoot", frame(clip, t))).toBe(true);
    }
    const stepsBefore = (track: "leftFoot" | "rightFoot") => ann.contacts[track].filter((r) => sec(clip, r.end) < 2.3).length;
    expect(stepsBefore("leftFoot") + stepsBefore("rightFoot")).toBeGreaterThanOrEqual(4);
  });

  it("measures the feet floating above the floor during the squats", () => {
    const fl = footFloat(clip, a, ann);
    expect(Math.max(...fl.map((x) => x.cm))).toBeGreaterThan(5);
  });
});

describe("contact and phase detection: 115_01", () => {
  const clip = load("115_01");
  const ann = detectAnnotations(clip, analyzeClip(clip));

  it("has both hands holding together after the two-handed pickup", () => {
    expect(ann.contacts.leftHand).toHaveLength(1);
    expect(ann.contacts.rightHand).toHaveLength(1);
    for (const r of [ann.contacts.leftHand[0], ann.contacts.rightHand[0]]) {
      expect(sec(clip, r.start)).toBeGreaterThan(0.95);
      expect(sec(clip, r.start)).toBeLessThan(1.2);
      expect(sec(clip, r.end)).toBeGreaterThan(2.0);
    }
  });

  it("has no set-down phase, and feet planted throughout", () => {
    expect(ann.phases.map((p) => p.kind)).toEqual(["approach", "reach", "lift", "carry", "after"]);
    expect(ann.contacts.leftFoot).toEqual([{ start: 0, end: clip.frameCount - 1 }]);
    expect(ann.contacts.rightFoot).toEqual([{ start: 0, end: clip.frameCount - 1 }]);
  });
});

describe("editing", () => {
  const base: Annotations = {
    frameCount: 100,
    phases: [{ kind: "approach", start: 0, end: 29 }, { kind: "reach", start: 30, end: 59 }, { kind: "after", start: 60, end: 99 }],
    contacts: { leftHand: [], rightHand: [{ start: 10, end: 20 }, { start: 40, end: 50 }], leftFoot: [], rightFoot: [] },
  };

  it("moves a phase boundary but keeps every phase at least one frame long", () => {
    expect(movePhaseBoundary(base, 0, 45).phases.slice(0, 2)).toEqual([{ kind: "approach", start: 0, end: 44 }, { kind: "reach", start: 45, end: 59 }]);
    expect(movePhaseBoundary(base, 0, 500).phases[1]).toEqual({ kind: "reach", start: 59, end: 59 });
    expect(movePhaseBoundary(base, 0, -5).phases[0]).toEqual({ kind: "approach", start: 0, end: 0 });
  });

  it("keeps edited intervals inside the clip and clear of neighbours", () => {
    expect(setInterval(base, "rightHand", 0, { start: 5, end: 45 }).contacts.rightHand[0]).toEqual({ start: 5, end: 39 });
    expect(setInterval(base, "rightHand", 1, { start: 15, end: 120 }).contacts.rightHand[1]).toEqual({ start: 21, end: 99 });
    expect(setInterval(base, "rightHand", 0, { start: 18, end: 12 }).contacts.rightHand[0]).toEqual({ start: 18, end: 18 });
  });

  it("slides a whole interval without changing its length", () => {
    expect(shiftInterval(base, "rightHand", 0, { start: 10, end: 20 }, 100).contacts.rightHand[0]).toEqual({ start: 29, end: 39 });
    expect(shiftInterval(base, "rightHand", 0, { start: 10, end: 20 }, -100).contacts.rightHand[0]).toEqual({ start: 0, end: 10 });
  });

  it("adds in free space only, and removes", () => {
    expect(addInterval(base, "rightHand", 15, 5)).toBeNull();
    const added = addInterval(base, "rightHand", 30, 20)!;
    expect(added.annotations.contacts.rightHand[added.index]).toEqual({ start: 21, end: 39 });
    expect(removeInterval(base, "rightHand", 0).contacts.rightHand).toEqual([{ start: 40, end: 50 }]);
  });

  it("normalises: sorts, clamps and merges touching intervals", () => {
    expect(normalize([{ start: 50, end: 60 }, { start: -5, end: 10 }, { start: 11, end: 20 }, { start: 95, end: 130 }], 100))
      .toEqual([{ start: 0, end: 20 }, { start: 50, end: 60 }, { start: 95, end: 99 }]);
  });
});
