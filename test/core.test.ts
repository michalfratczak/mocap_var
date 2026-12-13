import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { analyzeClip, groupReaches, guessClipUnits, reachRole } from "../src/core/analysis";
import { BvhParseError, jointIndex, parseBvh, scaleClip, writeBvh } from "../src/core/bvh";
import { resolveRig } from "../src/core/rig";
import { computePose } from "../src/core/skeleton";

const here = (p: string) => fileURLToPath(new URL(p, import.meta.url));
const load = (name: string) => parseBvh(readFileSync(here(`fixtures/${name}.bvh`), "utf8"));

interface Golden {
  frames: number[];
  joints: Record<string, number[][]>;
  endSites: Record<string, number[][]>;
}

describe.each(["69_70", "115_01"])("forward kinematics matches the ASF/AMC reference: %s", (name) => {
  const clip = load(name);
  const golden: Golden = JSON.parse(readFileSync(here(`golden/${name}.json`), "utf8"));

  it("has every reference joint", () => {
    for (const j of Object.keys(golden.joints)) expect(jointIndex(clip, j), j).toBeGreaterThanOrEqual(0);
  });

  it("puts every joint and End Site within 0.001 cm", () => {
    let worst = 0;
    golden.frames.forEach((frame, k) => {
      const pose = computePose(clip, frame);
      const check = (buf: Float64Array, joint: string, ref: number[]) => {
        const i = jointIndex(clip, joint) * 3;
        worst = Math.max(worst, Math.hypot(buf[i] - ref[0], buf[i + 1] - ref[1], buf[i + 2] - ref[2]));
      };
      for (const [j, refs] of Object.entries(golden.joints)) check(pose.pos, j, refs[k]);
      for (const [j, refs] of Object.entries(golden.endSites)) check(pose.end, j, refs[k]);
    });
    expect(worst).toBeLessThan(0.001);
  });
});

describe("BVH reading and writing", () => {
  it("reads the 69_70 layout", () => {
    const clip = load("69_70");
    expect(clip.frameCount).toBe(1044);
    expect(clip.joints).toHaveLength(31);
    expect(clip.channelCount).toBe(6 + 30 * 3);
    expect(clip.frameTime).toBeCloseTo(1 / 120, 6);
    expect(clip.joints[0].channels).toEqual(["Xposition", "Yposition", "Zposition", "Zrotation", "Yrotation", "Xrotation"]);
  });

  it("round-trips without changing anything", () => {
    const text = readFileSync(here("fixtures/115_01.bvh"), "utf8");
    const a = parseBvh(text);
    const written = writeBvh(a);
    const b = parseBvh(written);
    // The writer prints -0 as 0, which is the same length.
    const layout = (c: typeof a) =>
      c.joints.map((j) => [j.name, j.parent, j.offset.map((v) => v + 0), j.channels, j.endSite?.map((v) => v + 0)]);
    expect(layout(b)).toEqual(layout(a));
    expect(b.frameCount).toBe(a.frameCount);
    let worst = 0;
    for (let i = 0; i < a.data.length; i++) worst = Math.max(worst, Math.abs(a.data[i] - b.data[i]));
    expect(worst).toBeLessThanOrEqual(5e-7);
    expect(writeBvh(b)).toBe(written); // stable on a second pass
  });

  it("scales lengths but not angles", () => {
    const a = load("115_01");
    const b = scaleClip(a, 0.01);
    const pa = computePose(a, 200), pb = computePose(b, 200);
    for (let i = 0; i < pa.pos.length; i++) expect(pb.pos[i]).toBeCloseTo(pa.pos[i] * 0.01, 9);
    expect(Array.from(pb.rot)).toEqual(Array.from(pa.rot));
  });

  it("reports clear errors for broken files", () => {
    expect(() => parseBvh("hello")).toThrow(BvhParseError);
    expect(() => parseBvh("HIERARCHY ROOT a { OFFSET 0 0 0 CHANNELS 1 Wrotation } MOTION Frames: 1 Frame Time: 0.1 0")).toThrow(/Unknown channel/);
    expect(() => parseBvh("HIERARCHY ROOT a { OFFSET 0 0 0 CHANNELS 1 Xrotation } MOTION Frames: 2 Frame Time: 0.1")).toThrow(/no complete frames/);
  });

  it("keeps the frames that are complete when a file is cut short", () => {
    const clip = parseBvh("HIERARCHY ROOT a { OFFSET 0 0 0 CHANNELS 2 Xrotation Yrotation } MOTION Frames: 3 Frame Time: 0.1 1 2 3 4 5");
    expect(clip.frameCount).toBe(2);
  });
});

describe("clip analysis", () => {
  it("finds the CMU hands and fingertips", () => {
    const clip = load("69_70");
    const rig = resolveRig(clip);
    expect(clip.joints[rig.leftHand].name).toBe("lhand");
    expect(clip.joints[rig.rightHand].name).toBe("rhand");
    expect(rig.rightTip && clip.joints[rig.rightTip.joint].name).toBe("rfingers");
    expect(rig.side[jointIndex(clip, "lfemur")]).toBe("left");
    expect(rig.side[jointIndex(clip, "rthumb")]).toBe("right");
    expect(rig.side[jointIndex(clip, "lowerback")]).toBe("center");
    expect(rig.side[jointIndex(clip, "root")]).toBe("center");
  });

  it("finds the floor and the right-hand pickup and set-down in 69_70", () => {
    const a = analyzeClip(load("69_70"));
    expect(Math.abs(a.floorY)).toBeLessThan(3);
    expect(a.rootHeight).toBeGreaterThan(90);
    expect(a.rootHeight).toBeLessThan(110);
    expect(a.pickup?.hand).toBe("right");
    expect(a.pickup!.time).toBeGreaterThan(2.9);
    expect(a.pickup!.time).toBeLessThan(3.4);
    expect(a.setDown?.hand).toBe("right");
    expect(a.setDown!.time).toBeGreaterThan(7.1);
    expect(a.setDown!.time).toBeLessThan(7.45);
    // The left hand never goes below 30% of pelvis height in this clip.
    expect(a.reaches.every((r) => r.hand === "right")).toBe(true);
  });

  it("treats hands that reach together as one two-handed pickup (115_01)", () => {
    const a = analyzeClip(load("115_01"));
    const groups = groupReaches(a.reaches);
    expect(groups).toHaveLength(1);
    expect(new Set(groups[0].map((r) => r.hand))).toEqual(new Set(["left", "right"]));
    expect(a.reaches.every((r) => reachRole(a, r) === "pickup")).toBe(true);
    expect(a.setDown).toBeNull();
  });

  it("guesses the length unit from body size", () => {
    const cm = load("115_01");
    expect(guessClipUnits(cm).label).toBe("cm");
    expect(guessClipUnits(scaleClip(cm, 0.01)).label).toBe("m");
    expect(guessClipUnits(scaleClip(cm, 1 / 2.54)).label).toBe("in");
    expect(guessClipUnits(scaleClip(cm, 10)).label).toBe("mm");
  });
});
