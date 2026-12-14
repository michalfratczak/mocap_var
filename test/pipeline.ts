/** The adaptation pipeline as the app runs it, for the tests. */
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { analyzeClip } from "../src/core/analysis";
import { detectAnnotations } from "../src/core/annotations";
import { findArm, palmFacing } from "../src/core/armIk";
import { adaptBody, syncHands, type AdaptResult } from "../src/core/body";
import { parseBvh, type BvhClip } from "../src/core/bvh";
import { bodyMotion, holdOf, objectTrack } from "../src/core/carry";
import { applyCleanup, detectJitter } from "../src/core/cleanup";
import { groundFeet } from "../src/core/feet";
import { planGrasps, type GraspPlan } from "../src/core/grasp";
import type { Vec3 } from "../src/core/math";
import { Surface } from "../src/core/surface";

export function loadClip(name: string): BvhClip {
  return parseBvh(readFileSync(fileURLToPath(new URL(`fixtures/${name}.bvh`, import.meta.url)), "utf8"));
}

/** A test object as the app places it: bottom centre at the origin. */
export function placed(geo: THREE.BufferGeometry): { surface: Surface; size: Vec3 } {
  geo.computeBoundingBox();
  const b = geo.boundingBox!;
  geo.translate(-(b.min.x + b.max.x) / 2, -b.min.y, -(b.min.z + b.max.z) / 2);
  const s = b.getSize(new THREE.Vector3());
  const surface = new Surface(geo);
  surface.setTransform(new THREE.Matrix4());
  return { surface, size: [s.x, s.y, s.z] };
}
export const lathe = (pts: number[][]) => new THREE.LatheGeometry(pts.map(([x, y]) => new THREE.Vector2(x, y)), 32);

/** The five objects of the plan, plus the sample bottle. */
export const OBJECTS: Record<string, () => THREE.BufferGeometry> = {
  "10 cm cube": () => new THREE.BoxGeometry(10, 10, 10),
  "bottle": () => lathe([[0, 0], [3.6, 0], [4, 1], [4, 20], [3.2, 24], [1.4, 27], [1.4, 31], [0, 31]]),
  "40x30x30 box": () => new THREE.BoxGeometry(40, 30, 30),
  "60 cm vase": () => lathe([[0, 0], [7, 0], [10, 8], [12, 25], [11.8, 30], [10, 40], [6, 52], [5, 56], [7, 60], [0, 60]]),
  "70x5x40 tray": () => new THREE.BoxGeometry(70, 5, 40),
  "ball": () => new THREE.SphereGeometry(12, 32, 16),
};

/** The whole adaptation as the app runs it, for one clip and every object. */
export function adaptAll(name: string, fit = true) {
  const raw = loadClip(name);
  const clip = applyCleanup(raw, detectJitter(raw));
  const a = analyzeClip(clip);
  const ann = detectAnnotations(clip, a);
  const ground = groundFeet(clip, a, ann).clip;
  const body = bodyMotion(ground, a);
  const held = holdOf(ann, a.pickup?.hand ?? null)!;
  const palm = palmFacing(ground, findArm(ground, a.rig, held.holder), held.hold.start, body.yaw[held.hold.start]);
  const results: Record<string, AdaptResult & { plan: GraspPlan; added: number; geometry: THREE.BufferGeometry; size: Vec3 }> = {};
  for (const k of Object.keys(OBJECTS)) {
    const geometry = OBJECTS[k]();
    const o = placed(geometry);
    const plan = planGrasps(o.surface, o.size, held.holder, "auto", 0, palm);
    const track = objectTrack(body, ann, held.holder, { size: o.size, plan, yawDeg: 0, keepUpright: true, setsDown: !!a.setDown }, a.pickup?.frame ?? 0);
    const sync = syncHands(ann, plan, held.holder);
    const r = adaptBody(ground, a.rig, {
      track, plan, ann: sync.ann, surface: o.surface, size: o.size, floorY: a.floorY, yaw: body.yaw, fit, avoid: true,
    });
    results[k] = { ...r, plan, added: sync.added.left.length + sync.added.right.length, geometry, size: o.size };
  }
  return { clip, ground, a, ann, held, results };
}
