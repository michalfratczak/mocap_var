import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { describe, expect, it } from "vitest";
import type { Hand } from "../src/core/analysis";
import { ARM_IK } from "../src/core/armIk";
import { parseBvh, scaleClip, writeBvhIn, type BvhClip } from "../src/core/bvh";
import { CARRY, objectToWorld } from "../src/core/carry";
import { accessorData, readGlb, restPositions, writeGlb, type Gltf } from "../src/core/glb";
import { palmTarget } from "../src/core/grasp";
import { glbMeshFrom } from "../src/core/meshExport";
import type { Rig } from "../src/core/rig";
import { computePose, createPose, type Pose } from "../src/core/skeleton";
import { adaptAll, OBJECTS } from "./pipeline";

const PLAN_OBJECTS = ["10 cm cube", "40x30x30 box", "60 cm vase", "70x5x40 tray", "ball"];

/** Largest distance between two motions' joint and End Site positions over every frame, cm. */
function poseDiff(a: BvhClip, b: BvhClip): number {
  const pa = createPose(a), pb = createPose(b);
  let worst = 0;
  for (let f = 0; f < a.frameCount; f++) {
    computePose(a, f, pa);
    computePose(b, f, pb);
    for (let i = 0; i < pa.pos.length; i++) {
      worst = Math.max(worst, Math.abs(pa.pos[i] - pb.pos[i]));
      if (!Number.isNaN(pa.end[i])) worst = Math.max(worst, Math.abs(pa.end[i] - pb.end[i]));
    }
  }
  return worst;
}

/** Node world matrices at frame f, from the file's own data (its rest TRS and the animation's samples). */
function nodeWorld(g: Gltf, f: number): THREE.Matrix4[] {
  const nodes = g.json.nodes as { translation?: number[]; rotation?: number[]; children?: number[] }[];
  const t = nodes.map((nd) => new THREE.Vector3(...(nd.translation ?? [0, 0, 0])));
  const r = nodes.map((nd) => new THREE.Quaternion(...(nd.rotation ?? [0, 0, 0, 1])));
  const anim = g.json.animations[0];
  for (const ch of anim.channels) {
    const out = accessorData(g, anim.samplers[ch.sampler].output);
    if (ch.target.path === "rotation") r[ch.target.node].fromArray(out, f * 4);
    else t[ch.target.node].fromArray(out, f * 3);
  }
  const world: THREE.Matrix4[] = [];
  const visit = (i: number, parent: THREE.Matrix4) => {
    world[i] = parent.clone().multiply(new THREE.Matrix4().compose(t[i], r[i], new THREE.Vector3(1, 1, 1)));
    for (const c of nodes[i].children ?? []) visit(c, world[i]);
  };
  for (const root of g.json.scenes[0].nodes) visit(root, new THREE.Matrix4());
  return world;
}

function palmOf(pose: Pose, rig: Rig, hand: Hand): THREE.Vector3 {
  const j = hand === "left" ? rig.leftHand : rig.rightHand, tip = hand === "left" ? rig.leftTip! : rig.rightTip!;
  const w = new THREE.Vector3().fromArray(pose.pos, j * 3);
  return w.lerp(new THREE.Vector3().fromArray(tip.end ? pose.end : pose.pos, tip.joint * 3), CARRY.palmAlong);
}

for (const name of ["69_70", "115_01"]) {
  describe(`export of ${name}`, () => {
    const { a, results } = adaptAll(name);
    const exportOf = (k: string) => {
      const r = results[k];
      return writeGlb({
        name: `${name} ${k}`, clip: r.arms.clip, rig: a.rig,
        object: { name: k, mesh: glbMeshFrom(new THREE.Mesh(r.geometry, new THREE.MeshStandardMaterial()), new THREE.Matrix4()), pos: r.track.pos, rot: r.track.rot },
      });
    };

    it("writes BVH that reads back as the same motion, in the file's units", () => {
      for (const k of Object.keys(OBJECTS)) {
        const clip = results[k].arms.clip;
        for (const toCm of [1, 100, 2.54]) {
          const back = scaleClip(parseBvh(writeBvhIn(clip, toCm)), toCm);
          expect(back.joints.map((j) => `${j.name}:${j.channels.join(",")}`)).toEqual(clip.joints.map((j) => `${j.name}:${j.channels.join(",")}`));
          expect(back.frameCount).toBe(clip.frameCount);
          expect(back.frameTime).toBeCloseTo(clip.frameTime, 7);
          // 6 decimals in the file's units: metres keep a micrometre.
          expect(poseDiff(clip, back), `${k} in units of ${toCm} cm`).toBeLessThan(1e-3);
        }
      }
    });

    it("keeps every hand on its grasp point in the exported motion, while holding", () => {
      for (const k of PLAN_OBJECTS) {
        const r = results[k];
        const back = parseBvh(writeBvhIn(r.arms.clip, 1));
        const pose = createPose(back);
        for (const h of r.arms.hands) {
          const grasp = r.plan.grasps.find((g) => g.hand === h.hand);
          if (h.status !== "moved" || !grasp) continue;
          let worst = 0;
          for (let f = 0; f < back.frameCount; f++) {
            if (r.arms.weight[h.hand][f] < 1) continue;
            computePose(back, f, pose);
            const target = new THREE.Vector3(...objectToWorld(r.track, f, palmTarget(grasp)));
            worst = Math.max(worst, palmOf(pose, a.rig, h.hand).distanceTo(target));
          }
          expect(h.outOfReach, `${k}, ${h.hand} hand`).toBe(0);
          expect(worst, `${k}, ${h.hand} hand`).toBeLessThan(ARM_IK.toleranceCm / 2);
        }
      }
    });

    it("writes GLB whose skeleton and object follow the motion", () => {
      for (const k of PLAN_OBJECTS) {
        const r = results[k], clip = r.arms.clip;
        const g = readGlb(exportOf(k));
        expect(g.json.asset.version).toBe("2.0");
        expect(g.json.animations).toHaveLength(1);
        const times = accessorData(g, g.json.animations[0].samplers[0].input);
        expect(times.length).toBe(clip.frameCount);
        expect(times[times.length - 1]).toBeCloseTo((clip.frameCount - 1) * clip.frameTime, 5);
        const objNode = g.json.nodes.findIndex((nd: { name: string }) => nd.name === k);
        expect(objNode).toBeGreaterThan(0);
        const pose = createPose(clip);
        let joints = 0, obj = 0, turn = 0;
        for (const f of [0, Math.floor(clip.frameCount / 3), Math.floor((2 * clip.frameCount) / 3), clip.frameCount - 1]) {
          computePose(clip, f, pose);
          const world = nodeWorld(g, f);
          clip.joints.forEach((_, j) => {
            const p = new THREE.Vector3().setFromMatrixPosition(world[j]);
            joints = Math.max(joints, p.distanceTo(new THREE.Vector3().fromArray(pose.pos, j * 3).multiplyScalar(0.01)));
          });
          const p = new THREE.Vector3(), q = new THREE.Quaternion();
          world[objNode].decompose(p, q, new THREE.Vector3());
          obj = Math.max(obj, p.distanceTo(new THREE.Vector3().fromArray(r.track.pos, f * 3).multiplyScalar(0.01)));
          turn = Math.max(turn, q.angleTo(new THREE.Quaternion().fromArray(r.track.rot, f * 4)));
        }
        expect(joints, k).toBeLessThan(2e-5); // metres
        expect(obj, k).toBeLessThan(2e-5);
        expect(turn, k).toBeLessThan(1e-3);
      }
    });

    it("writes the object's mesh in metres, bottom centre at its origin", () => {
      for (const k of PLAN_OBJECTS) {
        const g = readGlb(exportOf(k));
        const mesh = g.json.meshes.find((m: { name: string }) => m.name === k);
        const acc = g.json.accessors[mesh.primitives[0].attributes.POSITION];
        const size = results[k].size;
        expect(acc.min[1]).toBeCloseTo(0, 5);
        expect(acc.max[1]).toBeCloseTo(size[1] * 0.01, 4);
        expect(acc.max[0] - acc.min[0]).toBeCloseTo(size[0] * 0.01, 4);
        expect(acc.max[2] - acc.min[2]).toBeCloseTo(size[2] * 0.01, 4);
      }
    });

    it("loads in three.js: the figure moves with its skeleton", async () => {
      const k = "40x30x30 box";
      const r = results[k], clip = r.arms.clip;
      const bytes = exportOf(k);
      const gltf = await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer, "");
      expect(gltf.animations).toHaveLength(1);
      expect(gltf.animations[0].duration).toBeCloseTo((clip.frameCount - 1) * clip.frameTime, 4);
      let figure: THREE.SkinnedMesh | null = null;
      gltf.scene.traverse((o) => { if ((o as THREE.SkinnedMesh).isSkinnedMesh) figure = o as THREE.SkinnedMesh; });
      expect(figure).not.toBeNull();
      const skinned = figure! as THREE.SkinnedMesh;
      expect(skinned.skeleton.bones.slice(0, clip.joints.length).map((b) => b.name)).toEqual(clip.joints.map((j) => j.name));

      const mixer = new THREE.AnimationMixer(gltf.scene);
      const action = mixer.clipAction(gltf.animations[0]);
      action.setLoop(THREE.LoopOnce, 1);
      action.clampWhenFinished = true;
      action.play();
      const rest = restPositions(clip);
      const pose = createPose(clip);
      const skinIndex = skinned.geometry.getAttribute("skinIndex"), position = skinned.geometry.getAttribute("position");
      let bones = 0, verts = 0, object = 0;
      const n = clip.frameCount;
      for (const f of [0, Math.floor(n / 3), Math.floor((2 * n) / 3), n - 1]) {
        mixer.setTime(f * clip.frameTime);
        gltf.scene.updateMatrixWorld(true);
        computePose(clip, f, pose);
        clip.joints.forEach((_, j) => {
          const p = new THREE.Vector3().setFromMatrixPosition(skinned.skeleton.bones[j].matrixWorld);
          bones = Math.max(bones, p.distanceTo(new THREE.Vector3().fromArray(pose.pos, j * 3).multiplyScalar(0.01)));
        });
        // Every vertex where its joint carries it: rigidly, from the rest pose.
        const v = new THREE.Vector3(), want = new THREE.Vector3();
        for (let i = 0; i < position.count; i++) {
          const j = skinIndex.getX(i);
          skinned.getVertexPosition(i, v).applyMatrix4(skinned.matrixWorld);
          want.fromBufferAttribute(position, i).multiplyScalar(100).sub(new THREE.Vector3(...rest.pos[j]))
            .applyQuaternion(new THREE.Quaternion().fromArray(pose.rot, j * 4)).add(new THREE.Vector3().fromArray(pose.pos, j * 3)).multiplyScalar(0.01);
          verts = Math.max(verts, v.distanceTo(want));
        }
        const objNode = gltf.scene.getObjectByName(THREE.PropertyBinding.sanitizeNodeName(k))!; // three turns spaces into _
        object = Math.max(object, objNode.getWorldPosition(v).distanceTo(new THREE.Vector3().fromArray(r.track.pos, f * 3).multiplyScalar(0.01)));
      }
      expect(bones).toBeLessThan(2e-5);
      expect(verts).toBeLessThan(5e-5);
      expect(object).toBeLessThan(2e-5);
    });
  });
}

describe("GLB file", () => {
  const { a, results } = adaptAll("115_01");

  it("is valid binary glTF: header, aligned chunks, bounds on positions and times", () => {
    const r = results["ball"];
    const bytes = writeGlb({ name: "ball", clip: r.arms.clip, rig: a.rig, object: { name: "ball", mesh: glbMeshFrom(new THREE.Mesh(r.geometry), new THREE.Matrix4()), pos: r.track.pos, rot: r.track.rot } });
    const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    expect(dv.getUint32(8, true)).toBe(bytes.length);
    expect(bytes.length % 4).toBe(0);
    expect(dv.getUint32(12, true) % 4).toBe(0);
    const g = readGlb(bytes);
    for (const v of g.json.bufferViews) expect(v.byteOffset % 4).toBe(0);
    for (const m of g.json.meshes) for (const p of m.primitives) {
      const acc = g.json.accessors[p.attributes.POSITION];
      expect(acc.min).toHaveLength(3);
      expect(acc.max).toHaveLength(3);
    }
    for (const s of g.json.animations[0].samplers) expect(g.json.accessors[s.input].min).toHaveLength(1);
    // Every array that is there has something in it (glTF does not allow empty ones).
    for (const v of Object.values(g.json)) if (Array.isArray(v)) expect(v.length).toBeGreaterThan(0);
  });

  it("faces of the figure point outwards", () => {
    const r = results["ball"];
    const g = readGlb(writeGlb({ name: "actor", clip: r.arms.clip, rig: a.rig }));
    let wrong = 0, total = 0;
    for (const p of g.json.meshes[0].primitives) {
      const pos = accessorData(g, p.attributes.POSITION), nrm = accessorData(g, p.attributes.NORMAL), idx = accessorData(g, p.indices);
      const P = (i: number) => new THREE.Vector3().fromArray(pos, i * 3), N = (i: number) => new THREE.Vector3().fromArray(nrm, i * 3);
      for (let t = 0; t < idx.length; t += 3) {
        const [i, j, k] = [idx[t], idx[t + 1], idx[t + 2]];
        const face = P(j).sub(P(i)).cross(P(k).sub(P(i)));
        total++;
        if (face.dot(N(i).add(N(j)).add(N(k))) <= 0) wrong++;
      }
    }
    expect(total).toBeGreaterThan(1000);
    expect(wrong).toBe(0);
  });

  it("without an object, holds only the actor", () => {
    const g = readGlb(writeGlb({ name: "actor", clip: results["ball"].arms.clip, rig: a.rig }));
    expect(g.json.meshes).toHaveLength(1);
    expect(g.json.scenes[0].nodes).toHaveLength(1);
  });
});
