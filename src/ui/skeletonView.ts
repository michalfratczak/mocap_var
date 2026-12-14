/** Draws a skeleton pose: solid capsule-like bones, or thin "ghost" lines. */
import * as THREE from "three";
import { boneSegments, headBall, jointRadii, SIDE_COLORS } from "../core/actorShape";
import type { BvhClip } from "../core/bvh";
import type { PointRef, Rig, Side } from "../core/rig";
import type { Pose } from "../core/skeleton";

export { SIDE_COLORS };

interface Segment {
  from: PointRef;
  to: PointRef;
  radius: number;
  side: Side;
  mesh: THREE.Mesh | null;
}

const UNIT_CYLINDER = new THREE.CylinderGeometry(1, 1, 1, 14, 1, false);
const UNIT_SPHERE = new THREE.SphereGeometry(1, 20, 14);
const UP = new THREE.Vector3(0, 1, 0);
const va = new THREE.Vector3(), vb = new THREE.Vector3(), dir = new THREE.Vector3();

function read(pose: Pose, p: PointRef, out: THREE.Vector3): THREE.Vector3 {
  const src = p.end ? pose.end : pose.pos;
  const k = p.joint * 3;
  return out.set(src[k], src[k + 1], src[k + 2]);
}

export class SkeletonView {
  readonly group = new THREE.Group();
  private segments: Segment[] = [];
  private jointMeshes: (THREE.Mesh | null)[] = [];
  private head: THREE.Mesh | null = null;
  private headJoint: number;
  private lines: THREE.LineSegments | null = null;
  private materials: THREE.Material[] = [];

  constructor(clip: BvhClip, rig: Rig, style: "solid" | "ghost") {
    this.headJoint = rig.head;
    this.segments = boneSegments(clip, rig).map((s) => ({ ...s, mesh: null }));

    if (style === "ghost") {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(this.segments.length * 6), 3));
      const mat = new THREE.LineBasicMaterial({ color: "#3b3f46", transparent: true, opacity: 0.55 });
      this.materials.push(mat);
      this.lines = new THREE.LineSegments(geo, mat);
      this.lines.frustumCulled = false;
      this.group.add(this.lines);
      return;
    }

    const mats = {} as Record<Side, THREE.MeshStandardMaterial>;
    for (const side of ["left", "right", "center"] as Side[]) {
      mats[side] = new THREE.MeshStandardMaterial({ color: SIDE_COLORS[side], roughness: 0.55, metalness: 0 });
      this.materials.push(mats[side]);
    }
    for (const s of this.segments) {
      s.mesh = new THREE.Mesh(UNIT_CYLINDER, mats[s.side]);
      s.mesh.castShadow = true;
      this.group.add(s.mesh);
    }
    const jointRadius = jointRadii(clip, this.segments);
    this.jointMeshes = jointRadius.map((r, j) => {
      if (r === 0) return null;
      const m = new THREE.Mesh(UNIT_SPHERE, mats[rig.side[j]]);
      m.scale.setScalar(r);
      m.castShadow = true;
      this.group.add(m);
      return m;
    });
    if (rig.head >= 0 && clip.joints[rig.head].endSite) {
      this.head = new THREE.Mesh(UNIT_SPHERE, mats.center);
      this.head.castShadow = true;
      this.group.add(this.head);
    }
  }

  update(pose: Pose) {
    if (this.lines) {
      const attr = this.lines.geometry.getAttribute("position") as THREE.BufferAttribute;
      const arr = attr.array as Float32Array;
      this.segments.forEach((s, i) => {
        read(pose, s.from, va).toArray(arr, i * 6);
        read(pose, s.to, vb).toArray(arr, i * 6 + 3);
      });
      attr.needsUpdate = true;
      return;
    }
    for (const s of this.segments) {
      const m = s.mesh!;
      read(pose, s.from, va);
      read(pose, s.to, vb);
      dir.subVectors(vb, va);
      const len = dir.length();
      m.visible = len > 1e-6;
      if (!m.visible) continue;
      m.position.addVectors(va, vb).multiplyScalar(0.5);
      m.quaternion.setFromUnitVectors(UP, dir.divideScalar(len));
      m.scale.set(s.radius, len, s.radius);
    }
    this.jointMeshes.forEach((m, j) => {
      if (m) m.position.set(pose.pos[j * 3], pose.pos[j * 3 + 1], pose.pos[j * 3 + 2]);
    });
    if (this.head) {
      read(pose, { joint: this.headJoint, end: false }, va);
      read(pose, { joint: this.headJoint, end: true }, vb);
      const ball = headBall(va.distanceTo(vb));
      this.head.position.lerpVectors(va, vb, ball.along);
      this.head.scale.setScalar(ball.radius);
    }
  }

  dispose() {
    this.lines?.geometry.dispose();
    for (const m of this.materials) m.dispose();
    this.group.removeFromParent();
  }
}
