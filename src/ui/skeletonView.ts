/** Draws a skeleton pose: solid capsule-like bones, or thin "ghost" lines. */
import * as THREE from "three";
import type { BvhClip } from "../core/bvh";
import type { PointRef, Rig, Side } from "../core/rig";
import type { Pose } from "../core/skeleton";

export const SIDE_COLORS: Record<Side, string> = {
  left: "#2f6db5",
  right: "#d9822b",
  center: "#6b7280",
};

/** Bone radius in cm, by joint name. Order matters: first match wins. */
const RADII: [RegExp, number][] = [
  [/thumb/i, 1.4],
  [/finger|index|middle|ring|pinky/i, 1.6],
  [/hand|wrist/i, 2.2],
  [/radius|forearm|lowerarm|elbow/i, 2.6],
  [/humerus|upperarm|arm|shoulder/i, 3.2],
  [/clavicle|collar/i, 2.6],
  [/toe/i, 2.2],
  [/foot|ankle/i, 2.8],
  [/femur|thigh|upleg/i, 4.4],
  [/tibia|shin|calf|leg|knee/i, 3.4],
  [/hip/i, 3.6],
  [/neck/i, 3.0],
  [/back|spine|thorax|chest|torso|pelvis|root/i, 5.0],
];

function radiusFor(name: string): number {
  for (const [re, r] of RADII) if (re.test(name)) return r;
  return 2.5;
}

interface Segment {
  from: PointRef;
  to: PointRef;
  radius: number;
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
    // One segment per distinct bone: parent joint -> child joint, and joint -> End Site.
    const seen = new Set<string>();
    clip.joints.forEach((jt, j) => {
      if (jt.parent >= 0) {
        const key = `${jt.parent}:${jt.offset.map((v) => v.toFixed(4)).join(",")}`;
        if (!seen.has(key) && Math.hypot(...jt.offset) > 1e-6) {
          seen.add(key);
          this.segments.push({
            from: { joint: jt.parent, end: false }, to: { joint: j, end: false },
            radius: radiusFor(clip.joints[jt.parent].name), mesh: null,
          });
        }
      }
      if (jt.endSite && j !== rig.head) {
        this.segments.push({ from: { joint: j, end: false }, to: { joint: j, end: true }, radius: radiusFor(jt.name), mesh: null });
      }
    });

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
    const jointRadius = new Array<number>(clip.joints.length).fill(0);
    for (const s of this.segments) {
      const side = rig.side[s.to.end ? s.to.joint : s.from.joint];
      s.mesh = new THREE.Mesh(UNIT_CYLINDER, mats[side]);
      s.mesh.castShadow = true;
      this.group.add(s.mesh);
      for (const j of [s.from.joint, s.to.end ? -1 : s.to.joint]) {
        if (j >= 0) jointRadius[j] = Math.max(jointRadius[j], s.radius);
      }
    }
    this.jointMeshes = jointRadius.map((r, j) => {
      if (r === 0) return null;
      const m = new THREE.Mesh(UNIT_SPHERE, mats[rig.side[j]]);
      m.scale.setScalar(r * 1.05);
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
      const len = va.distanceTo(vb);
      this.head.position.lerpVectors(va, vb, 0.55);
      this.head.scale.setScalar(Math.min(12, Math.max(7, len * 0.6)));
    }
  }

  dispose() {
    this.lines?.geometry.dispose();
    for (const m of this.materials) m.dispose();
    this.group.removeFromParent();
  }
}
