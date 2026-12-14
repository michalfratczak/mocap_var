/**
 * An uploaded object in the scene: converted to cm and Y-up, scaled, with its
 * bottom centre at its origin. Where it is and how it is turned in each frame
 * comes from the object motion (core/carry.ts) through `setPose`.
 *
 *   outer  (pose in the frame: position and rotation)
 *   └ inner  (up-axis rotation, unit and user scale, offset so the bottom centre is at the origin)
 *     └ content  (as loaded, in file units)
 *
 * `surface` answers ray and nearest-point queries in outer's local frame.
 */
import * as THREE from "three";
import type { UnitGuess } from "../core/analysis";
import type { GraspMode } from "../core/grasp";
import type { Vec3 } from "../core/math";
import type { MeshFormat, UpAxis } from "../core/objectUnits";
import { Surface } from "../core/surface";

export interface ObjectSettings {
  unit: UnitGuess;
  upAxis: UpAxis;
  /** Extra uniform scale on top of the unit conversion. */
  scale: number;
  /** Turn about the vertical relative to the actor's facing at the grab, degrees. */
  yawDeg: number;
  graspMode: GraspMode;
  keepUpright: boolean;
  /** Move the actor's hands onto the grasp points (arm IK). */
  moveArms: boolean;
  /** Squat and bend the body so the hands reach. */
  fitBody: boolean;
  /** Two-hand grasps: both hands hold whenever the holding hand does. */
  bothHands: boolean;
}

export interface LoadedObject {
  name: string;
  format: MeshFormat;
  content: THREE.Object3D;
  triangles: number;
  /** Largest side of the bounding box, in file units. */
  maxDim: number;
}

const box = new THREE.Box3();
const size = new THREE.Vector3();
const center = new THREE.Vector3();

export class PlacedObject {
  readonly outer = new THREE.Group();
  readonly inner = new THREE.Group();
  readonly surface: Surface;

  constructor(readonly loaded: LoadedObject) {
    this.surface = Surface.fromObject(loaded.content);
    this.inner.add(loaded.content);
    this.outer.add(this.inner);
    loaded.content.traverse((o) => {
      if ((o as THREE.Mesh).isMesh) {
        o.castShadow = true;
        o.receiveShadow = true;
      }
    });
  }

  /** Apply units, up axis and scale. Returns the object's size in cm (width, height, depth). */
  apply(s: Pick<ObjectSettings, "unit" | "upAxis" | "scale">): Vec3 {
    const inner = this.inner;
    this.outer.remove(inner);
    inner.position.set(0, 0, 0);
    inner.rotation.set(0, 0, 0);
    if (s.upAxis === "Z") inner.rotation.x = -Math.PI / 2; // +Z becomes +Y
    else if (s.upAxis === "X") inner.rotation.z = Math.PI / 2; // +X becomes +Y
    inner.scale.setScalar(s.unit.toCm * s.scale);
    inner.updateMatrixWorld(true);
    box.setFromObject(inner, true);
    box.getSize(size);
    box.getCenter(center);
    inner.position.set(-center.x, -box.min.y, -center.z);
    inner.updateMatrix();
    this.outer.add(inner);
    this.outer.updateMatrixWorld(true);
    const content = this.loaded.content;
    content.updateMatrix();
    this.surface.setTransform(inner.matrix.clone().multiply(content.matrix));
    return [size.x, size.y, size.z];
  }

  /** Position (bottom centre) and rotation quaternion [x, y, z, w]. */
  setPose(pos: ArrayLike<number>, rot: ArrayLike<number>) {
    this.outer.position.set(pos[0], pos[1], pos[2]);
    this.outer.quaternion.set(rot[0], rot[1], rot[2], rot[3]);
    this.outer.updateMatrixWorld(true);
  }

  dispose() {
    this.outer.removeFromParent();
    this.surface.dispose();
    this.loaded.content.traverse((o) => {
      const m = o as THREE.Mesh;
      if (!m.isMesh) return;
      m.geometry.dispose();
      const mats = Array.isArray(m.material) ? m.material : [m.material];
      for (const mat of mats) {
        for (const v of Object.values(mat)) if (v instanceof THREE.Texture) v.dispose();
        mat.dispose();
      }
    });
  }
}
