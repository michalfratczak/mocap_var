/**
 * Grasp points drawn on the object (a dot and a palm-sized disc facing out of
 * the surface), and dashed lines from each holding hand to where its grasp
 * needs the palm: the distance milestone 4 closes.
 */
import * as THREE from "three";
import type { Hand } from "../core/analysis";
import type { Grasp } from "../core/grasp";
import { SIDE_COLORS } from "./skeletonView";

const PICK_RADIUS = 4.5;
const PALM_RADIUS = 4;

/** Lives inside the object's outer group, so it moves with the object. */
export class GraspMarkers {
  readonly group = new THREE.Group();
  /** Invisible spheres, larger than the dots, for picking with the mouse. */
  readonly pickTargets: THREE.Mesh[] = [];
  private geometries = {
    dot: new THREE.SphereGeometry(1.3, 16, 10),
    pick: new THREE.SphereGeometry(PICK_RADIUS, 12, 8),
    disc: new THREE.CircleGeometry(PALM_RADIUS, 32),
  };
  private materials: THREE.Material[] = [];
  private pickMaterial = new THREE.MeshBasicMaterial({ visible: false });

  set(grasps: Grasp[], highlight: Hand | null = null) {
    this.clear();
    for (const g of grasps) {
      const color = SIDE_COLORS[g.hand];
      const strong = highlight === g.hand;
      const dotMat = new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true });
      const discMat = new THREE.MeshBasicMaterial({
        color, transparent: true, opacity: strong ? 0.6 : 0.35, side: THREE.DoubleSide, depthWrite: false,
      });
      this.materials.push(dotMat, discMat);
      const n = new THREE.Vector3(...g.normal);
      const dot = new THREE.Mesh(this.geometries.dot, dotMat);
      dot.position.set(...g.point);
      dot.renderOrder = 3;
      if (strong) dot.scale.setScalar(1.5);
      // A palm-sized disc just off the surface, facing out of it.
      const disc = new THREE.Mesh(this.geometries.disc, discMat);
      disc.position.set(...g.point).addScaledVector(n, 0.3);
      disc.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), n);
      disc.renderOrder = 2;
      const pick = new THREE.Mesh(this.geometries.pick, this.pickMaterial);
      pick.position.copy(dot.position);
      pick.userData.hand = g.hand;
      this.pickTargets.push(pick);
      this.group.add(disc, dot, pick);
    }
  }

  private clear() {
    for (const c of [...this.group.children]) c.removeFromParent();
    for (const m of this.materials) m.dispose();
    this.materials = [];
    this.pickTargets.length = 0;
  }

  dispose() {
    this.clear();
    this.group.removeFromParent();
    for (const g of Object.values(this.geometries)) g.dispose();
    this.pickMaterial.dispose();
  }
}

/** World-space dashed lines from palm to grasp target, one per hand. */
export class GapLines {
  readonly group = new THREE.Group();
  private lines: Record<Hand, THREE.Line>;

  constructor() {
    const make = (hand: Hand) => {
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
      const mat = new THREE.LineDashedMaterial({ color: SIDE_COLORS[hand], dashSize: 2, gapSize: 1.5, depthTest: false, transparent: true });
      const line = new THREE.Line(geo, mat);
      line.renderOrder = 4;
      line.visible = false;
      line.frustumCulled = false;
      this.group.add(line);
      return line;
    };
    this.lines = { left: make("left"), right: make("right") };
  }

  /** Show a line from `from` to `to` for a hand, or hide it (null). */
  set(hand: Hand, from: THREE.Vector3 | null, to: THREE.Vector3 | null) {
    const line = this.lines[hand];
    line.visible = !!from && !!to && from.distanceTo(to) > 0.5;
    if (!line.visible) return;
    const pos = line.geometry.getAttribute("position") as THREE.BufferAttribute;
    pos.setXYZ(0, from!.x, from!.y, from!.z);
    pos.setXYZ(1, to!.x, to!.y, to!.z);
    pos.needsUpdate = true;
    line.computeLineDistances();
  }

  dispose() {
    this.group.removeFromParent();
    for (const l of Object.values(this.lines)) {
      l.geometry.dispose();
      (l.material as THREE.Material).dispose();
    }
  }
}
