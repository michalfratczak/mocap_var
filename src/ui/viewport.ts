/**
 * The 3D view: floor, actor, ghost of the original, the object moving along
 * its track, grasp points (draggable over the object's surface), hand gaps,
 * contact and reach markers.
 */
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import type { ClipAnalysis, Hand } from "../core/analysis";
import { footPoints, handTrack, inContact, type Annotations, type ContactTrack } from "../core/annotations";
import type { BvhClip } from "../core/bvh";
import type { ObjectTrack } from "../core/carry";
import { palmTarget, type Grasp } from "../core/grasp";
import type { Vec3 } from "../core/math";
import type { PointRef, Rig } from "../core/rig";
import { computePose, createPose, type Pose } from "../core/skeleton";
import { GapLines, GraspMarkers } from "./graspView";
import { PlacedObject } from "./placedObject";
import { SIDE_COLORS, SkeletonView } from "./skeletonView";

/** Markers showing which hands touch the object and which feet are planted, in the current frame. */
class ContactMarkers {
  readonly group = new THREE.Group();
  private hands: { track: ContactTrack; joint: number; tip: PointRef; mesh: THREE.Mesh }[] = [];
  private feet: { track: ContactTrack; points: PointRef[]; mesh: THREE.Mesh }[] = [];
  private geometries: THREE.BufferGeometry[] = [];
  private materials: THREE.Material[] = [];

  constructor(a: ClipAnalysis) {
    const sphere = new THREE.SphereGeometry(1, 20, 14);
    const disc = new THREE.CircleGeometry(1, 40);
    this.geometries.push(sphere, disc);
    const r = a.rig;
    for (const [track, joint, tip, side] of [
      ["leftHand", r.leftHand, r.leftTip, "left"],
      ["rightHand", r.rightHand, r.rightTip, "right"],
    ] as const) {
      if (joint < 0 || !tip) continue;
      const mat = new THREE.MeshBasicMaterial({ color: SIDE_COLORS[side], transparent: true, opacity: 0.35, depthWrite: false });
      this.materials.push(mat);
      const mesh = new THREE.Mesh(sphere, mat);
      mesh.scale.setScalar(6.5);
      this.group.add(mesh);
      this.hands.push({ track, joint, tip, mesh });
    }
    for (const [track, ankle, toe, side] of [
      ["leftFoot", r.leftFoot, r.leftToe, "left"],
      ["rightFoot", r.rightFoot, r.rightToe, "right"],
    ] as const) {
      const points = footPoints(ankle, toe);
      if (points.length < 2) continue;
      const mat = new THREE.MeshBasicMaterial({ color: SIDE_COLORS[side], transparent: true, opacity: 0.45, depthWrite: false, side: THREE.DoubleSide });
      this.materials.push(mat);
      const mesh = new THREE.Mesh(disc, mat);
      mesh.renderOrder = 1;
      this.group.add(mesh);
      this.feet.push({ track, points, mesh });
    }
  }

  update(pose: Pose, ann: Annotations | null, frame: number, floorY: number) {
    const p = (ref: PointRef) => {
      const src = ref.end ? pose.end : pose.pos;
      return new THREE.Vector3(src[ref.joint * 3], src[ref.joint * 3 + 1], src[ref.joint * 3 + 2]);
    };
    for (const h of this.hands) {
      h.mesh.visible = !!ann && inContact(ann, h.track, frame);
      if (h.mesh.visible) h.mesh.position.copy(p({ joint: h.joint, end: false }).lerp(p(h.tip), 0.5));
    }
    for (const f of this.feet) {
      f.mesh.visible = !!ann && inContact(ann, f.track, frame);
      if (!f.mesh.visible) continue;
      const heel = p(f.points[0]), tip = p(f.points[f.points.length - 1]);
      heel.y = tip.y = 0;
      const len = heel.distanceTo(tip);
      f.mesh.position.set((heel.x + tip.x) / 2, floorY + 0.3, (heel.z + tip.z) / 2);
      // Lay the disc flat, then turn its long (local X) axis along the foot.
      f.mesh.rotation.set(-Math.PI / 2, 0, 0);
      f.mesh.rotateZ(Math.atan2(-(tip.z - heel.z), tip.x - heel.x));
      f.mesh.scale.set(len / 2 + 4, 6, 1);
    }
  }

  dispose() {
    this.group.removeFromParent();
    for (const g of this.geometries) g.dispose();
    for (const m of this.materials) m.dispose();
  }
}

const EYE_HEIGHT = 90; // cm: where the camera looks on the actor

export interface GraspDragHandlers {
  start: (hand: Hand) => void;
  /** A new point on the object's surface (object local frame) under the pointer. */
  move: (hand: Hand, point: Vec3, normal: Vec3) => void;
  end: (hand: Hand) => void;
}

export class Viewport {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera = new THREE.PerspectiveCamera(40, 1, 5, 20000);
  readonly controls: OrbitControls;

  private light = new THREE.DirectionalLight("#ffffff", 2.2);
  private ground: THREE.Mesh;
  private grid: THREE.GridHelper;
  private markers = new THREE.Group();

  private clip: BvhClip | null = null;
  private original: BvhClip | null = null;
  private pose: Pose | null = null;
  private originalPose: Pose | null = null;
  private actor: SkeletonView | null = null;
  private ghost: SkeletonView | null = null;
  private frame = 0;
  private follow = true;
  private placed: PlacedObject | null = null;
  private contacts: ContactMarkers | null = null;
  private annotations: Annotations | null = null;
  private floorY = 0;
  private rig: Rig | null = null;
  private track: ObjectTrack | null = null;
  private grasps: Grasp[] = [];
  private graspMarkers = new GraspMarkers();
  private gapLines = new GapLines();
  private dragging: Hand | null = null;
  private hovered: Hand | null = null;
  private raycaster = new THREE.Raycaster();
  graspDrag: GraspDragHandlers | null = null;

  private renderQueued = false;
  private resizeObserver: ResizeObserver;

  constructor(private container: HTMLElement) {
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    container.appendChild(this.renderer.domElement);

    this.scene.background = new THREE.Color("#eef0f3");
    this.scene.add(new THREE.HemisphereLight("#ffffff", "#b9bec7", 1.4));
    this.light.castShadow = true;
    this.light.shadow.mapSize.set(2048, 2048);
    const sc = this.light.shadow.camera;
    sc.left = sc.bottom = -250;
    sc.right = sc.top = 250;
    sc.near = 10;
    sc.far = 2000;
    this.light.shadow.bias = -0.0005;
    this.scene.add(this.light, this.light.target);

    this.ground = new THREE.Mesh(
      new THREE.PlaneGeometry(6000, 6000),
      new THREE.MeshStandardMaterial({ color: "#e3e6ea", roughness: 1 }),
    );
    this.ground.rotation.x = -Math.PI / 2;
    this.ground.receiveShadow = true;
    this.grid = new THREE.GridHelper(2000, 40, "#b4bac3", "#cfd3d9");
    this.scene.add(this.ground, this.grid, this.markers);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.addEventListener("change", () => this.requestRender());
    this.camera.position.set(350, 220, 350);
    this.controls.target.set(0, EYE_HEIGHT, 0);
    this.controls.update();

    this.scene.add(this.gapLines.group);
    // Capture phase on the container, so a grasp drag starts before the orbit controls see the press.
    container.addEventListener("pointerdown", this.onPointerDown, true);
    container.addEventListener("pointermove", this.onPointerMove);
    container.addEventListener("pointerup", this.onPointerUp);
    container.addEventListener("pointercancel", this.onPointerUp);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(container);
    this.resize();
  }

  /** Show a clip. `original` is drawn as a ghost; for now it is the same motion. */
  setClip(clip: BvhClip, analysis: ClipAnalysis, original: BvhClip = clip) {
    this.actor?.dispose();
    this.ghost?.dispose();
    this.clip = clip;
    this.original = original;
    this.pose = createPose(clip);
    this.originalPose = createPose(original);
    this.actor = new SkeletonView(clip, analysis.rig, "solid");
    const ghostVisible = this.ghost ? this.ghost.group.visible : true;
    this.ghost = new SkeletonView(original, analysis.rig, "ghost");
    this.ghost.group.visible = ghostVisible;
    const contactsVisible = this.contacts ? this.contacts.group.visible : true;
    this.contacts?.dispose();
    this.contacts = new ContactMarkers(analysis);
    this.contacts.group.visible = contactsVisible;
    this.annotations = null;
    this.scene.add(this.actor.group, this.ghost.group, this.contacts.group);

    this.floorY = analysis.floorY;
    this.rig = analysis.rig;
    this.track = null;
    this.ground.position.y = analysis.floorY - 0.1;
    this.grid.position.y = analysis.floorY;
    this.setMarkers(analysis);
    this.frame = 0;
    this.updatePoses();
    this.frameCamera();
  }

  setFrame(frame: number) {
    if (frame === this.frame) return;
    this.frame = frame;
    this.updatePoses();
  }

  /** Swap in a changed version of the same motion (e.g. after clean-up) without resetting the view. */
  replaceMotion(clip: BvhClip) {
    if (!this.clip || clip.joints.length !== this.clip.joints.length) return;
    this.clip = clip;
    this.updatePoses();
  }

  setAnnotations(ann: Annotations | null) {
    this.annotations = ann;
    this.updatePoses();
  }

  /** Contact markers, grasp points and hand gap lines. */
  setContactsVisible(on: boolean) {
    if (this.contacts) this.contacts.group.visible = on;
    this.graspMarkers.group.visible = on;
    this.gapLines.group.visible = on;
    this.requestRender();
  }

  /** Where the object is in each frame (or null: it stays where it is). */
  setObjectTrack(track: ObjectTrack | null) {
    this.track = track;
    this.updatePoses();
  }

  setGrasps(grasps: Grasp[]) {
    this.grasps = grasps;
    this.graspMarkers.set(grasps, this.dragging ?? this.hovered);
    this.updatePoses();
  }

  setFollow(on: boolean) {
    this.follow = on;
    if (on) this.followActor();
    this.requestRender();
  }

  setGhostVisible(on: boolean) {
    if (this.ghost) this.ghost.group.visible = on;
    this.requestRender();
  }

  setMarkersVisible(on: boolean) {
    this.markers.visible = on;
    this.requestRender();
  }

  /** Show an object (or none). The returned handle positions it. */
  setObject(placed: PlacedObject | null) {
    this.graspMarkers.group.removeFromParent();
    this.placed?.dispose();
    this.placed = placed;
    this.grasps = [];
    this.graspMarkers.set([]);
    if (placed) {
      this.scene.add(placed.outer);
      placed.outer.add(this.graspMarkers.group);
    }
    this.updatePoses();
    this.requestRender();
  }


  /** Root position at the current frame, or null. */
  rootPosition(): Vec3 | null {
    if (!this.pose) return null;
    return [this.pose.pos[0], this.pose.pos[1], this.pose.pos[2]];
  }

  private setMarkers(a: ClipAnalysis) {
    for (const child of [...this.markers.children]) {
      child.removeFromParent();
      const m = child as THREE.Mesh;
      m.geometry?.dispose();
      (m.material as THREE.Material)?.dispose();
    }
    const add = (r: { hand: "left" | "right"; point: Vec3 } | null, inner: number, outer: number) => {
      if (!r) return;
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(inner, outer, 48),
        new THREE.MeshBasicMaterial({ color: SIDE_COLORS[r.hand], transparent: true, opacity: 0.85, side: THREE.DoubleSide }),
      );
      ring.rotation.x = -Math.PI / 2;
      ring.position.set(r.point[0], a.floorY + 0.15, r.point[2]);
      this.markers.add(ring);
    };
    add(a.pickup, 9, 12);
    add(a.setDown, 10.5, 12);
  }

  private updatePoses() {
    if (!this.clip || !this.pose || !this.actor) return;
    computePose(this.clip, this.frame, this.pose);
    this.actor.update(this.pose);
    this.contacts?.update(this.pose, this.annotations, this.frame, this.floorY);
    if (this.placed && this.track) {
      const f = Math.min(this.frame, this.track.pos.length / 3 - 1);
      this.placed.setPose(this.track.pos.subarray(f * 3, f * 3 + 3), this.track.rot.subarray(f * 4, f * 4 + 4));
    }
    this.updateGapLines();
    if (this.ghost && this.original && this.originalPose) {
      computePose(this.original, Math.min(this.frame, this.original.frameCount - 1), this.originalPose);
      this.ghost.update(this.originalPose);
    }
    if (this.follow) this.followActor();
    this.requestRender();
  }

  /** Dashed line from each holding hand's palm to where its grasp needs the palm. */
  private updateGapLines() {
    for (const hand of ["left", "right"] as const) {
      const g = this.grasps.find((x) => x.hand === hand);
      const rig = this.rig, pose = this.pose;
      const joint = hand === "left" ? rig?.leftHand : rig?.rightHand;
      const tip = hand === "left" ? rig?.leftTip : rig?.rightTip;
      if (!g || !this.placed || !rig || !pose || joint === undefined || joint < 0 || !tip || !this.annotations
        || !inContact(this.annotations, handTrack(hand), this.frame)) {
        this.gapLines.set(hand, null, null);
        continue;
      }
      const t = tip.end ? pose.end : pose.pos;
      const wrist = new THREE.Vector3(pose.pos[joint * 3], pose.pos[joint * 3 + 1], pose.pos[joint * 3 + 2]);
      const palm = wrist.lerp(new THREE.Vector3(t[tip.joint * 3], t[tip.joint * 3 + 1], t[tip.joint * 3 + 2]), 0.5);
      const target = new THREE.Vector3(...palmTarget(g)).applyMatrix4(this.placed.outer.matrixWorld);
      this.gapLines.set(hand, palm, target);
    }
  }

  // ---- dragging grasp points ----

  private pointerRay(e: PointerEvent): THREE.Ray {
    const r = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    this.raycaster.setFromCamera(ndc, this.camera);
    return this.raycaster.ray;
  }

  private pickGrasp(e: PointerEvent): Hand | null {
    if (!this.placed || !this.graspMarkers.group.visible || this.graspMarkers.pickTargets.length === 0) return null;
    this.pointerRay(e);
    const hit = this.raycaster.intersectObjects(this.graspMarkers.pickTargets, false)[0];
    return hit ? (hit.object.userData.hand as Hand) : null;
  }

  private onPointerDown = (e: PointerEvent) => {
    if (e.button !== 0 || e.target !== this.renderer.domElement || !this.graspDrag) return;
    const hand = this.pickGrasp(e);
    if (!hand) return;
    e.stopPropagation();
    e.preventDefault();
    this.controls.enabled = false;
    this.container.setPointerCapture(e.pointerId);
    this.dragging = hand;
    this.renderer.domElement.style.cursor = "grabbing";
    this.graspDrag.start(hand);
    this.graspMarkers.set(this.grasps, hand);
    this.requestRender();
  };

  private onPointerMove = (e: PointerEvent) => {
    if (this.dragging && this.placed && this.graspDrag) {
      const ray = this.pointerRay(e).clone();
      const inv = this.placed.outer.matrixWorld.clone().invert();
      ray.applyMatrix4(inv);
      const hit = this.placed.surface.raycast([ray.origin.x, ray.origin.y, ray.origin.z], [ray.direction.x, ray.direction.y, ray.direction.z]);
      if (hit) this.graspDrag.move(this.dragging, hit.point, hit.normal);
      return;
    }
    if (e.buttons !== 0 || !this.graspDrag) return;
    const hand = this.pickGrasp(e);
    if (hand !== this.hovered) {
      this.hovered = hand;
      this.renderer.domElement.style.cursor = hand ? "grab" : "";
      this.graspMarkers.set(this.grasps, hand);
      this.requestRender();
    }
  };

  private onPointerUp = (e: PointerEvent) => {
    if (!this.dragging) return;
    const hand = this.dragging;
    this.dragging = null;
    this.controls.enabled = true;
    if (this.container.hasPointerCapture(e.pointerId)) this.container.releasePointerCapture(e.pointerId);
    this.renderer.domElement.style.cursor = this.hovered ? "grab" : "";
    this.graspMarkers.set(this.grasps, this.hovered);
    this.graspDrag?.end(hand);
    this.requestRender();
  };

  /** Keep the camera's view of the actor while the actor moves. */
  private followActor() {
    const root = this.rootPosition();
    if (!root) return;
    const t = this.controls.target;
    const dx = root[0] - t.x, dz = root[2] - t.z;
    t.x += dx;
    t.z += dz;
    this.camera.position.x += dx;
    this.camera.position.z += dz;
    this.controls.update();
    this.moveLight();
  }

  private frameCamera() {
    const root = this.rootPosition();
    if (!root) return;
    this.controls.target.set(root[0], EYE_HEIGHT + (this.grid.position.y || 0), root[2]);
    this.camera.position.set(root[0] + 330, EYE_HEIGHT + 150, root[2] + 330);
    this.controls.update();
    this.moveLight();
    this.requestRender();
  }

  private moveLight() {
    const t = this.controls.target;
    this.light.position.set(t.x + 250, t.y + 600, t.z + 180);
    this.light.target.position.set(t.x, this.grid.position.y, t.z);
  }

  private resize() {
    const w = this.container.clientWidth, h = this.container.clientHeight;
    if (w === 0 || h === 0) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.requestRender();
  }

  requestRender() {
    if (this.renderQueued) return;
    this.renderQueued = true;
    requestAnimationFrame(() => {
      this.renderQueued = false;
      this.renderer.render(this.scene, this.camera);
    });
  }

  dispose() {
    this.resizeObserver.disconnect();
    this.container.removeEventListener("pointerdown", this.onPointerDown, true);
    this.container.removeEventListener("pointermove", this.onPointerMove);
    this.container.removeEventListener("pointerup", this.onPointerUp);
    this.container.removeEventListener("pointercancel", this.onPointerUp);
    this.controls.dispose();
    this.graspMarkers.dispose();
    this.gapLines.dispose();
    this.actor?.dispose();
    this.ghost?.dispose();
    this.contacts?.dispose();
    this.placed?.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}
