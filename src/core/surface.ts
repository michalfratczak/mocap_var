/**
 * Fast queries on an object's surface: where a ray first hits it, and the
 * nearest surface point to a point. Uses three-mesh-bvh, so it stays fast for
 * meshes with millions of triangles. Runs in Node too (no WebGL needed).
 *
 * The bounding volume hierarchy is built once, in the mesh's own coordinates
 * ("content space"). Queries are made in the object's local frame (cm, Y up,
 * bottom centre at the origin), which differs from content space by a
 * similarity transform (rotation, uniform scale, translation) set with
 * `setTransform`. Changing units, up axis or scale only changes that transform.
 */
import * as THREE from "three";
import { MeshBVH } from "three-mesh-bvh";
import type { Vec3 } from "./math";

export interface SurfaceHit {
  point: Vec3;
  /** Unit normal of the triangle hit. Oriented against the ray, or away from the object's centre line for nearest-point queries. */
  normal: Vec3;
  /** In local units (cm). */
  distance: number;
}

const ray = new THREE.Ray();
const v = new THREE.Vector3();
const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
const n = new THREE.Vector3();
const INSIDE_RAYS: Vec3[] = [[0.31, 0.93, 0.19], [-0.83, 0.21, 0.52], [0.17, -0.4, -0.9]].map(([x, y, z]) => {
  const l = Math.hypot(x, y, z);
  return [x / l, y / l, z / l] as Vec3;
});

export class Surface {
  readonly bvh: MeshBVH;
  readonly triangles: number;
  private toLocal = new THREE.Matrix4();
  private toContent = new THREE.Matrix4();
  private normalToLocal = new THREE.Matrix3();
  private scale = 1;

  constructor(readonly geometry: THREE.BufferGeometry) {
    this.bvh = new MeshBVH(geometry);
    this.triangles = (geometry.index ? geometry.index.count : geometry.getAttribute("position").count) / 3;
  }

  /** One surface from every mesh under `root`, in `root`'s own coordinates. */
  static fromObject(root: THREE.Object3D): Surface {
    root.updateMatrixWorld(true);
    const rootInv = root.matrixWorld.clone().invert();
    const positions: number[] = [];
    const indices: number[] = [];
    const m = new THREE.Matrix4();
    root.traverse((o) => {
      const mesh = o as THREE.Mesh;
      if (!mesh.isMesh || !mesh.geometry) return;
      const pos = mesh.geometry.getAttribute("position");
      if (!pos) return;
      m.multiplyMatrices(rootInv, mesh.matrixWorld);
      const base = positions.length / 3;
      for (let i = 0; i < pos.count; i++) {
        v.fromBufferAttribute(pos, i).applyMatrix4(m);
        positions.push(v.x, v.y, v.z);
      }
      const idx = mesh.geometry.index;
      if (idx) for (let i = 0; i < idx.count; i++) indices.push(base + idx.getX(i));
      else for (let i = 0; i < pos.count; i++) indices.push(base + i);
    });
    if (indices.length < 3) throw new Error("The object has no triangles.");
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    g.setIndex(positions.length / 3 > 65535 ? new THREE.Uint32BufferAttribute(indices, 1) : new THREE.Uint16BufferAttribute(indices, 1));
    return new Surface(g);
  }

  /** Set the content-to-local transform. It must be a similarity (uniform scale). */
  setTransform(contentToLocal: THREE.Matrix4) {
    this.toLocal.copy(contentToLocal);
    this.toContent.copy(contentToLocal).invert();
    this.normalToLocal.getNormalMatrix(contentToLocal);
    this.scale = new THREE.Vector3().setFromMatrixScale(contentToLocal).x;
  }

  /** First hit of a ray (local space), either side of the surface, or null. */
  raycast(origin: Vec3, dir: Vec3, maxDistance = Infinity): SurfaceHit | null {
    ray.origin.set(...origin).applyMatrix4(this.toContent);
    ray.direction.set(...dir).transformDirection(this.toContent);
    const hit = this.bvh.raycastFirst(ray, THREE.DoubleSide, 0, maxDistance / this.scale);
    if (!hit || hit.faceIndex == null) return null;
    const point = hit.point.applyMatrix4(this.toLocal);
    const normal = this.faceNormal(hit.faceIndex);
    if (normal.x * dir[0] + normal.y * dir[1] + normal.z * dir[2] > 0) normal.negate();
    return { point: [point.x, point.y, point.z], normal: [normal.x, normal.y, normal.z], distance: hit.distance * this.scale };
  }

  /** Nearest surface point to `p` (local space). The normal is turned to point away from `centre`. */
  closestPoint(p: Vec3, centre: Vec3): SurfaceHit {
    v.set(...p).applyMatrix4(this.toContent);
    const hit = this.bvh.closestPointToPoint(v)!;
    const point = hit.point.clone().applyMatrix4(this.toLocal);
    const normal = this.faceNormal(hit.faceIndex);
    if (normal.x * (point.x - centre[0]) + normal.y * (point.y - centre[1]) + normal.z * (point.z - centre[2]) < 0) normal.negate();
    return { point: [point.x, point.y, point.z], normal: [normal.x, normal.y, normal.z], distance: hit.distance * this.scale };
  }

  /**
   * Whether a point (local space) is inside the object: a ray from it crosses
   * the surface an odd number of times. Three rays in skewed directions vote,
   * so a ray grazing an edge (counted twice) or a small hole does not decide it.
   */
  inside(p: Vec3): boolean {
    let votes = 0;
    for (const d of INSIDE_RAYS) {
      ray.origin.set(...p).applyMatrix4(this.toContent);
      ray.direction.set(...d).transformDirection(this.toContent);
      if (this.bvh.raycast(ray, THREE.DoubleSide).length % 2 === 1) votes++;
    }
    return votes >= 2;
  }

  /** Geometric normal of a triangle, in local space. */
  private faceNormal(face: number): THREE.Vector3 {
    const pos = this.geometry.getAttribute("position");
    const idx = this.geometry.index!;
    a.fromBufferAttribute(pos, idx.getX(face * 3));
    b.fromBufferAttribute(pos, idx.getX(face * 3 + 1));
    c.fromBufferAttribute(pos, idx.getX(face * 3 + 2));
    n.subVectors(c, b).cross(a.sub(b));
    return n.applyMatrix3(this.normalToLocal).normalize().clone();
  }

  dispose() {
    this.geometry.dispose();
  }
}
