/**
 * The loaded object's meshes as GLB mesh data: every triangle mesh under a
 * root, in one frame (the object's own: bottom centre at the origin), in
 * metres. Keeps each material's colour, roughness and metalness, its colour
 * texture (already encoded, passed in by the caller: encoding images needs a
 * browser), vertex colours, UVs and multi-material groups.
 */
import * as THREE from "three";
import type { GlbMaterial, GlbMesh, GlbPrimitive, GlbTexture } from "./glb";

const CM = 0.01;

/** The textures to encode for `root`'s materials (colour maps only). */
export function colorTextures(root: THREE.Object3D): THREE.Texture[] {
  const out = new Set<THREE.Texture>();
  root.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    for (const mat of Array.isArray(m.material) ? m.material : [m.material]) {
      const map = (mat as THREE.MeshStandardMaterial).map;
      if (map) out.add(map);
    }
  });
  return [...out];
}

function glbMaterial(mat: THREE.Material, textures: Map<THREE.Texture, GlbTexture>): GlbMaterial {
  const m = mat as THREE.MeshStandardMaterial & Partial<THREE.MeshPhongMaterial>;
  const c = m.color ?? new THREE.Color(1, 1, 1);
  // Phong materials (OBJ/MTL) have shininess, not roughness.
  const roughness = m.roughness ?? (m.shininess !== undefined ? Math.min(1, Math.sqrt(2 / (m.shininess + 2))) : 0.6);
  const out: GlbMaterial = {
    name: mat.name || "object",
    color: [c.r, c.g, c.b, mat.transparent ? mat.opacity : 1],
    metallic: m.metalness ?? 0,
    roughness,
    doubleSided: mat.side === THREE.DoubleSide,
  };
  const tex = m.map ? textures.get(m.map) : undefined;
  if (tex) out.texture = tex;
  return out;
}

/**
 * @param frame world to the object's frame (cm); the meshes' world matrices
 *   must be current.
 */
export function glbMeshFrom(root: THREE.Object3D, frame: THREE.Matrix4, textures = new Map<THREE.Texture, GlbTexture>()): GlbMesh {
  const materials: GlbMaterial[] = [];
  const materialIndex = new Map<THREE.Material, number>();
  const primitives: GlbPrimitive[] = [];
  const toFrame = new THREE.Matrix4(), normalMatrix = new THREE.Matrix3();
  const v = new THREE.Vector3();

  root.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh || !mesh.visible) return;
    const geo = mesh.geometry;
    const pos = geo.getAttribute("position");
    if (!pos) return;
    toFrame.multiplyMatrices(frame, mesh.matrixWorld);
    normalMatrix.getNormalMatrix(toFrame);
    const flip = toFrame.determinant() < 0;
    let normal = geo.getAttribute("normal");
    if (!normal) {
      const g = geo.clone();
      g.computeVertexNormals();
      normal = g.getAttribute("normal");
    }
    const uv = geo.getAttribute("uv"), color = geo.getAttribute("color");
    const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    const count = geo.index ? geo.index.count : pos.count;
    const groups = geo.groups.length && Array.isArray(mesh.material)
      ? geo.groups
      : [{ start: 0, count, materialIndex: 0 }];

    for (const grp of groups) {
      const mat = mats[grp.materialIndex ?? 0];
      if (!mat) continue;
      const end = Math.min(count, grp.start + grp.count);
      // Only the vertices this group uses, renumbered.
      const remap = new Map<number, number>();
      const used: number[] = [];
      const indices = new Uint32Array(Math.max(0, end - grp.start) - (Math.max(0, end - grp.start) % 3));
      for (let i = 0; i < indices.length; i++) {
        const src = geo.index ? geo.index.getX(grp.start + i) : grp.start + i;
        let k = remap.get(src);
        if (k === undefined) { k = used.length; remap.set(src, k); used.push(src); }
        indices[i] = k;
      }
      if (!indices.length) continue;
      if (flip) for (let i = 0; i < indices.length; i += 3) [indices[i + 1], indices[i + 2]] = [indices[i + 2], indices[i + 1]];

      const positions = new Float32Array(used.length * 3), normals = new Float32Array(used.length * 3);
      used.forEach((s, k) => {
        v.fromBufferAttribute(pos, s).applyMatrix4(toFrame).multiplyScalar(CM).toArray(positions, k * 3);
        v.fromBufferAttribute(normal, s).applyMatrix3(normalMatrix).normalize().toArray(normals, k * 3);
      });
      const prim: GlbPrimitive = { positions, normals, indices, material: 0 };
      const map = (mat as THREE.MeshStandardMaterial).map;
      if (uv) {
        const flipV = !!map && map.flipY; // glTF's v runs down the image
        prim.uvs = new Float32Array(used.length * 2);
        used.forEach((s, k) => {
          prim.uvs![k * 2] = uv.getX(s);
          prim.uvs![k * 2 + 1] = flipV ? 1 - uv.getY(s) : uv.getY(s);
        });
      }
      if (color && (mat as THREE.MeshStandardMaterial).vertexColors) {
        const size = color.itemSize === 4 ? 4 : 3;
        const data = new Float32Array(used.length * size);
        used.forEach((s, k) => {
          for (let c = 0; c < size; c++) data[k * size + c] = color.getComponent(s, c);
        });
        prim.colors = { data, size };
      }
      let mi = materialIndex.get(mat);
      if (mi === undefined) {
        mi = materials.push(glbMaterial(mat, textures)) - 1;
        materialIndex.set(mat, mi);
      }
      prim.material = mi;
      primitives.push(prim);
    }
  });
  return { primitives, materials };
}
