/**
 * Loading object meshes from files the user picks or drops. Everything stays
 * in the browser. GLB, glTF (with its .bin and textures dropped alongside),
 * OBJ (with an optional .mtl and textures), STL and PLY.
 */
import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { MTLLoader } from "three/addons/loaders/MTLLoader.js";
import { OBJLoader } from "three/addons/loaders/OBJLoader.js";
import { PLYLoader } from "three/addons/loaders/PLYLoader.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";
import type { MeshFormat } from "../core/objectUnits";
import type { LoadedObject } from "./placedObject";

export const OBJECT_EXTENSIONS = [".glb", ".gltf", ".obj", ".stl", ".ply"];
/** Files accepted alongside a main mesh file. */
export const OBJECT_ACCEPT = [...OBJECT_EXTENSIONS, ".bin", ".mtl", ".png", ".jpg", ".jpeg", ".webp", ".ktx2"].join(",");

const ext = (name: string) => name.slice(name.lastIndexOf(".")).toLowerCase();
const base = (path: string) => decodeURIComponent(path.split(/[\\/]/).pop() ?? path).toLowerCase();

export class ObjectLoadError extends Error {}

function defaultMaterial(vertexColors = false) {
  return new THREE.MeshStandardMaterial({ color: vertexColors ? "#ffffff" : "#9aa7b4", roughness: 0.6, metalness: 0.05, vertexColors });
}

function meshFromGeometry(geo: THREE.BufferGeometry): THREE.Mesh {
  if (!geo.getAttribute("normal")) geo.computeVertexNormals();
  return new THREE.Mesh(geo, defaultMaterial(!!geo.getAttribute("color")));
}

export function stats(content: THREE.Object3D): { triangles: number; maxDim: number } {
  let triangles = 0;
  content.updateMatrixWorld(true);
  content.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    const g = m.geometry;
    triangles += (g.index ? g.index.count : g.getAttribute("position").count) / 3;
  });
  const size = new THREE.Box3().setFromObject(content, true).getSize(new THREE.Vector3());
  return { triangles: Math.round(triangles), maxDim: Math.max(size.x, size.y, size.z) };
}

export async function loadObjectFiles(files: File[]): Promise<LoadedObject> {
  const order = [".glb", ".gltf", ".obj", ".stl", ".ply"];
  const main = [...files].sort((a, b) => order.indexOf(ext(a.name)) - order.indexOf(ext(b.name)))
    .find((f) => order.includes(ext(f.name)));
  if (!main) throw new ObjectLoadError(`No mesh file found. Supported: ${OBJECT_EXTENSIONS.join(", ")}`);

  // Resolve references inside the mesh file (.bin, .mtl, textures) to the dropped files.
  const urls = new Map<string, string>();
  for (const f of files) urls.set(f.name.toLowerCase(), URL.createObjectURL(f));
  const manager = new THREE.LoadingManager();
  manager.setURLModifier((url) => urls.get(base(url)) ?? url);
  const mainUrl = urls.get(main.name.toLowerCase())!;
  const format = ext(main.name).slice(1) as MeshFormat;

  try {
    let content: THREE.Object3D;
    if (format === "glb" || format === "gltf") {
      content = (await new GLTFLoader(manager).loadAsync(mainUrl)).scene;
    } else if (format === "obj") {
      const loader = new OBJLoader(manager);
      const mtl = files.find((f) => ext(f.name) === ".mtl");
      if (mtl) {
        const materials = await new MTLLoader(manager).loadAsync(urls.get(mtl.name.toLowerCase())!);
        materials.preload();
        loader.setMaterials(materials);
      }
      content = await loader.loadAsync(mainUrl);
      if (!mtl) {
        content.traverse((o) => {
          if ((o as THREE.Mesh).isMesh) (o as THREE.Mesh).material = defaultMaterial();
        });
      }
    } else if (format === "stl") {
      content = meshFromGeometry(await new STLLoader(manager).loadAsync(mainUrl));
    } else {
      content = meshFromGeometry(await new PLYLoader(manager).loadAsync(mainUrl));
    }
    const s = stats(content);
    if (s.triangles === 0 || !(s.maxDim > 0)) throw new ObjectLoadError(`${main.name} has no triangles to show`);
    return { name: main.name, format, content, ...s };
  } catch (e) {
    if (e instanceof ObjectLoadError) throw e;
    throw new ObjectLoadError(`Could not read ${main.name}: ${e instanceof Error ? e.message : String(e)}`);
  } finally {
    // Textures are already decoded by now; give the blob memory back shortly after.
    setTimeout(() => urls.forEach((u) => URL.revokeObjectURL(u)), 5000);
  }
}

export type SampleKind = "box" | "bottle" | "ball";

/** Built-in test objects, in cm. */
export function sampleObject(kind: SampleKind): LoadedObject {
  const geo =
    kind === "box" ? new THREE.BoxGeometry(30, 20, 20)
    : kind === "bottle" ? new THREE.LatheGeometry(
        [[0, 0], [3.6, 0], [4, 1], [4, 20], [3.2, 24], [1.4, 27], [1.4, 31], [0, 31]].map(([x, y]) => new THREE.Vector2(x, y)), 32)
    : new THREE.SphereGeometry(12, 40, 24);
  const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: "#a3b18a", roughness: 0.55 }));
  const names: Record<SampleKind, string> = { box: "Box 30×20×20 cm", bottle: "Bottle Ø8×31 cm", ball: "Ball Ø24 cm" };
  return { name: names[kind], format: "sample", content: mesh, ...stats(mesh) };
}
