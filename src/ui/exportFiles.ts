/**
 * Saving the result: the motion as BVH, the actor and object as GLB. Files
 * are made in the browser and saved through a download link, or, when the
 * app runs as a Claude artifact (whose frame blocks download links), through
 * the artifact's downloads capability, which asks the viewer first. Nothing
 * is sent anywhere.
 */
import * as THREE from "three";
import { writeBvhIn, type BvhClip } from "../core/bvh";
import type { ObjectTrack } from "../core/carry";
import { writeGlb, type GlbTexture } from "../core/glb";
import { colorTextures, glbMeshFrom } from "../core/meshExport";
import type { Rig } from "../core/rig";
import type { PlacedObject } from "./placedObject";

/** A file-name-safe version of a name: letters, digits, - and _. */
export function fileBase(name: string): string {
  const base = name.replace(/\.[a-z0-9]+$/i, "").replace(/[^A-Za-z0-9_-]+/g, "_").replace(/^_+|_+$/g, "");
  return base || "motion";
}

interface ArtifactDownloads {
  save(file: { filename: string; data: Blob }): Promise<unknown>;
}
let artifactDownloads: Promise<ArtifactDownloads | null> | undefined;
/**
 * The artifact's downloads capability, or null outside a Claude artifact. The
 * artifact runtime may arrive after this module runs, so it is looked up when
 * first needed; inside an artifact it resolves to null where this view cannot
 * save files.
 */
function downloadsCapability(): Promise<ArtifactDownloads | null> | null {
  if (artifactDownloads) return artifactDownloads;
  const runtime = (globalThis as { claude?: { use?: (name: string) => Promise<unknown> } }).claude;
  if (typeof runtime?.use !== "function") return null;
  artifactDownloads = runtime.use("downloads").then((d) => (d as ArtifactDownloads | null) ?? null, () => null);
  return artifactDownloads;
}
// Ask early, so the answer is in by the first save.
queueMicrotask(() => void downloadsCapability());

/** Save a file for the viewer. Throws if it could not be saved (refused, or not possible in this view). */
export async function saveFile(name: string, blob: Blob): Promise<void> {
  const capability = downloadsCapability();
  if (capability) {
    const downloads = await capability;
    if (!downloads) throw new Error("this view of the page cannot save files");
    await downloads.save({ filename: name, data: blob });
    return;
  }
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = name;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
}

export function bvhBlob(clip: BvhClip, toCm: number): Blob {
  return new Blob([writeBvhIn(clip, toCm)], { type: "text/plain" });
}

/** A texture's image as PNG bytes, or null if it cannot be drawn (compressed or raw data textures). */
async function encodeTexture(tex: THREE.Texture): Promise<GlbTexture | null> {
  const img = tex.image as CanvasImageSource & { width?: number; height?: number } | null;
  if (!img || !img.width || !img.height) return null;
  try {
    const canvas = document.createElement("canvas");
    canvas.width = img.width;
    canvas.height = img.height;
    canvas.getContext("2d")!.drawImage(img, 0, 0);
    const blob = await new Promise<Blob | null>((r) => canvas.toBlob(r, "image/png"));
    return blob ? { mimeType: "image/png", bytes: new Uint8Array(await blob.arrayBuffer()) } : null;
  } catch {
    return null;
  }
}

export interface GlbExport {
  name: string;
  clip: BvhClip;
  rig: Rig;
  object: { placed: PlacedObject; name: string; track: ObjectTrack } | null;
}

/** The GLB, and how many of the object's colour textures could not be kept. */
export async function glbBlob(e: GlbExport): Promise<{ blob: Blob; texturesLost: number }> {
  let object;
  let texturesLost = 0;
  if (e.object) {
    const { placed, track } = e.object;
    const textures = new Map<THREE.Texture, GlbTexture>();
    for (const tex of colorTextures(placed.loaded.content)) {
      const t = await encodeTexture(tex);
      if (t) textures.set(tex, t);
      else texturesLost++;
    }
    placed.outer.updateMatrixWorld(true);
    const frame = placed.outer.matrixWorld.clone().invert();
    object = { name: e.object.name, mesh: glbMeshFrom(placed.loaded.content, frame, textures), pos: track.pos, rot: track.rot };
  }
  const bytes = writeGlb({ name: e.name, clip: e.clip, rig: e.rig, object });
  return { blob: new Blob([bytes as BlobPart], { type: "model/gltf-binary" }), texturesLost };
}
