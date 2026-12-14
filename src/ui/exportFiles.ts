/**
 * Saving the result: the motion as BVH, the actor and object as GLB. Files
 * are made in the browser and saved through a download link; nothing is sent
 * anywhere.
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

export function saveFile(name: string, blob: Blob) {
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
