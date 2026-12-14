/**
 * GLB (binary glTF 2.0) export: the actor as a skinned figure on its BVH
 * skeleton, and the object as a mesh, both animated over the whole motion.
 *
 * - Metres, Y up (glTF's own units and axes). The motion is in cm.
 * - The skeleton is the BVH's: one node per joint (named as in the file) at
 *   its OFFSET, plus "<joint>_end" nodes for the End Sites, so the bones have
 *   tips in tools like Blender. The rest pose is the BVH's (every rotation 0).
 * - The figure is what the 3D view draws (capsules, joint balls, a head), each
 *   part bound rigidly to the joint that moves it, with one material per side.
 * - One animation, sampled at every frame of the motion (LINEAR): a rotation
 *   track per rotating joint, a translation track per joint with position
 *   channels (the root), and the object's translation and rotation.
 *
 * Written by hand rather than with three's GLTFExporter, so it runs in Node
 * (the tests read back what it writes) and the file layout is exactly this.
 */
import { boneSegments, headBall, jointRadii, SIDE_COLORS } from "./actorShape";
import type { BvhClip } from "./bvh";
import { localRotations } from "./cleanup";
import type { Vec3 } from "./math";
import type { Rig, Side } from "./rig";

const CM = 0.01;

export interface GlbTexture {
  mimeType: string;
  bytes: Uint8Array;
}

export interface GlbMaterial {
  name: string;
  /** Linear RGBA. */
  color: [number, number, number, number];
  metallic: number;
  roughness: number;
  texture?: GlbTexture;
  doubleSided?: boolean;
}

export interface GlbPrimitive {
  /** Metres. */
  positions: Float32Array;
  normals: Float32Array;
  uvs?: Float32Array;
  colors?: { data: Float32Array; size: 3 | 4 };
  indices: Uint32Array;
  material: number;
}

export interface GlbMesh {
  primitives: GlbPrimitive[];
  materials: GlbMaterial[];
}

export interface GlbScene {
  /** Names the animation and the actor. */
  name: string;
  /** In cm. */
  clip: BvhClip;
  rig: Rig;
  object?: {
    name: string;
    /** In the object's own frame (bottom centre at the origin), metres. */
    mesh: GlbMesh;
    /** Per frame: position (cm) and rotation quaternion [x, y, z, w]. */
    pos: Float64Array;
    rot: Float64Array;
  };
}

// ---------- shapes ----------

interface Part {
  positions: number[];
  normals: number[];
  joints: number[];
  indices: number[];
}

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a: Vec3): Vec3 => {
  const l = Math.hypot(a[0], a[1], a[2]) || 1;
  return [a[0] / l, a[1] / l, a[2] / l];
};

/** An open tube from a to b (both cm), bound to `joint`. */
function addTube(p: Part, a: Vec3, b: Vec3, r: number, joint: number, sides = 12) {
  const d = norm(sub(b, a));
  const u = norm(cross(Math.abs(d[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0], d));
  const v = cross(d, u);
  const first = p.positions.length / 3;
  for (const end of [a, b]) {
    for (let k = 0; k <= sides; k++) {
      const t = (2 * Math.PI * k) / sides, c = Math.cos(t), s = Math.sin(t);
      const n: Vec3 = [c * u[0] + s * v[0], c * u[1] + s * v[1], c * u[2] + s * v[2]];
      p.positions.push((end[0] + r * n[0]) * CM, (end[1] + r * n[1]) * CM, (end[2] + r * n[2]) * CM);
      p.normals.push(...n);
      p.joints.push(joint);
    }
  }
  for (let k = 0; k < sides; k++) {
    const a0 = first + k, a1 = a0 + 1, b0 = a0 + sides + 1, b1 = b0 + 1;
    p.indices.push(a0, a1, b1, a0, b1, b0);
  }
}

/** A ball at c (cm), bound to `joint`. */
function addBall(p: Part, c: Vec3, r: number, joint: number, rings = 8, segs = 12) {
  const first = p.positions.length / 3;
  for (let i = 0; i <= rings; i++) {
    const phi = (Math.PI * i) / rings;
    for (let j = 0; j <= segs; j++) {
      const th = (2 * Math.PI * j) / segs;
      const n: Vec3 = [Math.sin(phi) * Math.cos(th), Math.cos(phi), Math.sin(phi) * Math.sin(th)];
      p.positions.push((c[0] + r * n[0]) * CM, (c[1] + r * n[1]) * CM, (c[2] + r * n[2]) * CM);
      p.normals.push(...n);
      p.joints.push(joint);
    }
  }
  for (let i = 0; i < rings; i++) {
    for (let j = 0; j < segs; j++) {
      const a = first + i * (segs + 1) + j, b = a + segs + 1;
      if (i > 0) p.indices.push(a, a + 1, b); // no zero-area faces at the poles
      if (i < rings - 1) p.indices.push(b, a + 1, b + 1);
    }
  }
}

/** Joint positions in the rest pose (every rotation 0), cm; End Sites in `end`. */
export function restPositions(clip: BvhClip): { pos: Vec3[]; end: (Vec3 | null)[] } {
  const pos: Vec3[] = [], end: (Vec3 | null)[] = [];
  clip.joints.forEach((jt, j) => {
    const p = jt.parent >= 0 ? pos[jt.parent] : ([0, 0, 0] as Vec3);
    pos[j] = [p[0] + jt.offset[0], p[1] + jt.offset[1], p[2] + jt.offset[2]];
    end[j] = jt.endSite ? [pos[j][0] + jt.endSite[0], pos[j][1] + jt.endSite[1], pos[j][2] + jt.endSite[2]] : null;
  });
  return { pos, end };
}

/** The actor's figure in the rest pose, one part per side. */
export function actorParts(clip: BvhClip, rig: Rig): Partial<Record<Side, Part>> {
  const rest = restPositions(clip);
  const at = (r: { joint: number; end: boolean }) => (r.end ? rest.end[r.joint]! : rest.pos[r.joint]);
  const parts: Partial<Record<Side, Part>> = {};
  const part = (s: Side) => (parts[s] ??= { positions: [], normals: [], joints: [], indices: [] });
  const segments = boneSegments(clip, rig);
  for (const s of segments) addTube(part(s.side), at(s.from), at(s.to), s.radius, s.from.joint);
  jointRadii(clip, segments).forEach((r, j) => { if (r > 0) addBall(part(rig.side[j]), rest.pos[j], r, j); });
  if (rig.head >= 0 && rest.end[rig.head]) {
    const a = rest.pos[rig.head], b = rest.end[rig.head]!;
    const ball = headBall(Math.hypot(...sub(b, a)));
    addBall(part("center"), [a[0] + (b[0] - a[0]) * ball.along, a[1] + (b[1] - a[1]) * ball.along, a[2] + (b[2] - a[2]) * ball.along], ball.radius, rig.head);
  }
  return parts;
}

/** "#rrggbb" (sRGB) to linear RGBA. */
function linearColor(hex: string): [number, number, number, number] {
  const c = (i: number) => {
    const v = parseInt(hex.slice(1 + 2 * i, 3 + 2 * i), 16) / 255;
    return v <= 0.04045 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4;
  };
  return [c(0), c(1), c(2), 1];
}

// ---------- the file ----------

const FLOAT = 5126, UINT = 5125, USHORT = 5123;
const ARRAY_BUFFER = 34962, ELEMENT_ARRAY_BUFFER = 34963;
type AccessorType = "SCALAR" | "VEC2" | "VEC3" | "VEC4" | "MAT4";
const SIZE: Record<AccessorType, number> = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4, MAT4: 16 };

/* eslint-disable @typescript-eslint/no-explicit-any */
class Writer {
  json: any = {
    asset: { version: "2.0", generator: "mocap-variation" },
    scene: 0, scenes: [], nodes: [], meshes: [], materials: [], skins: [], animations: [],
    accessors: [], bufferViews: [], buffers: [], images: [], textures: [], samplers: [],
  };
  private chunks: Uint8Array[] = [];
  private length = 0;

  view(bytes: Uint8Array, target?: number): number {
    const pad = (4 - (this.length % 4)) % 4;
    if (pad) { this.chunks.push(new Uint8Array(pad)); this.length += pad; }
    const v: any = { buffer: 0, byteOffset: this.length, byteLength: bytes.byteLength };
    if (target) v.target = target;
    this.chunks.push(bytes);
    this.length += bytes.byteLength;
    return this.json.bufferViews.push(v) - 1;
  }

  accessor(data: Float32Array | Uint32Array | Uint16Array, type: AccessorType, target?: number, bounds = false): number {
    const componentType = data instanceof Float32Array ? FLOAT : data instanceof Uint32Array ? UINT : USHORT;
    const n = SIZE[type];
    const a: any = {
      bufferView: this.view(new Uint8Array(data.buffer, data.byteOffset, data.byteLength), target),
      componentType, count: data.length / n, type,
    };
    if (bounds) {
      const min = new Array(n).fill(Infinity), max = new Array(n).fill(-Infinity);
      for (let i = 0; i < data.length; i++) {
        const k = i % n;
        if (data[i] < min[k]) min[k] = data[i];
        if (data[i] > max[k]) max[k] = data[i];
      }
      a.min = min.map(Math.fround);
      a.max = max.map(Math.fround);
    }
    return this.json.accessors.push(a) - 1;
  }

  material(m: GlbMaterial): number {
    const pbr: any = { baseColorFactor: m.color, metallicFactor: m.metallic, roughnessFactor: m.roughness };
    if (m.texture) {
      if (!this.json.samplers.length) this.json.samplers.push({ magFilter: 9729, minFilter: 9987, wrapS: 10497, wrapT: 10497 });
      const image = this.json.images.push({ bufferView: this.view(m.texture.bytes), mimeType: m.texture.mimeType }) - 1;
      pbr.baseColorTexture = { index: this.json.textures.push({ source: image, sampler: 0 }) - 1 };
    }
    const out: any = { name: m.name, pbrMetallicRoughness: pbr };
    if (m.color[3] < 1) out.alphaMode = "BLEND";
    if (m.doubleSided) out.doubleSided = true;
    return this.json.materials.push(out) - 1;
  }

  glb(): Uint8Array {
    const json = this.json;
    json.buffers.push({ byteLength: this.length });
    for (const k of Object.keys(json)) if (Array.isArray(json[k]) && json[k].length === 0) delete json[k];
    const text = new TextEncoder().encode(JSON.stringify(json));
    const jsonLen = Math.ceil(text.length / 4) * 4, binLen = Math.ceil(this.length / 4) * 4;
    const out = new Uint8Array(12 + 8 + jsonLen + 8 + binLen);
    const dv = new DataView(out.buffer);
    dv.setUint32(0, 0x46546c67, true); // "glTF"
    dv.setUint32(4, 2, true);
    dv.setUint32(8, out.length, true);
    dv.setUint32(12, jsonLen, true);
    dv.setUint32(16, 0x4e4f534a, true); // "JSON"
    out.set(text, 20);
    out.fill(0x20, 20 + text.length, 20 + jsonLen);
    dv.setUint32(20 + jsonLen, binLen, true);
    dv.setUint32(24 + jsonLen, 0x004e4942, true); // "BIN"
    let o = 28 + jsonLen;
    for (const c of this.chunks) { out.set(c, o); o += c.byteLength; }
    return out;
  }
}

/** Quaternions with signs aligned frame to frame, so LINEAR playback never turns the long way. */
function continuous(q: Float64Array): Float32Array {
  const out = new Float32Array(q.length);
  let s = 1;
  for (let i = 0; i < q.length; i += 4) {
    if (i > 0 && q[i] * q[i - 4] + q[i + 1] * q[i - 3] + q[i + 2] * q[i - 2] + q[i + 3] * q[i - 1] < 0) s = -s;
    for (let k = 0; k < 4; k++) out[i + k] = s * q[i + k];
  }
  return out;
}

export function writeGlb(scene: GlbScene): Uint8Array {
  const { clip, rig } = scene;
  const w = new Writer();
  const J = clip.joints.length, n = clip.frameCount;
  const nodes = w.json.nodes as any[];

  // The skeleton: BVH joints first (node i = joint i), then End Sites.
  const rest = restPositions(clip);
  clip.joints.forEach((jt) => nodes.push({ name: jt.name, translation: jt.offset.map((v) => v * CM) }));
  const skinJoints: number[] = clip.joints.map((_, j) => j);
  const ends: number[] = [];
  clip.joints.forEach((jt, j) => {
    if (!jt.endSite) return;
    ends[j] = nodes.push({ name: `${jt.name}_end`, translation: jt.endSite.map((v) => v * CM) }) - 1;
    skinJoints.push(ends[j]);
  });
  clip.joints.forEach((jt, j) => {
    const children = [...jt.children, ...(ends[j] !== undefined ? [ends[j]] : [])];
    if (children.length) nodes[j].children = children;
  });

  // The figure, bound to the skeleton.
  const ibm = new Float32Array(skinJoints.length * 16);
  skinJoints.forEach((node, i) => {
    const p = node < J ? rest.pos[node] : rest.end[clip.joints.findIndex((_, j) => ends[j] === node)]!;
    ibm.set([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, -p[0] * CM, -p[1] * CM, -p[2] * CM, 1], i * 16);
  });
  const skin = w.json.skins.push({ name: `${scene.name} skeleton`, joints: skinJoints, skeleton: 0, inverseBindMatrices: w.accessor(ibm, "MAT4") }) - 1;
  const primitives: any[] = [];
  const parts = actorParts(clip, rig);
  for (const side of ["center", "left", "right"] as Side[]) {
    const p = parts[side];
    if (!p) continue;
    const count = p.positions.length / 3;
    const joints = new Uint16Array(count * 4), weights = new Float32Array(count * 4);
    p.joints.forEach((j, i) => { joints[i * 4] = j; weights[i * 4] = 1; });
    primitives.push({
      attributes: {
        POSITION: w.accessor(new Float32Array(p.positions), "VEC3", ARRAY_BUFFER, true),
        NORMAL: w.accessor(new Float32Array(p.normals), "VEC3", ARRAY_BUFFER),
        JOINTS_0: w.accessor(joints, "VEC4", ARRAY_BUFFER),
        WEIGHTS_0: w.accessor(weights, "VEC4", ARRAY_BUFFER),
      },
      indices: w.accessor(new Uint32Array(p.indices), "SCALAR", ELEMENT_ARRAY_BUFFER),
      material: w.material({ name: `actor ${side}`, color: linearColor(SIDE_COLORS[side]), metallic: 0, roughness: 0.55 }),
    });
  }
  const figure = w.json.meshes.push({ name: `${scene.name} figure`, primitives }) - 1;
  const figureNode = nodes.push({ name: `${scene.name} figure`, mesh: figure, skin }) - 1;
  const actor = nodes.push({ name: scene.name, children: [0, figureNode] }) - 1;
  const top = [actor];

  // The animation.
  const times = new Float32Array(n);
  for (let f = 0; f < n; f++) times[f] = f * clip.frameTime;
  const input = w.accessor(times, "SCALAR", undefined, true);
  const samplers: any[] = [], channels: any[] = [];
  const track = (node: number, path: "translation" | "rotation", values: Float32Array) => {
    const sampler = samplers.push({ input, output: w.accessor(values, path === "rotation" ? "VEC4" : "VEC3"), interpolation: "LINEAR" }) - 1;
    channels.push({ sampler, target: { node, path } });
  };
  clip.joints.forEach((jt, j) => {
    if (jt.channelCodes.some((c) => c >= 3)) track(j, "rotation", continuous(localRotations(clip, j)));
    if (jt.channelCodes.some((c) => c < 3)) {
      const t = new Float32Array(n * 3);
      for (let f = 0; f < n; f++) {
        const p = [...jt.offset];
        jt.channelCodes.forEach((c, k) => { if (c < 3) p[c] += clip.data[f * clip.channelCount + jt.channelOffset + k]; });
        t.set(p.map((v) => v * CM), f * 3);
      }
      track(j, "translation", t);
    }
  });

  // The object.
  const ob = scene.object;
  if (ob) {
    const objPrims = ob.mesh.primitives.map((p) => {
      const attributes: any = {
        POSITION: w.accessor(p.positions, "VEC3", ARRAY_BUFFER, true),
        NORMAL: w.accessor(p.normals, "VEC3", ARRAY_BUFFER),
      };
      if (p.uvs) attributes.TEXCOORD_0 = w.accessor(p.uvs, "VEC2", ARRAY_BUFFER);
      if (p.colors) attributes.COLOR_0 = w.accessor(p.colors.data, p.colors.size === 4 ? "VEC4" : "VEC3", ARRAY_BUFFER);
      return { attributes, indices: w.accessor(p.indices, "SCALAR", ELEMENT_ARRAY_BUFFER), material: p.material };
    });
    const base = w.json.materials.length;
    ob.mesh.materials.forEach((m) => w.material(m));
    for (const p of objPrims) p.material += base;
    const mesh = objPrims.length ? w.json.meshes.push({ name: ob.name, primitives: objPrims }) - 1 : undefined;
    const node = nodes.push({
      name: ob.name, ...(mesh !== undefined ? { mesh } : {}),
      translation: [ob.pos[0] * CM, ob.pos[1] * CM, ob.pos[2] * CM],
      rotation: [ob.rot[0], ob.rot[1], ob.rot[2], ob.rot[3]],
    }) - 1;
    top.push(node);
    const t = new Float32Array(n * 3);
    for (let i = 0; i < n * 3; i++) t[i] = ob.pos[i] * CM;
    track(node, "translation", t);
    track(node, "rotation", continuous(ob.rot.subarray(0, n * 4)));
  }

  w.json.animations.push({ name: scene.name, samplers, channels });
  w.json.scenes.push({ name: scene.name, nodes: top });
  return w.glb();
}

// ---------- reading back (tests, checks) ----------

export interface Gltf {
  json: any;
  bin: Uint8Array;
}

export function readGlb(bytes: Uint8Array): Gltf {
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (dv.getUint32(0, true) !== 0x46546c67) throw new Error("Not a GLB file");
  if (dv.getUint32(4, true) !== 2) throw new Error("Not glTF 2.0");
  const jsonLen = dv.getUint32(12, true);
  if (dv.getUint32(16, true) !== 0x4e4f534a) throw new Error("No JSON chunk");
  const json = JSON.parse(new TextDecoder().decode(bytes.subarray(20, 20 + jsonLen)));
  const binLen = dv.getUint32(20 + jsonLen, true);
  return { json, bin: bytes.subarray(28 + jsonLen, 28 + jsonLen + binLen) };
}

/** An accessor's values (tightly packed, as written above). */
export function accessorData(g: Gltf, index: number): Float32Array | Uint32Array | Uint16Array {
  const a = g.json.accessors[index], v = g.json.bufferViews[a.bufferView];
  const n = a.count * SIZE[a.type as AccessorType];
  const start = g.bin.byteOffset + v.byteOffset + (a.byteOffset ?? 0);
  const buf = g.bin.buffer.slice(start, start + v.byteLength);
  return a.componentType === FLOAT ? new Float32Array(buf, 0, n) : a.componentType === UINT ? new Uint32Array(buf, 0, n) : new Uint16Array(buf, 0, n);
}
