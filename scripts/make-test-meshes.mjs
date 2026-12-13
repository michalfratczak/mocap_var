// Writes small box meshes with known sizes, units and up axes, one per format,
// for checking uploads. Run: node scripts/make-test-meshes.mjs
// Each box is off-centre on purpose, to check that the app centres it.
import { mkdirSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";

const out = fileURLToPath(new URL("../test/fixtures/meshes/", import.meta.url));
mkdirSync(out, { recursive: true });

/** Quads of an axis-aligned box [sx, sy, sz] with its min corner at `o`, wound counter-clockwise from outside. */
function boxQuads([sx, sy, sz], o) {
  const p = (x, y, z) => [o[0] + x * sx, o[1] + y * sy, o[2] + z * sz];
  return [
    { n: [1, 0, 0], v: [p(1, 0, 0), p(1, 1, 0), p(1, 1, 1), p(1, 0, 1)] },
    { n: [-1, 0, 0], v: [p(0, 0, 0), p(0, 0, 1), p(0, 1, 1), p(0, 1, 0)] },
    { n: [0, 1, 0], v: [p(0, 1, 0), p(0, 1, 1), p(1, 1, 1), p(1, 1, 0)] },
    { n: [0, -1, 0], v: [p(0, 0, 0), p(1, 0, 0), p(1, 0, 1), p(0, 0, 1)] },
    { n: [0, 0, 1], v: [p(0, 0, 1), p(1, 0, 1), p(1, 1, 1), p(0, 1, 1)] },
    { n: [0, 0, -1], v: [p(0, 0, 0), p(0, 1, 0), p(1, 1, 0), p(1, 0, 0)] },
  ];
}
const tris = (quads) => quads.flatMap((q) => [[q.v[0], q.v[1], q.v[2], q.n], [q.v[0], q.v[2], q.v[3], q.n]]);

// OBJ in cm, Y up: 40 wide, 25 tall, 30 deep.
{
  const q = boxQuads([40, 25, 30], [12, 3, -7]);
  const lines = ["# test box 40 x 25 x 30 cm, Y up"];
  q.forEach((f) => f.v.forEach((v) => lines.push(`v ${v.join(" ")}`)));
  q.forEach((_, i) => lines.push(`f ${[1, 2, 3, 4].map((k) => i * 4 + k).join(" ")}`));
  writeFileSync(out + "box_40x25x30cm.obj", lines.join("\n") + "\n");
}

// ASCII STL in mm, Z up: 300 wide (X), 200 deep (Y), 250 tall (Z) -> 30 x 25 x 20 cm.
{
  const lines = ["solid box"];
  for (const [a, b, c, n] of tris(boxQuads([300, 200, 250], [40, -60, 15]))) {
    lines.push(`  facet normal ${n.join(" ")}`, "    outer loop");
    for (const v of [a, b, c]) lines.push(`      vertex ${v.join(" ")}`);
    lines.push("    endloop", "  endfacet");
  }
  lines.push("endsolid box");
  writeFileSync(out + "box_300x200x250mm_zup.stl", lines.join("\n") + "\n");
}

// ASCII PLY in m, Y up: 0.20 x 0.35 x 0.15.
{
  const q = boxQuads([0.2, 0.35, 0.15], [0.05, 0.02, 0.1]);
  const verts = q.flatMap((f) => f.v);
  const lines = ["ply", "format ascii 1.0", `element vertex ${verts.length}`, "property float x", "property float y",
    "property float z", `element face ${q.length}`, "property list uchar int vertex_indices", "end_header"];
  verts.forEach((v) => lines.push(v.join(" ")));
  q.forEach((_, i) => lines.push(`4 ${i * 4} ${i * 4 + 1} ${i * 4 + 2} ${i * 4 + 3}`));
  writeFileSync(out + "box_20x35x15cm_in_m.ply", lines.join("\n") + "\n");
}

// GLB in m, Y up: 0.5 x 0.3 x 0.4.
{
  const q = boxQuads([0.5, 0.3, 0.4], [-0.1, 0, 0.2]);
  const pos = new Float32Array(q.flatMap((f) => f.v.flat()));
  const nor = new Float32Array(q.flatMap((f) => [f.n, f.n, f.n, f.n].flat()));
  const idx = new Uint16Array(q.flatMap((_, i) => [0, 1, 2, 0, 2, 3].map((k) => i * 4 + k)));
  const pad4 = (n) => (n + 3) & ~3;
  const posOff = 0, norOff = pos.byteLength, idxOff = norOff + nor.byteLength;
  const binLen = pad4(idxOff + idx.byteLength);
  const bin = Buffer.alloc(binLen);
  Buffer.from(pos.buffer).copy(bin, posOff);
  Buffer.from(nor.buffer).copy(bin, norOff);
  Buffer.from(idx.buffer).copy(bin, idxOff);
  const min = [0, 1, 2].map((k) => Math.min(...q.flatMap((f) => f.v.map((v) => v[k]))));
  const max = [0, 1, 2].map((k) => Math.max(...q.flatMap((f) => f.v.map((v) => v[k]))));
  const gltf = {
    asset: { version: "2.0", generator: "make-test-meshes" },
    scene: 0, scenes: [{ nodes: [0] }], nodes: [{ mesh: 0, name: "box" }],
    meshes: [{ primitives: [{ attributes: { POSITION: 0, NORMAL: 1 }, indices: 2 }] }],
    accessors: [
      { bufferView: 0, componentType: 5126, count: pos.length / 3, type: "VEC3", min, max },
      { bufferView: 1, componentType: 5126, count: nor.length / 3, type: "VEC3" },
      { bufferView: 2, componentType: 5123, count: idx.length, type: "SCALAR" },
    ],
    bufferViews: [
      { buffer: 0, byteOffset: posOff, byteLength: pos.byteLength, target: 34962 },
      { buffer: 0, byteOffset: norOff, byteLength: nor.byteLength, target: 34962 },
      { buffer: 0, byteOffset: idxOff, byteLength: idx.byteLength, target: 34963 },
    ],
    buffers: [{ byteLength: binLen }],
  };
  let json = Buffer.from(JSON.stringify(gltf));
  json = Buffer.concat([json, Buffer.alloc(pad4(json.length) - json.length, 0x20)]);
  const header = Buffer.alloc(12);
  const total = 12 + 8 + json.length + 8 + bin.length;
  header.writeUInt32LE(0x46546c67, 0);
  header.writeUInt32LE(2, 4);
  header.writeUInt32LE(total, 8);
  const chunk = (type, data) => {
    const h = Buffer.alloc(8);
    h.writeUInt32LE(data.length, 0);
    h.writeUInt32LE(type, 4);
    return Buffer.concat([h, data]);
  };
  writeFileSync(out + "box_50x30x40cm_in_m.glb", Buffer.concat([header, chunk(0x4e4f534a, json), chunk(0x004e4942, bin)]));
}

console.log("wrote test meshes to", out);
