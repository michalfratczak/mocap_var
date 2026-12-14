/**
 * BVH reading and writing. The clip keeps the file's exact joint layout and
 * channel order, so a clip can be written back without loss.
 *
 * Conventions (the common ones, and what asfamc2bvh.py writes):
 * - A joint's local rotation is the product of its rotation channels in the
 *   order listed: "Zrotation Yrotation Xrotation" means R = Rz * Ry * Rx.
 * - A joint's local translation is its OFFSET plus any position channels.
 */
import type { Vec3 } from "./math";

export type ChannelName =
  | "Xposition" | "Yposition" | "Zposition"
  | "Xrotation" | "Yrotation" | "Zrotation";

const CHANNEL_CODES: Record<ChannelName, number> = {
  Xposition: 0, Yposition: 1, Zposition: 2,
  Xrotation: 3, Yrotation: 4, Zrotation: 5,
};

export interface BvhJoint {
  name: string;
  /** Index of the parent joint, -1 for the root. Parents always come before children. */
  parent: number;
  children: number[];
  offset: Vec3;
  channels: ChannelName[];
  /** Channel codes: 0-2 position X/Y/Z, 3-5 rotation X/Y/Z. Same order as `channels`. */
  channelCodes: number[];
  /** Index of this joint's first channel within a frame's row. */
  channelOffset: number;
  /** End Site offset for leaf joints, otherwise null. */
  endSite: Vec3 | null;
}

export interface BvhClip {
  joints: BvhJoint[];
  frameCount: number;
  /** Seconds per frame. */
  frameTime: number;
  channelCount: number;
  /** frameCount * channelCount values, one row per frame. */
  data: Float64Array;
}

export class BvhParseError extends Error {}

export function parseBvh(text: string): BvhClip {
  const tok = text.split(/\s+/).filter((t) => t.length > 0);
  let i = 0;
  const next = (what: string): string => {
    if (i >= tok.length) throw new BvhParseError(`Unexpected end of file, expected ${what}`);
    return tok[i++];
  };
  const num = (what: string): number => {
    const t = next(what);
    const v = Number(t);
    if (!Number.isFinite(v)) throw new BvhParseError(`Expected a number for ${what}, found "${t}"`);
    return v;
  };

  if (next("HIERARCHY").toUpperCase() !== "HIERARCHY") {
    throw new BvhParseError("Not a BVH file: it must start with HIERARCHY");
  }

  const joints: BvhJoint[] = [];
  const stack: number[] = []; // indices of open joints
  let channelCount = 0;
  let sawRoot = false;

  while (i < tok.length && tok[i].toUpperCase() !== "MOTION") {
    const t = next("hierarchy").toUpperCase();
    if (t === "ROOT" || t === "JOINT") {
      if (t === "ROOT") {
        if (sawRoot) throw new BvhParseError("Files with more than one ROOT are not supported");
        sawRoot = true;
      } else if (stack.length === 0) {
        throw new BvhParseError("JOINT found outside the ROOT block");
      }
      const name = next("joint name");
      const parent = stack.length ? stack[stack.length - 1] : -1;
      const index = joints.length;
      joints.push({
        name, parent, children: [], offset: [0, 0, 0],
        channels: [], channelCodes: [], channelOffset: channelCount, endSite: null,
      });
      if (parent >= 0) joints[parent].children.push(index);
      if (next("{") !== "{") throw new BvhParseError(`Expected "{" after ${t} ${name}`);
      stack.push(index);
    } else if (t === "END") {
      next("Site");
      if (stack.length === 0) throw new BvhParseError("End Site outside a joint");
      if (next("{") !== "{") throw new BvhParseError('Expected "{" after End Site');
      if (next("OFFSET").toUpperCase() !== "OFFSET") throw new BvhParseError("Expected OFFSET in End Site");
      const end: Vec3 = [num("End Site offset"), num("End Site offset"), num("End Site offset")];
      if (next("}") !== "}") throw new BvhParseError('Expected "}" after End Site offset');
      const owner = joints[stack[stack.length - 1]];
      if (!owner.endSite) owner.endSite = end;
    } else if (t === "OFFSET") {
      if (stack.length === 0) throw new BvhParseError("OFFSET outside a joint");
      joints[stack[stack.length - 1]].offset = [num("OFFSET"), num("OFFSET"), num("OFFSET")];
    } else if (t === "CHANNELS") {
      if (stack.length === 0) throw new BvhParseError("CHANNELS outside a joint");
      const j = joints[stack[stack.length - 1]];
      const n = num("channel count");
      j.channelOffset = channelCount;
      for (let k = 0; k < n; k++) {
        const raw = next("channel name");
        const name = normalizeChannel(raw);
        if (!name) throw new BvhParseError(`Unknown channel "${raw}" on joint ${j.name}`);
        j.channels.push(name);
        j.channelCodes.push(CHANNEL_CODES[name]);
      }
      channelCount += n;
    } else if (t === "}") {
      if (stack.length === 0) throw new BvhParseError('Unbalanced "}" in hierarchy');
      stack.pop();
    } else {
      throw new BvhParseError(`Unexpected "${tok[i - 1]}" in hierarchy`);
    }
  }
  if (!sawRoot) throw new BvhParseError("No ROOT joint found");
  if (stack.length !== 0) throw new BvhParseError("Hierarchy has unclosed braces");

  next("MOTION");
  if (next("Frames:").toUpperCase() !== "FRAMES:") throw new BvhParseError('Expected "Frames:"');
  const declaredFrames = num("frame count");
  if (next("Frame").toUpperCase() !== "FRAME" || next("Time:").toUpperCase() !== "TIME:") {
    throw new BvhParseError('Expected "Frame Time:"');
  }
  const frameTime = num("frame time");
  if (!(frameTime > 0)) throw new BvhParseError("Frame Time must be positive");

  const available = tok.length - i;
  const frameCount = channelCount > 0 ? Math.min(declaredFrames, Math.floor(available / channelCount)) : 0;
  if (frameCount < 1) throw new BvhParseError("The file has no complete frames of motion data");
  const data = new Float64Array(frameCount * channelCount);
  for (let k = 0; k < data.length; k++) {
    const v = Number(tok[i + k]);
    if (!Number.isFinite(v)) {
      throw new BvhParseError(`Bad number "${tok[i + k]}" in frame ${Math.floor(k / channelCount) + 1}`);
    }
    data[k] = v;
  }
  return { joints, frameCount, frameTime, channelCount, data };
}

function normalizeChannel(raw: string): ChannelName | null {
  const m = /^([xyz])(position|rotation)$/i.exec(raw);
  if (!m) return null;
  return (m[1].toUpperCase() + m[2].toLowerCase()) as ChannelName;
}

export function writeBvh(clip: BvhClip, digits = 6): string {
  const f = (v: number) => {
    const s = v.toFixed(digits);
    return /^-0\.?0*$/.test(s) ? s.slice(1) : s; // no "-0.000000"
  };
  const lines: string[] = ["HIERARCHY"];
  const writeJoint = (j: number, depth: number) => {
    const jt = clip.joints[j];
    const t = "\t".repeat(depth);
    lines.push(`${t}${jt.parent < 0 ? "ROOT" : "JOINT"} ${jt.name}`);
    lines.push(`${t}{`);
    lines.push(`${t}\tOFFSET ${jt.offset.map(f).join(" ")}`);
    lines.push(`${t}\tCHANNELS ${jt.channels.length}${jt.channels.length ? " " + jt.channels.join(" ") : ""}`);
    for (const c of jt.children) writeJoint(c, depth + 1);
    if (jt.endSite) {
      lines.push(`${t}\tEnd Site`, `${t}\t{`, `${t}\t\tOFFSET ${jt.endSite.map(f).join(" ")}`, `${t}\t}`);
    }
    lines.push(`${t}}`);
  };
  writeJoint(0, 0);
  lines.push("MOTION", `Frames: ${clip.frameCount}`, `Frame Time: ${clip.frameTime.toFixed(7)}`);
  const row: string[] = new Array(clip.channelCount);
  for (let fr = 0; fr < clip.frameCount; fr++) {
    const base = fr * clip.channelCount;
    for (let c = 0; c < clip.channelCount; c++) row[c] = f(clip.data[base + c]);
    lines.push(row.join(" "));
  }
  return lines.join("\n") + "\n";
}

/**
 * A motion held in cm, written as BVH in the units of the file it came from
 * (`toCm`: how many cm one file unit is), with the same skeleton, joint
 * names and channel order, so it opens wherever that file did.
 */
export function writeBvhIn(clip: BvhClip, toCm: number, digits = 6): string {
  return writeBvh(toCm === 1 ? clip : scaleClip(clip, 1 / toCm), digits);
}

/** A copy of the clip with all lengths (offsets, end sites, position channels) multiplied by `factor`. */
export function scaleClip(clip: BvhClip, factor: number): BvhClip {
  const joints = clip.joints.map((j) => ({
    ...j,
    children: [...j.children],
    channels: [...j.channels],
    channelCodes: [...j.channelCodes],
    offset: j.offset.map((v) => v * factor) as Vec3,
    endSite: j.endSite ? (j.endSite.map((v) => v * factor) as Vec3) : null,
  }));
  const data = new Float64Array(clip.data);
  if (factor !== 1) {
    for (const j of clip.joints) {
      j.channelCodes.forEach((code, k) => {
        if (code > 2) return;
        for (let fr = 0; fr < clip.frameCount; fr++) data[fr * clip.channelCount + j.channelOffset + k] *= factor;
      });
    }
  }
  return { ...clip, joints, data };
}

export function jointIndex(clip: BvhClip, name: string): number {
  return clip.joints.findIndex((j) => j.name === name);
}
