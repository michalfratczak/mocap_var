/** Guessing the length unit and up axis of an uploaded object mesh. */
import { LENGTH_UNITS, type UnitGuess } from "./analysis";

export type MeshFormat = "glb" | "gltf" | "obj" | "stl" | "ply" | "sample";
export type UpAxis = "Y" | "Z" | "X";

export const OBJECT_UNITS: UnitGuess[] = LENGTH_UNITS.filter((u) => u.label !== "CMU ASF units");

const unit = (label: string) => OBJECT_UNITS.find((u) => u.label === label)!;

/** Objects a person carries are roughly 2 cm to 2.5 m across. */
const PLAUSIBLE_CM: [number, number] = [2, 250];

export interface ObjectUnitGuess {
  unit: UnitGuess;
  reason: string;
}

/**
 * Use the format's usual unit when that gives a plausible size (glTF is in
 * metres by specification; STL is usually millimetres). Otherwise pick the
 * unit that brings the largest side closest to 30 cm.
 */
export function guessObjectUnits(maxDim: number, format: MeshFormat): ObjectUnitGuess {
  const plausible = (u: UnitGuess) => maxDim * u.toCm >= PLAUSIBLE_CM[0] && maxDim * u.toCm <= PLAUSIBLE_CM[1];
  const preferred: Partial<Record<MeshFormat, [string, string]>> = {
    glb: ["m", "glTF files are in metres"],
    gltf: ["m", "glTF files are in metres"],
    stl: ["mm", "STL files are usually in millimetres"],
    sample: ["cm", "built-in sample"],
  };
  const pref = preferred[format];
  if (pref && plausible(unit(pref[0]))) return { unit: unit(pref[0]), reason: pref[1] };
  if (!(maxDim > 0)) return { unit: unit("cm"), reason: "empty mesh" };
  let best = OBJECT_UNITS[0], err = Infinity;
  for (const u of OBJECT_UNITS) {
    const e = Math.abs(Math.log((maxDim * u.toCm) / 30));
    if (e < err) { err = e; best = u; }
  }
  return { unit: best, reason: `guessed from size (${formatNumber(maxDim)} file units across)` };
}

/** STL usually comes from CAD tools, which are Z-up; glTF, OBJ and PLY are usually Y-up. */
export function guessUpAxis(format: MeshFormat): UpAxis {
  return format === "stl" ? "Z" : "Y";
}

function formatNumber(v: number): string {
  return v >= 100 ? v.toFixed(0) : v >= 1 ? v.toFixed(1) : v.toPrecision(2);
}
