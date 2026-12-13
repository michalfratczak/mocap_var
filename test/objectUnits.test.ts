import { describe, expect, it } from "vitest";
import { guessObjectUnits, guessUpAxis } from "../src/core/objectUnits";

describe("object unit guess", () => {
  it("trusts glTF metres when the size is plausible", () => {
    expect(guessObjectUnits(0.3, "glb").unit.label).toBe("m");
  });
  it("falls back to size when glTF metres would be absurd", () => {
    // 300 "metres" across is far too big for a carried object; 300 mm is right.
    expect(guessObjectUnits(300, "gltf").unit.label).toBe("mm");
  });
  it("reads STL as millimetres", () => {
    expect(guessObjectUnits(250, "stl").unit.label).toBe("mm");
  });
  it("picks the unit that gives a carry-sized object for OBJ and PLY", () => {
    expect(guessObjectUnits(30, "obj").unit.label).toBe("cm");
    expect(guessObjectUnits(0.4, "ply").unit.label).toBe("m");
    expect(guessObjectUnits(450, "obj").unit.label).toBe("mm");
  });
  it("treats STL as Z-up and the rest as Y-up", () => {
    expect(guessUpAxis("stl")).toBe("Z");
    expect(guessUpAxis("glb")).toBe("Y");
    expect(guessUpAxis("obj")).toBe("Y");
  });
});
