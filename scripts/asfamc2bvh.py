#!/usr/bin/env python3
"""Convert an Acclaim ASF/AMC motion (such as the CMU mocap database) to BVH.

    python asfamc2bvh.py skeleton.asf motion.amc out.bvh [--units cm] [--fps 120]

Pure Python, no dependencies.

The BVH rest pose is the ASF rest pose with every joint frame aligned to the
world axes, so each joint's local rotation is C * M * C^-1, where C is the
bone's ASF "axis" rotation and M the AMC rotation for that frame. Rotation
channels are written as Zrotation Yrotation Xrotation (R = Rz * Ry * Rx), the
same composition as the Acclaim "XYZ" axis order. Y is up, as in the source.
"""
import argparse
import math

I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def rot(axis, deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    if axis == "X":
        return [[1, 0, 0], [0, c, -s], [0, s, c]]
    if axis == "Y":
        return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(a):
    return [list(r) for r in zip(*a)]


def euler(angles, order):
    """angles: {'X': deg, ...}. order 'XYZ' rotates about X first, then Y,
    then Z (fixed axes), giving Rz * Ry * Rx."""
    m = I3
    for ax in order:
        m = mul(rot(ax, angles.get(ax, 0.0)), m)
    return m


def parse_asf(path):
    sk = {
        "length": 1.0, "angle": "deg",
        "root_order": ["TX", "TY", "TZ", "RX", "RY", "RZ"], "root_axis": "XYZ",
        "root_pos": [0.0, 0.0, 0.0], "root_ori": [0.0, 0.0, 0.0],
        "bones": {}, "children": {},
    }
    section, bone = None, None
    with open(path) as f:
        for raw in f:
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            if line.startswith(":"):
                section = line.split()[0][1:].lower()
                continue
            parts = line.split()
            key = parts[0].lower()
            if section == "units":
                if key == "length":
                    sk["length"] = float(parts[1])
                elif key == "angle":
                    sk["angle"] = parts[1].lower()
            elif section == "root":
                if key == "order":
                    sk["root_order"] = [p.upper() for p in parts[1:]]
                elif key == "axis":
                    sk["root_axis"] = parts[1].upper()
                elif key == "position":
                    sk["root_pos"] = [float(x) for x in parts[1:4]]
                elif key == "orientation":
                    sk["root_ori"] = [float(x) for x in parts[1:4]]
            elif section == "bonedata":
                if key == "begin":
                    bone = {"dof": [], "axis": [0.0, 0.0, 0.0], "axis_order": "XYZ"}
                elif key == "end":
                    sk["bones"][bone["name"]] = bone
                    bone = None
                elif bone is not None:
                    if key == "name":
                        bone["name"] = parts[1]
                    elif key == "direction":
                        bone["direction"] = [float(x) for x in parts[1:4]]
                    elif key == "length":
                        bone["length"] = float(parts[1])
                    elif key == "axis":
                        bone["axis"] = [float(x) for x in parts[1:4]]
                        bone["axis_order"] = parts[4].upper() if len(parts) > 4 else "XYZ"
                    elif key == "dof":
                        bone["dof"] = [p.lower() for p in parts[1:]]
            elif section == "hierarchy":
                if key in ("begin", "end"):
                    continue
                sk["children"].setdefault(parts[0], []).extend(parts[1:])
    return sk


def parse_amc(path):
    frames, degrees = [], True
    with open(path) as f:
        for raw in f:
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            if line.startswith(":"):
                if line.upper().startswith(":RADIANS"):
                    degrees = False
                continue
            parts = line.split()
            if len(parts) == 1 and parts[0].isdigit():
                frames.append({})
                continue
            frames[-1][parts[0]] = [float(x) for x in parts[1:]]
    return frames, degrees


def to_zyx(R):
    """Two equivalent (z, y, x) solutions in degrees for R = Rz(z) Ry(y) Rx(x)."""
    sy = max(-1.0, min(1.0, -R[2][0]))
    y = math.asin(sy)
    if abs(sy) < 1.0 - 1e-9:
        z = math.atan2(R[1][0], R[0][0])
        x = math.atan2(R[2][1], R[2][2])
    else:  # gimbal lock: put the whole twist on Z
        x = 0.0
        z = math.atan2(-R[0][1], R[1][1])
    z, y, x = math.degrees(z), math.degrees(y), math.degrees(x)
    return (z, y, x), (z + 180.0, 180.0 - y, x + 180.0)


def closest(solutions, prev):
    """Pick the solution nearest the previous frame, unwrapped by 360s, so
    curves don't jump between +180 and -180."""
    if prev is None:
        return solutions[0]
    best = None
    for s in solutions:
        u = tuple(a + 360.0 * round((p - a) / 360.0) for a, p in zip(s, prev))
        d = sum((a - p) ** 2 for a, p in zip(u, prev))
        if best is None or d < best[0]:
            best = (d, u)
    return best[1]


UNIT_SCALE = {"in": 1.0, "cm": 2.54, "m": 0.0254}


def convert(asf_path, amc_path, out_path, units="cm", fps=120.0):
    sk = parse_asf(asf_path)
    frames, amc_deg = parse_amc(amc_path)
    asf_ang = 1.0 if sk["angle"].startswith("deg") else 180.0 / math.pi
    amc_ang = 1.0 if amc_deg else 180.0 / math.pi
    # ASF lengths are in units of 1/length inches (CMU: length 0.45).
    scale = 1.0 if units == "asf" else UNIT_SCALE[units] / sk["length"]
    bones, children = sk["bones"], sk["children"]

    C, Ct = {}, {}
    for name, b in bones.items():
        C[name] = euler({ax: v * asf_ang for ax, v in zip("XYZ", b["axis"])}, b["axis_order"])
        Ct[name] = transpose(C[name])
    C_root = euler({ax: v * asf_ang for ax, v in zip("XYZ", sk["root_ori"])}, sk["root_axis"])

    order = []  # joints in depth-first order; channels follow it
    lines = ["HIERARCHY"]

    def vec(name):
        b = bones[name]
        return [d * b["length"] * scale for d in b["direction"]]

    def fmt(v):
        return " ".join("%.6f" % x for x in v)

    def write_joint(name, offset, depth):
        t = "\t" * depth
        lines.append("%sJOINT %s" % (t, name))
        lines.append(t + "{")
        lines.append("%s\tOFFSET %s" % (t, fmt(offset)))
        lines.append("%s\tCHANNELS 3 Zrotation Yrotation Xrotation" % t)
        order.append(name)
        kids = children.get(name, [])
        for k in kids:
            write_joint(k, vec(name), depth + 1)
        if not kids:
            lines.append("%s\tEnd Site" % t)
            lines.append("%s\t{" % t)
            lines.append("%s\t\tOFFSET %s" % (t, fmt(vec(name))))
            lines.append("%s\t}" % t)
        lines.append(t + "}")

    lines.append("ROOT root")
    lines.append("{")
    lines.append("\tOFFSET %s" % fmt([p * scale for p in sk["root_pos"]]))
    lines.append("\tCHANNELS 6 Xposition Yposition Zposition Zrotation Yrotation Xrotation")
    for k in children.get("root", []):
        write_joint(k, [0.0, 0.0, 0.0], 1)
    lines.append("}")

    lines.append("MOTION")
    lines.append("Frames: %d" % len(frames))
    lines.append("Frame Time: %.7f" % (1.0 / fps))

    prev = {}
    for fr in frames:
        vals = dict(zip(sk["root_order"], fr.get("root", [])))
        pos = [vals.get(a, 0.0) * scale for a in ("TX", "TY", "TZ")]
        M = euler({a: vals.get("R" + a, 0.0) * amc_ang for a in "XYZ"}, sk["root_axis"])
        R = mul(mul(C_root, M), transpose(C_root))
        zyx = closest(to_zyx(R), prev.get("root"))
        prev["root"] = zyx
        row = pos + list(zyx)
        for name in order:
            b = bones[name]
            angles = {}
            for d, v in zip(b["dof"], fr.get(name, [])):
                if d in ("rx", "ry", "rz"):
                    angles[d[1].upper()] = v * amc_ang
                # translation/length dofs (tx, ty, tz, l) have no BVH equivalent here
            M = euler(angles, b["axis_order"])
            L = mul(mul(C[name], M), Ct[name])
            zyx = closest(to_zyx(L), prev.get(name))
            prev[name] = zyx
            row.extend(zyx)
        lines.append(" ".join("%.6f" % x for x in row))

    with open(out_path, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return len(frames), len(order) + 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("asf")
    ap.add_argument("amc")
    ap.add_argument("out")
    ap.add_argument("--units", choices=["cm", "m", "in", "asf"], default="cm",
                    help="output length unit (default cm; asf keeps the raw ASF units)")
    ap.add_argument("--fps", type=float, default=120.0, help="capture rate (CMU: 120, a few trials 60)")
    a = ap.parse_args()
    n, j = convert(a.asf, a.amc, a.out, a.units, a.fps)
    print("wrote %s: %d frames, %d joints, %s, %g fps" % (a.out, n, j, a.units, a.fps))


if __name__ == "__main__":
    main()
