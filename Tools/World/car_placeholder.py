"""A placeholder body for the hero car, generated from its cited dimensions (Data/Vehicles/*.json).

Not a model of the real car: a lofted low-poly shape with a 911's proportions (long rear overhang, fastback roof,
wide rear haunches), so the car reads as a 911 until Phase 11 brings the real asset. Generated rather than
downloaded, so nothing here carries a third-party licence.

Body frame, metres: +X forward, +Y right, +Z up, X = 0 at mid-wheelbase, Z = 0 on the ground at static ride height.
The pawn places the mesh at the sim's static ground height (Source/DriveSim/Private/Vehicle/DSVehiclePawn.cpp).
"""
from __future__ import annotations

import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "Analysis"))
import validate_vehicle as vv  # noqa: E402

# Side profile: (distance from the front bumper as a share of the length, roof-line height as a share of the height).
# A 992's silhouette: low nose, rising bonnet and wings, steep screen, roof peak over the B-pillar, long fastback.
TOP = [(0.000, 0.40), (0.030, 0.48), (0.110, 0.53), (0.210, 0.56), (0.330, 0.62), (0.380, 0.66), (0.460, 0.90),
       (0.530, 1.00), (0.620, 0.98), (0.730, 0.86), (0.840, 0.73), (0.930, 0.68), (0.975, 0.62), (1.000, 0.45)]
# Plan: half-width as a share of the half-width, wide at the rear haunches.
WIDTH = [(0.000, 0.70), (0.040, 0.88), (0.150, 0.96), (0.260, 0.975), (0.450, 0.93), (0.620, 0.95), (0.760, 1.00),
         (0.900, 0.985), (0.970, 0.92), (1.000, 0.82)]
BELT = 0.58          # beltline (shoulder) height as a share of the height
CLEARANCE = 0.12     # m, underbody above the ground
FRONT_OVERHANG = 0.96  # m, front bumper to front axle (992: about 0.96 of its 2.09 m of overhang)
ARCH_HALF = 0.42     # m, half-length of the opening over each axle
ARCH_TOP = 0.70      # m, the opening's top above the ground
SECTIONS = 72


def lerp_table(table, u):
    for (u0, v0), (u1, v1) in zip(table, table[1:]):
        if u <= u1:
            t = (u - u0) / (u1 - u0) if u1 > u0 else 0.0
            t = t * t * (3.0 - 2.0 * t)  # smooth between the points
            return v0 + (v1 - v0) * t
    return table[-1][1]


def dimensions(vehicle: dict) -> dict:
    d = vehicle["dimensions"]
    return {k: vv.si(d[k]) for k in ("length", "width", "height", "wheelbase")}


def section(dims, s):
    """The right half of the cross-section at s metres behind the front bumper: (y, z) from the bottom centre round to
    the roof centre, always the same number of points so neighbouring sections loft."""
    L, W, H, WB = dims["length"], dims["width"], dims["height"], dims["wheelbase"]
    u = s / L
    top = H * lerp_table(TOP, u)
    w = 0.5 * W * lerp_table(WIDTH, u)
    # Over each axle the underbody rises into a wheel opening.
    bottom = CLEARANCE
    for axle in (FRONT_OVERHANG, FRONT_OVERHANG + WB):
        d = abs(s - axle) / ARCH_HALF
        if d < 1.0:
            bottom = max(bottom, CLEARANCE + (ARCH_TOP - CLEARANCE) * math.cos(0.5 * math.pi * d) ** 0.6)
    belt = min(BELT * H, top - 0.02)
    bottom = min(bottom, belt - 0.05)
    cabin = max(top - belt, 0.0)  # the greenhouse's height here; zero on the bonnet and the tail
    return [
        (0.0, bottom),
        (0.85 * w, bottom),
        (w, bottom + 0.06),
        (w, belt - 0.10),
        (0.97 * w, belt),                       # shoulder
        (0.80 * w, belt + 0.30 * cabin),        # side glass, leaning in (tumblehome)
        (0.66 * w, belt + 0.85 * cabin),
        (0.50 * w, top),                        # roof edge
        (0.0, top),
    ]


GLASS_POINTS = (4, 5, 6)  # faces between these points of a section are glass where the cabin is
SCREENS = ((0.385, 0.465), (0.700, 0.860))  # the windscreen and the rear window: glass across the roof too


def build(dims):
    """Vertices (x, y, z) in the body frame and triangles grouped by material: {'Paint': [...], 'Glass': [...]}."""
    L, WB = dims["length"], dims["wheelbase"]
    x_front = 0.5 * WB + FRONT_OVERHANG  # body x of the front bumper
    rings, ss = [], []
    for k in range(SECTIONS + 1):
        # More sections near the ends, where the shape turns fastest.
        s = L * 0.5 * (1.0 - math.cos(math.pi * k / SECTIONS))
        half = section(dims, s)
        ring = half + [(-y, z) for y, z in reversed(half[1:-1])]  # right half then the mirrored left, a closed loop
        rings.append([(x_front - s, y, z) for y, z in ring])
        ss.append(s)
    n = len(rings[0])
    verts = [v for r in rings for v in r]
    groups = {"Paint": [], "Glass": []}
    half_n = len(section(dims, 0.0))
    for k in range(SECTIONS):
        u = 0.5 * (ss[k] + ss[k + 1]) / L
        in_cabin = 0.39 < u < 0.86
        for j in range(n):
            a, b = k * n + j, k * n + (j + 1) % n
            c, d = a + n, b + n
            # Mirror the index on the left half back to its right-half point to find glass faces.
            jr = j if j < half_n - 1 else n - j - 1
            screen = any(a0 < u < a1 for a0, a1 in SCREENS) and jr >= 5
            glass = in_cabin and (jr in GLASS_POINTS or screen)
            g = groups["Glass" if glass else "Paint"]
            g += [(a, c, b), (b, c, d)]
    # Close the nose and the tail with fans from each ring's centre.
    for k, flip in ((0, False), (SECTIONS, True)):
        cx = rings[k][0][0]
        cz = sum(z for _, _, z in rings[k]) / n
        centre = len(verts)
        verts.append((cx, 0.0, cz))
        for j in range(n):
            a, b = k * n + j, k * n + (j + 1) % n
            groups["Paint"].append((centre, b, a) if flip else (centre, a, b))
    return verts, groups


def write_obj(verts, groups, path):
    """Centimetres with Y negated and the winding reversed: UE's OBJ import mirrors Y (Tools/World/pg_geometry.py)."""
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="ascii", newline="\n") as f:
        f.write("# generated by Tools/World/car_placeholder.py from the hero car's cited dimensions\n")
        for x, y, z in verts:
            f.write(f"v {x * 100:.3f} {-y * 100:.3f} {z * 100:.3f}\n")
        for x, _, z in verts:
            f.write(f"vt {x:.4f} {z:.4f}\n")
        for name, tris in groups.items():
            f.write(f"usemtl {name}\n")  # material groups only: "g" lines would split the import into meshes
            for a, b, c in tris:
                f.write(f"f {a + 1}/{a + 1} {c + 1}/{c + 1} {b + 1}/{b + 1}\n")


def main(vehicle_json, out_obj):
    dims = dimensions(vv.load(vehicle_json))
    verts, groups = build(dims)
    write_obj(verts, groups, out_obj)
    xs, ys, zs = zip(*verts)
    print(f"{out_obj}: {len(verts)} vertices, {sum(len(t) for t in groups.values())} triangles; "
          f"x {min(xs):.3f}..{max(xs):.3f}, y {min(ys):.3f}..{max(ys):.3f}, z {min(zs):.3f}..{max(zs):.3f} m")


if __name__ == "__main__":
    root = pathlib.Path(__file__).resolve().parents[2]
    main(root / "Data/Vehicles/porsche_911_carrera_992_2.json", root / "Saved/Generated/Car/SM_911_Placeholder.obj")
