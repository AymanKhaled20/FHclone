"""Proving-ground surface meshes, generated from Data/ProvingGround/layout.json. Pure Python (stdlib only).

Meshes are built in the map frame (UE convention: +X forward, +Y right, +Z up, metres) and written as OBJ for
the editor importer. UE's OBJ import keeps Z up and centimetres but mirrors Y, so write_obj() negates Y and
reverses the winding to compensate.

Every shaped area (bump lane, kerbs, banked oval, hill, ramp, skidpad halves) is a height field or a polar
grid with skirts down to SKIRT_Z, so its edges read as solid slabs and it overlaps the ground cleanly.
"""
from __future__ import annotations

import json
import math
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[2]
LAYOUT = ROOT / "Data" / "ProvingGround" / "layout.json"
SKIRT_Z = -0.30


def load_layout(path=LAYOUT) -> dict:
    with open(path, encoding="utf-8") as f:
        return json.load(f)


class Mesh:
    def __init__(self):
        self.verts: list[tuple[float, float, float]] = []
        self.tris: list[tuple[int, int, int]] = []

    def append(self, other: "Mesh") -> "Mesh":
        base = len(self.verts)
        self.verts += other.verts
        self.tris += [(a + base, b + base, c + base) for a, b, c in other.tris]
        return self

    def bounds(self):
        xs, ys, zs = zip(*self.verts)
        return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


def _signed_area_xy(verts, tri) -> float:
    (x0, y0, _), (x1, y1, _), (x2, y2, _) = (verts[k] for k in tri)
    return 0.5 * ((x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0))


def grid_surface(nu: int, nv: int, point, skirt_z: float | None = SKIRT_Z) -> Mesh:
    """A (nu x nv) quad grid from point(i, j) -> (x, y, z), plus vertical skirts from its boundary to skirt_z."""
    m = Mesh()
    for i in range(nu):
        for j in range(nv):
            m.verts.append(tuple(point(i, j)))
    idx = lambda i, j: i * nv + j  # noqa: E731
    for i in range(nu - 1):
        for j in range(nv - 1):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            m.tris += [(a, b, c), (a, c, d)]
    # Collision is one-sided: make the surface face up (counter-clockwise seen from +Z) whatever the parametrisation.
    if sum(_signed_area_xy(m.verts, t) for t in m.tris) < 0.0:
        m.tris = [(a, c, b) for a, b, c in m.tris]
    if skirt_z is not None:
        ring = [idx(i, 0) for i in range(nu)] + [idx(nu - 1, j) for j in range(1, nv)] \
            + [idx(i, nv - 1) for i in range(nu - 2, -1, -1)] + [idx(0, j) for j in range(nv - 2, 0, -1)]
        for k in range(len(ring)):
            top0, top1 = ring[k], ring[(k + 1) % len(ring)]
            x0, y0, _ = m.verts[top0]
            x1, y1, _ = m.verts[top1]
            b0, b1 = len(m.verts), len(m.verts) + 1
            m.verts += [(x0, y0, skirt_z), (x1, y1, skirt_z)]
            m.tris += [(top0, b0, b1), (top0, b1, top1)]
    return m


def height_field(xs: list[float], ys: list[float], h, skirt_z: float | None = SKIRT_Z) -> Mesh:
    return grid_surface(len(xs), len(ys), lambda i, j: (xs[i], ys[j], h(xs[i], ys[j])), skirt_z)


def samples(a: float, b: float, step: float) -> list[float]:
    n = max(1, math.ceil((b - a) / step - 1e-9))
    return [a + (b - a) * k / n for k in range(n + 1)]


# ---------------------------------------------------------------- height profiles

def washboard(x: float, x0: float, amplitude: float, wavelength: float) -> float:
    """0..amplitude peak to peak, starting and ending at 0 for whole wavelengths."""
    return amplitude * 0.5 * (1.0 - math.cos(2.0 * math.pi * (x - x0) / wavelength))


def hill_height(x: float, x0: float, grade: float, length: float, plateau: float) -> float:
    rise = grade * length
    u = x - x0
    if u <= 0.0:
        return 0.0
    if u <= length:
        return grade * u
    if u <= length + plateau:
        return rise
    if u <= 2 * length + plateau:
        return rise - grade * (u - length - plateau)
    return 0.0


# ---------------------------------------------------------------- areas

LANE_BASE = 0.10       # bump lane is a 10 cm platform so potholes can dip below its surface
LANE_RAMP = 2.0        # entry/exit ramp length, m


def bump_lane(layout: dict) -> Mesh:
    lane = layout["bump_track"]["lane"]
    (x_start, x_end), yc, w = lane["x"], lane["y"], lane["width"]
    ys_coarse = [yc - w / 2, yc + w / 2]
    ys_fine = samples(yc - w / 2, yc + w / 2, 0.1)
    items = sorted(layout["bump_track"]["items"], key=lambda it: it["x"][0])
    m = Mesh()
    # Entry and exit ramps, then flat lane between the features.
    m.append(height_field([x_start - LANE_RAMP, x_start], ys_coarse, lambda x, y: LANE_BASE * (x - x_start + LANE_RAMP) / LANE_RAMP))
    m.append(height_field([x_end, x_end + LANE_RAMP], ys_coarse, lambda x, y: LANE_BASE * (x_end + LANE_RAMP - x) / LANE_RAMP))
    cursor = x_start
    for it in items:
        a, b = it["x"]
        if a > cursor:
            m.append(height_field(samples(cursor, a, 10.0), ys_coarse, lambda x, y: LANE_BASE))
        m.append(bump_item(it, yc, ys_coarse, ys_fine))
        cursor = b
    if x_end > cursor:
        m.append(height_field(samples(cursor, x_end, 10.0), ys_coarse, lambda x, y: LANE_BASE))
    return m


def bump_item(it: dict, yc: float, ys_coarse, ys_fine) -> Mesh:
    a, b = it["x"]
    kind = it["type"]
    if kind == "washboard":
        amp, wl = it["amplitude"], it["wavelength"]
        return height_field(samples(a, b, wl / 16), ys_coarse, lambda x, y: LANE_BASE + washboard(x, a, amp, wl))
    if kind == "sine_road":
        amp, wl = it["amplitude"], it["wavelength"]
        return height_field(samples(a, b, wl / 40), ys_coarse, lambda x, y: LANE_BASE + washboard(x, a, amp, wl))
    if kind == "potholes":
        depth, r, spacing = it["depth"], it["diameter"] / 2, it["spacing"]
        centres = []
        k = 0
        x = a + spacing / 2
        while x < b:
            centres.append((x, yc + (0.8 if k % 2 else -0.8)))  # alternate left and right wheel tracks
            x += spacing
            k += 1

        def h(x, y):
            for cx, cy in centres:
                d = math.hypot(x - cx, y - cy)
                if d < r:
                    return LANE_BASE - depth * 0.5 * (1 + math.cos(math.pi * d / r))  # smooth bowl
            return LANE_BASE
        return height_field(samples(a, b, 0.1), ys_fine, h)
    if kind == "step":
        hgt = it["height"]
        xs = [a, a, b, b]  # vertical faces at both ends
        hs = [LANE_BASE, LANE_BASE + hgt, LANE_BASE + hgt, LANE_BASE]
        return grid_surface(4, 2, lambda i, j: (xs[i], ys_coarse[j], hs[i]))
    raise ValueError(f"unknown bump item {kind!r}")


def kerb(it: dict) -> Mesh:
    (a, b), yc, w, hgt = it["x"], it["y"], it["width"], it["height"]
    y0, y1 = yc - w / 2, yc + w / 2
    kind = it["type"]
    if kind == "sawtooth":
        pitch = it["pitch"]
        # Rises across the width; each tooth ramps up along x and drops back.
        xs, hs = [], []
        x = a
        while x < b - 1e-9:
            xs += [x, min(x + pitch, b) - 1e-3]
            hs += [0.3, 1.0]
            x += pitch
        ys = samples(y0, y1, w / 4)
        return grid_surface(len(xs), len(ys), lambda i, j: (xs[i], ys[j], hgt * hs[i] * (ys[j] - y0) / w))
    if kind == "flat":
        ys = [y0, y0 + 0.15, y1 - 0.15, y1]
        hs = [0.0, hgt, hgt, 0.0]
        return grid_surface(2, 4, lambda i, j: ((a, b)[i], ys[j], hs[j]))
    if kind == "rumble":
        pitch = it["pitch"]
        xs, hs = [], []
        x = a
        while x < b - 1e-9:
            mid = min(x + pitch / 2, b)
            xs += [x, x, mid, mid]
            hs += [0.0, hgt, hgt, 0.0]
            x += pitch
        return grid_surface(len(xs), 2, lambda i, j: (xs[i], (y0, y1)[j], hs[i]))
    raise ValueError(f"unknown kerb {kind!r}")


def banked_ring(cx, cy, radius, width, bank_deg, segments) -> Mesh:
    """Annulus centred on the path radius, inner edge at z = 0, rising outward at bank_deg."""
    rs = samples(radius - width / 2, radius + width / 2, width / 4)
    t = math.tan(math.radians(bank_deg))
    r_in = rs[0]
    angles = [2 * math.pi * k / segments for k in range(segments + 1)]
    return grid_surface(len(angles), len(rs), lambda i, j: (
        cx + rs[j] * math.cos(angles[i]), cy + rs[j] * math.sin(angles[i]), (rs[j] - r_in) * t))


def disc_half(cx, cy, radius, positive_y: bool, z=0.0, segments=96) -> Mesh:
    """Half disc on the +Y or -Y side of the centre, as a polar grid."""
    start = 0.0 if positive_y else math.pi
    angles = [start + math.pi * k / segments for k in range(segments + 1)]
    rs = [1e-3, radius]
    return grid_surface(len(angles), 2, lambda i, j: (cx + rs[j] * math.cos(angles[i]), cy + rs[j] * math.sin(angles[i]), z))


def ring_line(cx, cy, radius, width, z, segments=192) -> Mesh:
    """Flat painted line (no skirt) for markings."""
    angles = [2 * math.pi * k / segments for k in range(segments + 1)]
    rs = [radius - width / 2, radius + width / 2]
    return grid_surface(len(angles), 2, lambda i, j: (cx + rs[j] * math.cos(angles[i]), cy + rs[j] * math.sin(angles[i]), z), skirt_z=None)


def hill(layout: dict) -> Mesh:
    hl = layout["hill"]
    x0, yc, g, L, p, w = hl["x"], hl["y"], hl["grade"], hl["length"], hl["plateau"], hl["width"]
    xs = [x0, x0 + L, x0 + L + p, x0 + 2 * L + p]
    ys = [yc - w / 2, yc + w / 2]
    return height_field(xs, ys, lambda x, y: hill_height(x, x0, g, L, p))


def jump_ramp(layout: dict) -> Mesh:
    r = layout["ramp"]
    x0, yc, hgt, w = r["x"], r["y"], r["height"], r["width"]
    length = hgt / math.tan(math.radians(r["angle_deg"]))
    xs = [x0, x0 + length, x0 + length]
    hs = [0.0, hgt, 0.0]
    ys = [yc - w / 2, yc + w / 2]
    return grid_surface(3, 2, lambda i, j: (xs[i], ys[j], hs[i]))


def lane_change_cones(layout: dict) -> list[tuple[float, float]]:
    """Cone positions (x, y) along both boundaries of the ISO 3888-1 lanes; transition sections have none."""
    lc = layout["lane_change"]
    w = lc["vehicle_width"]
    widths = {"1.1w+0.25": 1.1 * w + 0.25, "w+1": w + 1.0, "1.3w+0.25": 1.3 * w + 0.25}
    cones = []
    x = lc["start_x"]
    right_ref = lc["line_y"] + widths[lc["sections"][0]["width"]] / 2  # section 1's right boundary
    for s in lc["sections"]:
        if "width" in s:
            lw = widths[s["width"]]
            right = right_ref + s["offset"]
            n = max(2, round(s["length"] / 3.0) + 1)
            for k in range(n):
                cx = x + s["length"] * k / (n - 1)
                cones += [(cx, right), (cx, right - lw)]
        x += s["length"]
    return cones


def lane_change_centreline(layout: dict) -> list[tuple[float, float]]:
    """Lane centre at the start and end of each coned section (the robot's path)."""
    lc = layout["lane_change"]
    w = lc["vehicle_width"]
    widths = {"1.1w+0.25": 1.1 * w + 0.25, "w+1": w + 1.0, "1.3w+0.25": 1.3 * w + 0.25}
    right_ref = lc["line_y"] + widths[lc["sections"][0]["width"]] / 2
    pts, x = [], lc["start_x"]
    for s in lc["sections"]:
        if "width" in s:
            yc = right_ref + s["offset"] - widths[s["width"]] / 2
            pts += [(x, yc), (x + s["length"], yc)]
        x += s["length"]
    return pts


def slalom_cones(layout: dict) -> list[tuple[float, float]]:
    s = layout["slalom"]
    return [(s["first_cone_x"] + k * s["spacing"], s["line_y"]) for k in range(s["count"])]


def shaped_meshes(layout: dict) -> dict[str, tuple[Mesh, str, bool]]:
    """Name -> (mesh, surface key, has collision)."""
    sp = layout["skidpad"]
    cx, cy = sp["centre"]
    wet_pos = sp["wet_half"] == "y_positive"
    ov = layout["oval"]
    kerbs = Mesh()
    rumble = Mesh()
    for it in layout["kerbs"]["items"]:
        (rumble if it["type"] == "rumble" else kerbs).append(kerb(it))
    return {
        "BumpLane": (bump_lane(layout), "concrete", True),
        "Kerbs": (kerbs, "kerb", True),
        "RumbleStrip": (rumble, "kerb_white", True),
        "Oval": (banked_ring(*ov["centre"], ov["radius"], ov["width"], ov["bank_deg"], ov["segments"]), "asphalt", True),
        "Hill": (hill(layout), "concrete", True),
        "JumpRamp": (jump_ramp(layout), "concrete", True),
        "SkidpadDry": (disc_half(cx, cy, sp["pad_radius"], not wet_pos), "asphalt", True),
        "SkidpadWet": (disc_half(cx, cy, sp["pad_radius"], wet_pos), "asphalt_wet", True),
        "SkidpadLine": (ring_line(cx, cy, sp["path_radius"], 0.15, 0.004), "marking", False),
    }


# ---------------------------------------------------------------- OBJ

def write_obj(mesh: Mesh, path, uv_scale=1.0) -> None:
    """Writes centimetres with Y negated (UE's OBJ import mirrors Y) and winding reversed to match.
    UVs are planar world XY in metres / uv_scale (the materials use world-aligned UVs anyway)."""
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="ascii", newline="\n") as f:
        f.write("# generated by Tools/World/pg_geometry.py from Data/ProvingGround/layout.json\n")
        for x, y, z in mesh.verts:
            f.write(f"v {x * 100:.3f} {-y * 100:.3f} {z * 100:.3f}\n")
        for x, y, _ in mesh.verts:
            f.write(f"vt {x / uv_scale:.4f} {y / uv_scale:.4f}\n")
        for a, b, c in mesh.tris:
            f.write(f"f {a + 1}/{a + 1} {c + 1}/{c + 1} {b + 1}/{b + 1}\n")
