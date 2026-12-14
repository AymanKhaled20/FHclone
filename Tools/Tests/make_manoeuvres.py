"""Writes the robot-driver manoeuvres (Tools/Tests/manoeuvres/*.json) from Data/ProvingGround/layout.json.

Paths are polylines in the map frame (metres, UE axes). Each manoeuvre is a list of phases; a phase sets how
the robot steers (follow the path, a steer pattern, or straight ahead) and drives (hold a speed, a fixed pedal,
or coast), and ends when its first `until` condition is met. Format: Docs/Physics/03-proving-ground.md.

Run after editing the layout:  py -3 Tools/Tests/make_manoeuvres.py   (a Python test fails if they are stale)
"""
from __future__ import annotations

import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools" / "World"))
import pg_geometry as pg  # noqa: E402

OUT = ROOT / "Tools" / "Tests" / "manoeuvres"
CAR_WIDTH = 1.852  # m, 992.2 Carrera (Docs/Reference/911-carrera-992-2.md); for cone clearances


def line(a, b, step=1.0):
    (ax, ay), (bx, by) = a, b
    n = max(1, math.ceil(math.hypot(bx - ax, by - ay) / step))
    return [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n + 1)]


def blend(x, x0, x1, y0, y1):
    """Half-cosine transition from y0 at x0 to y1 at x1 (continuous slope, zero at both ends)."""
    if x <= x0:
        return y0
    if x >= x1:
        return y1
    return y0 + (y1 - y0) * 0.5 * (1 - math.cos(math.pi * (x - x0) / (x1 - x0)))


def circle(centre, radius, start_angle, turn_right, step_deg=1.0):
    """Closed circle starting at start_angle (rad from +X). turn_right = heading increases (UE yaw)."""
    cx, cy = centre
    n = round(360 / step_deg)
    sign = 1.0 if turn_right else -1.0
    return [(cx + radius * math.cos(start_angle + sign * 2 * math.pi * k / n),
             cy + radius * math.sin(start_angle + sign * 2 * math.pi * k / n)) for k in range(n)]


def heading(points):
    (ax, ay), (bx, by) = points[0], points[1]
    return math.degrees(math.atan2(by - ay, bx - ax))


def rounded(points):
    return [[round(x, 3), round(y, 3)] for x, y in points]


def manoeuvre(name, description, area, points, phases, closed=False, max_lateral=1.0, max_rms=None,
              max_duration=120.0, bounds=None):
    m = {
        "name": name,
        "description": description,
        "area": area,
        "start": {"x": round(points[0][0], 3), "y": round(points[0][1], 3), "yaw_deg": round(heading(points), 4)},
        "path": {"closed": closed, "points": rounded(points)},
        "phases": phases,
        "limits": {"max_lateral_error_m": max_lateral, "max_duration_s": max_duration},
    }
    if max_rms is not None:
        m["limits"]["max_rms_lateral_error_m"] = max_rms
    if bounds is not None:
        m["limits"]["bounds"] = {"x": list(bounds[0]), "y": list(bounds[1])}
    return m


def build(L) -> list[dict]:
    out = []
    g = L["ground"]
    ground_bounds = (g["x"], g["y"])
    s = L["straight"]
    x0, x1 = s["x"]
    bz0 = s["braking_zone"][0]
    straight_line = line((x0 + 5, 0.0), (s["runoff"]["x"][1], 0.0), step=5.0)

    out.append(manoeuvre(
        "straight_accel_brake", "Full throttle from rest to 100 km/h, then full brake to a stop.", "straight",
        straight_line,
        [{"name": "accelerate", "steer": "path", "drive": {"throttle": 1.0}, "until": {"speed_kmh_above": 100}},
         {"name": "brake", "steer": "path", "drive": {"brake": 1.0}, "until": {"speed_kmh_below": 0.5}}],
        max_lateral=2.0, max_duration=60))

    out.append(manoeuvre(
        "straight_full_power", "Full throttle down the straight, full brake from the braking-zone board.", "straight",
        straight_line,
        [{"name": "accelerate", "steer": "path", "drive": {"throttle": 1.0}, "until": {"distance_m": bz0 - x0 - 5}},
         {"name": "brake", "steer": "path", "drive": {"brake": 1.0}, "until": {"speed_kmh_below": 0.5}}],
        max_lateral=3.0, max_duration=120,
        bounds=((x0 - 10, s["runoff"]["x"][1]), (-s["runoff"]["width"] / 2, s["runoff"]["width"] / 2))))

    sp = L["skidpad"]
    for turn_right, tag in ((True, "right"), (False, "left")):
        # Start at the circle's -Y point heading +X (right turn) or the +Y point heading +X (left turn).
        start = -math.pi / 2 if turn_right else math.pi / 2
        pts = circle(sp["centre"], sp["path_radius"], start, turn_right)
        out.append(manoeuvre(
            f"skidpad_{tag}", f"Steady state on the 61 m skidpad, turning {tag}, at 45 km/h; RMS error measured on laps 2-3.",
            "skidpad", pts,
            [{"name": "settle", "steer": "path", "drive": {"hold_kmh": 45}, "until": {"laps": 1}},
             {"name": "measure", "steer": "path", "drive": {"hold_kmh": 45}, "until": {"laps": 3}, "measure": True},
             {"name": "stop", "steer": "path", "drive": {"brake": 0.3}, "until": {"speed_kmh_below": 0.5}}],
            closed=True, max_lateral=1.0, max_rms=0.3, max_duration=90))

    sl = L["slalom"]
    cones = pg.slalom_cones(L)
    amp, sp_x = 2.0, sl["spacing"]
    cx0, ly = cones[0][0], sl["line_y"]
    xa, xb = sl["pad"]["x"][0] + 10, sl["pad"]["x"][1] - 10
    weave_end = cx0 + len(cones) * sp_x

    def slalom_y(x):
        # y = line + A cos(pi (x - c0) / spacing): passes alternately either side of each cone.
        if x <= cx0 - sp_x:
            return ly - amp
        if x >= weave_end:
            return ly + amp * math.cos(math.pi * len(cones))
        return ly + amp * math.cos(math.pi * (x - cx0) / sp_x)
    pts = [(x, slalom_y(x)) for x in [xa + 0.5 * k for k in range(int((xb - xa) / 0.5) + 1)]]
    out.append(manoeuvre(
        "slalom", f"Six-cone slalom ({sp_x:.0f} m spacing) at 36 km/h, weaving {amp:.0f} m either side.", "slalom", pts,
        [{"name": "run", "steer": "path", "drive": {"hold_kmh": 36}, "until": {"distance_m": xb - xa - 15}},
         {"name": "stop", "steer": "path", "drive": {"brake": 0.3}, "until": {"speed_kmh_below": 0.5}}],
        max_lateral=0.6, max_duration=60))

    lc = L["lane_change"]
    centre = pg.lane_change_centreline(L)  # (x, y) at both ends of the coned sections 1, 3, 5, 6
    c1, c3 = centre[0][1], centre[2][1]
    s1_end, s3_start, s3_end, s5_start = centre[1][0], centre[2][0], centre[3][0], centre[4][0]
    xa, xb = lc["pad"]["x"][0] + 10, lc["pad"]["x"][1] - 10

    def lc_y(x):
        return blend(x, s1_end, s3_start, c1, c3) if x < s3_end else blend(x, s3_end, s5_start, c3, c1)
    pts = [(x, lc_y(x)) for x in [xa + 0.5 * k for k in range(int((xb - xa) / 0.5) + 1)]]
    out.append(manoeuvre(
        "lane_change", "ISO 3888-1 double lane change at 60 km/h, following the lane centres.", "lane_change", pts,
        [{"name": "run", "steer": "path", "drive": {"hold_kmh": 60}, "until": {"distance_m": xb - xa - 30}},
         {"name": "stop", "steer": "path", "drive": {"brake": 0.4}, "until": {"speed_kmh_below": 0.5}}],
        max_lateral=0.5, max_duration=60))

    out.append(manoeuvre(
        "step_steer", "100 km/h on the straight, then a 0.15 step of steering to the left held for 3 s.", "straight",
        straight_line,
        [{"name": "accelerate", "steer": "path", "drive": {"hold_kmh": 100}, "until": {"distance_m": 900}},
         {"name": "step", "steer": {"step": -0.15, "rise_s": 0.15}, "drive": {"throttle_hold": True}, "until": {"time_s": 3.0}},
         {"name": "stop", "steer": "zero", "drive": {"brake": 0.8}, "until": {"speed_kmh_below": 0.5}}],
        max_lateral=2.0, max_duration=90, bounds=ground_bounds))

    out.append(manoeuvre(
        "sine_dwell", "FMVSS 126 sine with dwell (0.7 Hz, 0.5 s dwell) at 80 km/h, 0.3 of full lock.", "straight",
        straight_line,
        [{"name": "accelerate", "steer": "path", "drive": {"hold_kmh": 80}, "until": {"distance_m": 900}},
         {"name": "sine", "steer": {"sine_dwell": 0.3, "freq_hz": 0.7, "dwell_s": 0.5}, "drive": {"coast": True},
          "until": {"time_s": 1 / 0.7 + 0.5 + 1.0}},
         {"name": "stop", "steer": "zero", "drive": {"brake": 0.8}, "until": {"speed_kmh_below": 0.5}}],
        max_lateral=2.0, max_duration=90, bounds=ground_bounds))

    bt = L["bump_track"]["lane"]
    (bx0, bx1), by = bt["x"], bt["y"]
    pts = line((bx0 - 40, by), (bx1 + 40, by), step=2.0)
    out.append(manoeuvre(
        "bump_track", "The bump lane at 30 km/h: washboard, potholes, sine road and step.", "bump_track", pts,
        [{"name": "run", "steer": "path", "drive": {"hold_kmh": 30}, "until": {"distance_m": bx1 - bx0 + 60}},
         {"name": "stop", "steer": "path", "drive": {"brake": 0.3}, "until": {"speed_kmh_below": 0.5}}],
        max_lateral=0.5, max_duration=180))

    # Right-hand wheels along the kerb centre line (the wheels sit ~0.78 m right of the body origin).
    kb = L["kerbs"]
    ky = kb["items"][0]["y"] - 0.78
    (kx0, kx1) = kb["pad"]["x"]
    pts = line((kx0 - 60, ky), (kx1 + 10, ky), step=2.0)
    out.append(manoeuvre(
        "kerb_run", "Right-hand wheels over the sawtooth, flat and rumble kerbs at 30 km/h.", "kerbs", pts,
        [{"name": "run", "steer": "path", "drive": {"hold_kmh": 30}, "until": {"distance_m": kx1 - kx0 + 50}},
         {"name": "stop", "steer": "path", "drive": {"brake": 0.3}, "until": {"speed_kmh_below": 0.5}}],
        max_lateral=0.5, max_duration=120))

    ov = L["oval"]
    pts = circle(ov["centre"], ov["radius"], -math.pi / 2, True, step_deg=0.5)
    out.append(manoeuvre(
        "oval", "Banked oval at 120 km/h for 800 m.", "oval", pts,
        # Part throttle up to speed: full power on a curve spins the rear tyres (the placeholder tyres until 3.2).
        [{"name": "run_up", "steer": "path", "drive": {"throttle": 0.4}, "until": {"speed_kmh_above": 115}},
         {"name": "run", "steer": "path", "drive": {"hold_kmh": 120}, "until": {"distance_m": 800}},
         {"name": "stop", "steer": "path", "drive": {"brake": 0.25}, "until": {"speed_kmh_below": 0.5}}],
        closed=True, max_lateral=1.5, max_duration=120))
    return out


def render(m: dict) -> str:
    """Indented JSON with one path point per line."""
    marker = "\"@POINTS@\""
    body = dict(m, path=dict(m["path"], points="@POINTS@"))
    text = json.dumps(body, indent=1)
    points = ",\n".join(f"   [{x}, {y}]" for x, y in m["path"]["points"])
    return text.replace(marker, "[\n" + points + "\n  ]") + "\n"


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    names = set()
    for m in build(pg.load_layout()):
        path = OUT / f"{m['name']}.json"
        path.write_text(render(m), encoding="utf-8", newline="\n")
        names.add(path.name)
        print(f"wrote {path.relative_to(ROOT)}")
    for stale in OUT.glob("*.json"):
        if stale.name not in names:
            stale.unlink()
            print(f"removed {stale.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
