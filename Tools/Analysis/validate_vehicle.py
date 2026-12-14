"""Validate DriveSim vehicle reference data (Data/Vehicles/*.json) and derive the sim's SI parameters.

Checks, driven by Data/Vehicles/schema.json:
- structure: required fields, no unknown keys, value types;
- every number is a quantity {value | values, unit, source} and every source key is defined;
- units are known and have the dimension the schema expects (x-dimension), and SI values sit in x-range;
- estimates (estimate: true) state a method, and only the estimate source is used for them.

Standard library only: the editor importer (Tools/Editor/scripts/import_vehicle_json.py) runs this
module inside Unreal's Python.

Usage:
    py -3 Tools/Analysis/validate_vehicle.py [file.json ...]            validate (default: all vehicles)
    py -3 Tools/Analysis/validate_vehicle.py <file.json> --sim           print the derived sim parameters
    py -3 Tools/Analysis/validate_vehicle.py <file.json> --markdown <md> rewrite the generated tables in <md>
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
VEHICLES = ROOT / "Data" / "Vehicles"
SCHEMA = VEHICLES / "schema.json"

G0 = 9.80665               # standard gravity, m/s^2
RHO_EPA = 1.2041           # air density at EPA standard conditions (20 C, 101.325 kPa), kg/m^3
LBF = 4.4482216152605      # N
MPH = 0.44704              # m/s

# unit -> (dimension, factor to SI). Fuel economy in mpg is inverse and handled in to_si().
UNITS = {
    "m": ("length", 1.0), "mm": ("length", 1e-3), "cm": ("length", 1e-2), "in": ("length", 0.0254), "ft": ("length", 0.3048),
    "kg": ("mass", 1.0), "lb": ("mass", 0.45359237),
    "m3": ("volume", 1.0), "l": ("volume", 1e-3), "cm3": ("volume", 1e-6), "gal": ("volume", 3.785411784e-3),
    "W": ("power", 1.0), "kW": ("power", 1e3), "hp": ("power", 745.69987158), "PS": ("power", 735.49875),
    "Nm": ("torque", 1.0), "lbft": ("torque", 1.3558179483),
    "rad/s": ("angular_speed", 1.0), "rpm": ("angular_speed", 2.0 * math.pi / 60.0),
    "m/s": ("speed", 1.0), "km/h": ("speed", 1.0 / 3.6), "mph": ("speed", MPH),
    "s": ("time", 1.0),
    "m/s2": ("acceleration", 1.0), "g": ("acceleration", G0),
    "N": ("force", 1.0), "lbf": ("force", LBF),
    "N*s/m": ("force_per_speed", 1.0), "lbf/mph": ("force_per_speed", LBF / MPH),
    "N/m": ("stiffness", 1.0), "N/mm": ("stiffness", 1e3), "lbf/in": ("stiffness", LBF / 0.0254),
    "N*s2/m2": ("force_per_speed2", 1.0), "lbf/mph2": ("force_per_speed2", LBF / MPH ** 2),
    "1": ("ratio", 1.0), "%": ("ratio", 0.01),
    "count": ("count", 1.0),
    "kg*m2": ("inertia", 1.0),
    "Nm/rad": ("torsional_stiffness", 1.0), "Nm/deg": ("torsional_stiffness", 180.0 / math.pi),
    "Nm*s/rad": ("torsional_damping", 1.0),
    "m2": ("area", 1.0),
    "rad": ("angle", 1.0), "deg": ("angle", math.pi / 180.0),
    "Pa": ("pressure", 1.0), "kPa": ("pressure", 1e3), "bar": ("pressure", 1e5), "psi": ("pressure", 6894.757293168),
    "m3/m": ("fuel_consumption", 1.0), "l/100km": ("fuel_consumption", 1e-8), "mpg": ("fuel_consumption", None),
}
SI_UNIT = {"length": "m", "mass": "kg", "volume": "m3", "power": "W", "torque": "Nm", "angular_speed": "rad/s",
           "speed": "m/s", "time": "s", "acceleration": "m/s2", "force": "N", "force_per_speed": "N*s/m",
           "force_per_speed2": "N*s2/m2", "ratio": "1", "count": "count", "inertia": "kg*m2", "area": "m2",
           "angle": "rad", "fuel_consumption": "m3/m", "pressure": "Pa", "torsional_stiffness": "Nm/rad",
           "torsional_damping": "Nm*s/rad", "stiffness": "N/m"}


def to_si(value: float, unit: str) -> float:
    dim, factor = UNITS[unit]
    if unit == "mpg":  # US miles per gallon -> m^3 of fuel per m travelled
        return (3.785411784e-3 / 1609.344) / value
    return value * factor


def from_si(value: float, unit: str) -> float:
    if unit == "mpg":
        return (3.785411784e-3 / 1609.344) / value
    return value / UNITS[unit][1]


class VehicleError(ValueError):
    def __init__(self, errors):
        super().__init__("\n".join(errors))
        self.errors = errors


# ------------------------------------------------------------------ validation

class _Validator:
    def __init__(self, schema, data):
        self.schema, self.data, self.errors = schema, data, []
        self.sources = data.get("sources", {}) if isinstance(data, dict) else {}

    def resolve(self, node):
        while "$ref" in node:
            ref = node["$ref"]
            if not ref.startswith("#/$defs/"):
                raise ValueError(f"unsupported $ref {ref}")
            extra = {k: v for k, v in node.items() if k != "$ref"}
            node = {**self.schema["$defs"][ref[len("#/$defs/"):]], **extra}
        return node

    def err(self, path, msg):
        self.errors.append(f"{path or '<root>'}: {msg}")

    def check(self, node, value, path=""):
        node = self.resolve(node)
        kind = node.get("type")
        if kind == "object" or "properties" in node:
            self._object(node, value, path)
        elif kind == "array":
            if not isinstance(value, list):
                return self.err(path, "expected a list")
            if len(value) < node.get("minItems", 0):
                self.err(path, f"needs at least {node['minItems']} items")
            for i, item in enumerate(value):
                if "items" in node:
                    self.check(node["items"], item, f"{path}[{i}]")
        elif kind == "string":
            if not isinstance(value, str):
                return self.err(path, "expected a string")
            if "pattern" in node and not re.search(node["pattern"], value):
                self.err(path, f"{value!r} does not match {node['pattern']}")
        elif kind == "number":
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                self.err(path, "expected a number")
        elif kind == "boolean":
            if not isinstance(value, bool):
                self.err(path, "expected true or false")
        if "enum" in node and value not in node["enum"]:
            self.err(path, f"{value!r} is not one of {node['enum']}")

    def _object(self, node, value, path):
        if not isinstance(value, dict):
            return self.err(path, "expected an object")
        props = node.get("properties", {})
        for key in node.get("required", []):
            if key not in value:
                self.err(path, f"missing required field '{key}'")
        if len(value) < node.get("minProperties", 0):
            self.err(path, f"needs at least {node['minProperties']} entries")
        for key, item in value.items():
            sub = f"{path}.{key}" if path else key
            if key in props:
                self.check(props[key], item, sub)
            elif isinstance(node.get("additionalProperties"), dict):
                self.check(node["additionalProperties"], item, sub)
            elif node.get("additionalProperties") is False:
                self.err(path, f"unknown field '{key}'")
        # Leaf semantics: the schema marks quantities, curves and texts by their $defs shape.
        if "unit" in props and "source" in props:
            self._quantity(node, value, path)
        elif "x_unit" in props:
            self._curve(node, value, path)
        elif "text" in props:
            self._source_ref(value, path)
            if "x-pattern" in node and isinstance(value.get("text"), str) and not re.search(node["x-pattern"], value["text"]):
                self.err(path, f"{value['text']!r} does not match {node['x-pattern']}")

    def _source_ref(self, value, path, estimate=False):
        key = value.get("source")
        if not isinstance(key, str):
            return
        src = self.sources.get(key)
        if src is None:
            return self.err(path, f"source '{key}' is not defined in sources")
        is_estimate_source = src.get("kind") == "estimate"
        if is_estimate_source and not estimate:
            self.err(path, f"source '{key}' is an estimate, so the value needs estimate: true and a method")
        if estimate and not is_estimate_source:
            self.err(path, f"estimate cites '{key}', which is not an estimate source")

    def _unit(self, unit, dim, path):
        if unit not in UNITS:
            self.err(path, f"unknown unit '{unit}'")
            return False
        if dim and UNITS[unit][0] != dim:
            self.err(path, f"unit '{unit}' is a {UNITS[unit][0]}, expected a {dim}")
            return False
        return True

    def _quantity(self, node, q, path):
        has_value, has_values = "value" in q, "values" in q
        if has_value == has_values:
            self.err(path, "needs exactly one of 'value' or 'values'")
        estimate = q.get("estimate") is True
        if estimate and not q.get("method"):
            self.err(path, "estimate without a method")
        self._source_ref(q, path, estimate)
        unit, dim = q.get("unit"), node.get("x-dimension")
        if not isinstance(unit, str) or not self._unit(unit, dim, path):
            return
        nums = [q["value"]] if has_value else q.get("values", [])
        lo, hi = node.get("x-range", (-math.inf, math.inf))
        for x in nums:
            if isinstance(x, bool) or not isinstance(x, (int, float)):
                continue  # already reported by the type check
            si = to_si(x, unit)
            if not lo <= si <= hi:
                self.err(path, f"{x} {unit} = {si:.6g} {SI_UNIT[UNITS[unit][0]]} is outside the plausible range [{lo}, {hi}]")

    def _curve(self, node, c, path):
        estimate = c.get("estimate") is True
        if estimate and not c.get("method"):
            self.err(path, "estimate without a method")
        self._source_ref(c, path, estimate)
        xd, yd = node.get("x-dimension", (None, None))
        self._unit(c.get("x_unit"), xd, path)
        self._unit(c.get("y_unit"), yd, path)
        xs, ys = c.get("x", []), c.get("y", [])
        if len(xs) != len(ys):
            self.err(path, f"x has {len(xs)} points but y has {len(ys)}")
        if any(b <= a for a, b in zip(xs, xs[1:])):
            self.err(path, "x must be strictly increasing")


def load_schema():
    return json.loads(SCHEMA.read_text(encoding="utf-8"))


def validate(data, schema=None) -> list[str]:
    """Returns a list of problems; empty when the vehicle data is valid."""
    v = _Validator(schema or load_schema(), data)
    v.check(v.schema, data)
    # A limited-slip differential with no locking values would run as an open one.
    t = data.get("transmission", {}) if isinstance(data, dict) else {}
    kind = t.get("differential", {}).get("text") if isinstance(t.get("differential"), dict) else None
    if kind in ("clutch_pack", "torsen"):
        for key in ("differential_lock_power", "differential_lock_coast"):
            if key not in t:
                v.err("transmission", f"a {kind} differential needs {key}")
    # A shaft that only damps is not a shaft: the sim rejects it.
    est = data.get("estimates", {}) if isinstance(data, dict) else {}
    if isinstance(est, dict) and "half_shaft_damping" in est and "half_shaft_stiffness" not in est:
        v.err("estimates", "half_shaft_damping needs half_shaft_stiffness")
    # The suspension comes whole or not at all: each axle value for both axles, once any is given.
    if isinstance(est, dict):
        axle_keys = [f"{k}_{a}" for k in ("wheel_rate", "unsprung_mass", "damper_bump", "damper_rebound", "bump_stop_gap", "anti_roll_rate")
                     for a in ("front", "rear")]
        given = [k for k in axle_keys if k in est]
        if given and len(given) != len(axle_keys):
            v.err("estimates", "suspension estimates incomplete: missing " + ", ".join(k for k in axle_keys if k not in est))
        brake_keys = [f"{k}_{a}" for k in ("brake_piston_area", "brake_effective_radius", "brake_disc_mass") for a in ("front", "rear")]             + ["brake_cooling_area", "brake_pad_mu", "brake_max_line_pressure"]
        given = [k for k in brake_keys if k in est]
        if given and len(given) != len(brake_keys):
            v.err("estimates", "brake estimates incomplete: missing " + ", ".join(k for k in brake_keys if k not in est))
    return v.errors


def load(path) -> dict:
    """Reads and validates a vehicle file. Raises VehicleError listing every problem."""
    data = json.loads(pathlib.Path(path).read_text(encoding="utf-8"))
    errors = validate(data)
    if errors:
        raise VehicleError([f"{pathlib.Path(path).name}: {e}" for e in errors])
    return data


# ------------------------------------------------------------------ SI access and derived sim parameters

def si(q) -> float | list[float]:
    """A quantity's value(s) in SI units."""
    if "values" in q:
        return [to_si(x, q["unit"]) for x in q["values"]]
    return to_si(q["value"], q["unit"])


def tyre_radius(size: str) -> tuple[float, float]:
    """Unloaded radius and section width in metres from an ISO size such as '235/40 ZR 19'."""
    m = re.match(r"^(\d{3})/(\d{2}) Z?R ?(\d{2})$", size)
    if not m:
        raise ValueError(f"unrecognised tyre size {size!r}")
    width_mm, aspect, rim_in = (int(g) for g in m.groups())
    return (rim_in * 25.4 / 2.0 + width_mm * aspect / 100.0) / 1000.0, width_mm / 1000.0


def steer_angle_from_turning_circle(diameter, wheelbase, track_front) -> float:
    """Mean of the outer and inner front-wheel angles (rad) for a kerb-to-kerb turning circle."""
    r = diameter / 2.0
    outer = math.asin(wheelbase / r)
    inner = math.atan(wheelbase / (math.sqrt(r * r - wheelbase * wheelbase) - track_front))
    return 0.5 * (outer + inner)


def sim_params(v: dict) -> dict:
    """The SI values UDSVehicleDefinition stores, keyed by its Python property names.

    Mapping (each derivation is documented in Docs/Reference/911-carrera-992-2.md):
      mass = EU kerb weight (includes the 75 kg driver); CoG x from the front-axle share;
      tyre radii from the tyre sizes; drag area and rolling resistance from the EPA coastdown fit;
      placeholder drive torque = peak torque x first gear x final drive x driveline efficiency.
    """
    d, m, e, t, est, rl = v["dimensions"], v["mass"], v["engine"], v["transmission"], v["estimates"], v["road_load"]
    wheelbase = si(d["wheelbase"])
    front_share = si(m["front_share"])
    rf, wf = tyre_radius(v["tyres"]["front"]["size"]["text"])
    rr, wr = tyre_radius(v["tyres"]["rear"]["size"]["text"])
    final_drive = si(t["axle_ratio"]) * (si(t["constant_ratio"]) if "constant_ratio" in t else 1.0)
    eff = si(est["driveline_efficiency"])
    return {
        "display_name": v["name"],
        "mass_kg": si(m["kerb_eu"]),
        "inertia_roll": si(est["inertia_roll"]),
        "inertia_pitch": si(est["inertia_pitch"]),
        "inertia_yaw": si(est["inertia_yaw"]),
        "wheelbase": wheelbase,
        "track_front": si(d["track_front"]),
        "track_rear": si(d["track_rear"]),
        # Body origin is mid-wheelbase, +X forward: the CoG sits (1 - front share) x wheelbase behind the front axle.
        "cog_x": wheelbase / 2.0 - wheelbase * (1.0 - front_share),
        "cog_height": si(est["cog_height"]),
        "tyre_radius_front": rf, "tyre_radius_rear": rr,
        "tyre_width_front": wf, "tyre_width_rear": wr,
        "max_wheel_torque": si(e["torque_peak"]) * si(t["gear_ratios"])[0] * final_drive * eff,
        "max_wheel_power": si(e["power_peak"]) * eff,
        "max_steer_angle": steer_angle_from_turning_circle(si(d["turning_circle"]), wheelbase, si(d["track_front"])),
        # Coastdown F = A + B v + C v^2: the v^2 term is aerodynamic drag, the constant term rolling resistance.
        "drag_area": 2.0 * si(rl["c"]) / RHO_EPA,
        "rolling_resistance": si(rl["a"]) / (si(rl["test_weight"]) * G0),
        "fuel_tank_litres": si(m["fuel_tank"]) * 1000.0,
        # The engine and gearbox: the torque curve's points stay in rpm and N*m, as the engine model takes them.
        "engine_curve_rpm": [float(x) for x in e["torque_curve"]["x"]],
        "engine_curve_nm": [float(y) for y in e["torque_curve"]["y"]],
        "engine_displacement": si(e["displacement"]),
        "engine_max_rpm": si(e["max_rpm"]) * 60.0 / (2.0 * math.pi),
        # Steady full-load boost, gauge: rpm against bar, as the turbo model takes it.
        "boost_curve_rpm": [float(x) for x in e["boost_curve"]["x"]] if "boost_curve" in e else [],
        "boost_curve_bar": [to_si(y, e["boost_curve"]["y_unit"]) / 1e5 for y in e["boost_curve"]["y"]] if "boost_curve" in e else [],
        "gear_ratios": [float(x) for x in si(t["gear_ratios"])],
        "reverse_ratio": si(t["reverse_ratio"]),
        "final_drive": final_drive,
        "driveline_efficiency": eff,
        # The driven axle's differential: its type, and a limited-slip one's preload and locking values.
        "differential_type": t["differential"]["text"] if "differential" in t else "open",
        "differential_preload": si(t["differential_preload"]) if "differential_preload" in t else 0.0,
        "differential_lock_power": si(t["differential_lock_power"]) if "differential_lock_power" in t else 0.0,
        "differential_lock_coast": si(t["differential_lock_coast"]) if "differential_lock_coast" in t else 0.0,
        # Each half-shaft with its joints; without a stiffness the shafts are rigid.
        "half_shaft_stiffness": si(est["half_shaft_stiffness"]) if "half_shaft_stiffness" in est else 0.0,
        "half_shaft_damping": si(est["half_shaft_damping"]) if "half_shaft_damping" in est else 0.0,
        # The suspension, [front, rear], rates at the wheel. Without a wheel rate the sim keeps the box car's.
        **suspension_params(est),
        # Hydraulic brakes, [front, rear]. Without caliper data the sim keeps the placeholder brakes.
        **brake_params(est),
        # Lift per axle, the drag's height and the active spoiler's stages. Without lift data: drag only, at the CoG.
        **aero_params(v.get("aero", {}), est),
    }


def aero_params(aero: dict, est: dict) -> dict:
    """Lift areas [front, rear] (Cl x A, + up), the drag's height above the CoG, and the spoiler: its deploy speeds
    [eco, performance] in m/s and each stage's change of rear lift area and of drag area [eco, performance]."""
    lift = [si(est["lift_area_front"]), si(est["lift_area_rear"])] if "lift_area_front" in est and "lift_area_rear" in est else []
    speeds = [si(aero["spoiler_eco_speed"]), si(aero["spoiler_performance_speed"])] \
        if "spoiler_eco_speed" in aero and "spoiler_performance_speed" in aero else []
    get = lambda key: si(est[key]) if key in est else 0.0  # noqa: E731
    return {
        "lift_area": lift,
        "aero_centre_height": get("aero_centre_above_cog"),
        "spoiler_speeds": speeds,
        "spoiler_lift_area_rear": [get("spoiler_eco_lift_area_rear"), get("spoiler_performance_lift_area_rear")] if speeds else [],
        "spoiler_drag_area": [0.0, get("spoiler_performance_drag_area")] if speeds else [],
    }


BRAKE_AXLE = {"brake_piston_area": "brake_piston_area", "brake_radius": "brake_effective_radius", "brake_disc_mass": "brake_disc_mass"}
BRAKE_SHARED = {"brake_cooling_area": "brake_cooling_area", "brake_pad_mu": "brake_pad_mu", "brake_max_pressure": "brake_max_line_pressure"}


def brake_params(est: dict) -> dict:
    """Brake estimates as [front, rear] lists and shared values; empty lists and zeros without data."""
    out = {}
    for key, src in BRAKE_AXLE.items():
        f, r = est.get(f"{src}_front"), est.get(f"{src}_rear")
        out[key] = [si(f), si(r)] if f is not None and r is not None else []
    for key, src in BRAKE_SHARED.items():
        out[key] = si(est[src]) if src in est else 0.0
    return out


SUSPENSION_AXLE = {"wheel_rate": "wheel_rate", "unsprung_mass": "unsprung_mass", "damper_bump": "damper_bump",
                   "damper_rebound": "damper_rebound", "bump_stop_gap": "bump_stop_gap", "anti_roll_rate": "anti_roll_rate"}
SUSPENSION_SHARED = {"damper_high_speed_ratio": 1.0, "damper_knee": 0.1, "bump_stop_rate": 0.0, "bump_stop_progression": 0.0}


def suspension_params(est: dict) -> dict:
    """Per-axle suspension estimates as [front, rear] lists, plus the shared ones; empty lists without data."""
    out = {}
    for key in SUSPENSION_AXLE:
        f, r = est.get(f"{key}_front"), est.get(f"{key}_rear")
        out[key] = [si(f), si(r)] if f is not None and r is not None else []
    for key, default in SUSPENSION_SHARED.items():
        out[key] = si(est[key]) if key in est else default
    return out


def predicted_top_speed(p: dict, air_density=1.225) -> float:
    """Speed (m/s) where wheel power equals drag plus rolling resistance, ignoring gearing limits."""
    lo, hi = 1.0, 200.0
    for _ in range(100):
        v = 0.5 * (lo + hi)
        demand = v * (0.5 * air_density * p["drag_area"] * v * v + p["rolling_resistance"] * p["mass_kg"] * G0)
        lo, hi = (v, hi) if demand < p["max_wheel_power"] else (lo, v)
    return 0.5 * (lo + hi)


# ------------------------------------------------------------------ markdown tables

BEGIN, END = "<!-- BEGIN GENERATED: validate_vehicle.py --markdown -->", "<!-- END GENERATED -->"
SECTIONS = [("dimensions", "Dimensions"), ("mass", "Mass"), ("engine", "Engine"), ("transmission", "Transmission"),
            ("tyres", "Tyres"), ("brakes", "Brakes"), ("aero", "Aerodynamics"), ("performance", "Performance"),
            ("road_load", "Road load (EPA coastdown)"), ("consumption", "Consumption"), ("estimates", "Estimates")]


def _fmt(x):
    return f"{x:.6g}"


def _leaves(node, prefix=""):
    for key, item in node.items():
        name = f"{prefix}{key}"
        if isinstance(item, dict) and not any(k in item for k in ("unit", "x_unit", "text")):
            yield from _leaves(item, f"{name}.")
        else:
            yield name, item


def markdown_tables(v: dict) -> str:
    out = [BEGIN, "", f"Generated from `Data/Vehicles/{v['id']}.json`. ⚠ = estimate or proxy data; see Notes.", ""]
    for key, title in SECTIONS:
        out += [f"### {title}", "", "| Quantity | Published | SI | Source | Notes |", "|---|---|---|---|---|"]
        for name, q in _leaves(v[key]):
            flag = "⚠ " if q.get("estimate") or q.get("proxy") else ""
            notes = "; ".join(x for x in (f"proxy: {q['proxy']}" if q.get("proxy") else "", q.get("method", ""), q.get("note", "")) if x)
            if "text" in q:
                pub, s = q["text"], ""
            elif "x_unit" in q:
                pub = ", ".join(f"{_fmt(a)} {q['x_unit']}: {_fmt(b)} {q['y_unit']}" for a, b in zip(q["x"], q["y"]))
                s = ""
            else:
                vals = q["values"] if "values" in q else [q["value"]]
                pub = ", ".join(_fmt(x) for x in vals) + f" {q['unit']}"
                dim = UNITS[q["unit"]][0]
                s = "" if q["unit"] == SI_UNIT[dim] else ", ".join(_fmt(to_si(x, q["unit"])) for x in vals) + f" {SI_UNIT[dim]}"
            out.append(f"| {flag}{name} | {pub} | {s} | [{q['source']}] | {notes.replace('|', '/')} |")
        out.append("")
    p = sim_params(v)
    out += ["### Derived sim parameters", "", "What `UDSVehicleDefinition` receives (SI).", "",
            "| Parameter | Value |", "|---|---|"]
    out += [f"| {k} | {_cell(x)} |" for k, x in p.items()]
    out += ["", f"Cross-check: wheel power against coastdown drag predicts {predicted_top_speed(p) * 3.6:.0f} km/h; "
                f"published top speed {_fmt(si(v['performance']['top_speed']) * 3.6)} km/h.", ""]
    out += ["### Sources", "", "| Key | Source | Kind | Accessed |", "|---|---|---|---|"]
    for key, s in v["sources"].items():
        title = f"[{s['title']}]({s['url']})" if s.get("url") else s["title"]
        date = f", {s['date']}" if s.get("date") else ""
        out.append(f"| {key} | {s['publisher']}: {title}{date}{'. ' + s['note'] if s.get('note') else ''} | {s['kind']} | {s['accessed']} |")
    out += ["", "### Gaps", ""] + [f"- `{g['field']}`: {g['note']}" for g in v.get("gaps", [])] + ["", END]
    return "\n".join(out)


def _cell(x) -> str:
    if isinstance(x, list):
        return ", ".join(_fmt(float(v)) for v in x)
    return _fmt(x) if isinstance(x, float) else str(x)


def update_markdown(md_path, v: dict) -> bool:
    """Replaces the generated block in md_path. Returns True if the file changed."""
    md_path = pathlib.Path(md_path)
    text = md_path.read_text(encoding="utf-8")
    start, end = text.find(BEGIN), text.find(END)
    if start < 0 or end < 0:
        raise ValueError(f"{md_path}: generated-block markers not found")
    new = text[:start] + markdown_tables(v) + text[end + len(END):]
    if new != text:
        md_path.write_text(new, encoding="utf-8", newline="\n")
    return new != text


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="*", help="vehicle JSON files (default: every file in Data/Vehicles except the schema)")
    ap.add_argument("--sim", action="store_true", help="print the derived sim parameters")
    ap.add_argument("--markdown", metavar="MD", help="rewrite the generated tables in this reference sheet")
    a = ap.parse_args(argv)
    files = [pathlib.Path(f) for f in a.files] or sorted(p for p in VEHICLES.glob("*.json") if p != SCHEMA)
    failed = False
    for f in files:
        try:
            v = load(f)
        except VehicleError as e:
            failed = True
            print(f"FAIL {f.name}\n  " + "\n  ".join(e.errors))
            continue
        print(f"OK   {f.name}")
        if a.sim:
            for k, x in sim_params(v).items():
                print(f"  {k:20s} {_cell(x)}")
        if a.markdown:
            print(f"  {'updated' if update_markdown(a.markdown, v) else 'unchanged'} {a.markdown}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
