"""Validates Data/Surfaces/surfaces.json with the same rules as the C++ loader (DS::ParseSurfaces), so a bad
edit is caught before the editor import. Usage: py -3 Tools/Analysis/validate_surfaces.py [path]
"""
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SURFACES = ROOT / "Data" / "Surfaces" / "surfaces.json"

# key -> (low, high); mirrors Source/DriveSimPhysics/Private/Sim/Tyre/DSSurfaceLoader.cpp.
RANGES = {
    "mu": (0.0, 2.0), "muX": (0.0, 2.0), "muY": (0.0, 2.0),
    "muWet": (0.0, 2.0), "muWetX": (0.0, 2.0), "muWetY": (0.0, 2.0),
    "rollingResistance": (0.0, 0.5),
    "sinkage": (0.0, 1.0),
    "waterDepthCapacity": (0.0, 0.1),
}
ROUGHNESS_RANGES = {"amplitude": (0.0, 0.1), "wavelength": (0.01, 100.0)}


def _number(errors, where, obj, key, lo, hi):
    if key not in obj:
        return None
    v = obj[key]
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        errors.append(f"{where}: '{key}' is not a number")
        return None
    if not lo <= v <= hi:
        errors.append(f"{where}: '{key}' = {v} is outside [{lo}, {hi}]")
    return v


def _pair(errors, where, s, key):
    both = key in s
    x, y = f"{key}X" in s, f"{key}Y" in s
    if not both and not (x and y):
        errors.append(f"{where}: missing '{key}'")


def validate(data) -> list[str]:
    errors = []
    surfaces = data.get("surfaces") if isinstance(data, dict) else None
    if not isinstance(surfaces, list) or not surfaces:
        return ["no 'surfaces' list"]
    seen = set()
    for i, s in enumerate(surfaces):
        if not isinstance(s, dict):
            errors.append(f"surface {i}: not an object")
            continue
        sid = s.get("id")
        if not isinstance(sid, str) or not sid:
            errors.append(f"surface {i}: missing 'id'")
            continue
        if sid in seen:
            errors.append(f"duplicate id '{sid}'")
        seen.add(sid)
        for key, (lo, hi) in RANGES.items():
            _number(errors, sid, s, key, lo, hi)
        _pair(errors, sid, s, "mu")
        _pair(errors, sid, s, "muWet")
        if "rollingResistance" not in s:
            errors.append(f"{sid}: missing 'rollingResistance'")
        rough = s.get("roughness")
        if rough is not None:
            if not isinstance(rough, dict):
                errors.append(f"{sid}: 'roughness' is not an object")
            else:
                for key, (lo, hi) in ROUGHNESS_RANGES.items():
                    _number(errors, f"{sid}: roughness", rough, key, lo, hi)
    return errors


def load(path=SURFACES) -> dict:
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    errors = validate(data)
    if errors:
        raise ValueError(f"{path}: " + "; ".join(errors))
    return data


def ids(data) -> list[str]:
    return [s["id"] for s in data["surfaces"]]


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    path = pathlib.Path(argv[0]) if argv else SURFACES
    with open(path, encoding="utf-8") as f:
        errors = validate(json.load(f))
    for e in errors:
        print(f"ERROR {e}")
    if not errors:
        print(f"OK {path} ({len(ids(json.load(open(path, encoding='utf-8'))))} surfaces)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
