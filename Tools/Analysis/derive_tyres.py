"""Per-axle hero-car .tir files, derived from the MF 6.1 baseline (Data/Tyres/SOURCES.md).

The tyre sizes come from Data/Vehicles/<car>.json. The baseline's dimensions are replaced, and FNOMIN is scaled
with the section width; every Magic Formula coefficient is kept, and the lambda scaling factors set in LAMBDAS
are the only tuning (Docs/Physics/04-tyres.md).

Usage: py -3 Tools/Analysis/derive_tyres.py           # rewrite the derived files
       py -3 Tools/Analysis/derive_tyres.py --check   # exit 1 if they are stale
"""
from __future__ import annotations

import argparse
import pathlib
import re
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import magic_formula as mf  # noqa: E402
import validate_vehicle as vv  # noqa: E402

CAR = vv.VEHICLES / "porsche_911_carrera_992_2.json"
INCH = 0.0254

# Lambda scaling factors per axle, tuned against the car's cited targets (empty: baseline grip).
# LMUY: the sim's 200 ft limit skidpad (DriveSim.Sim.Skidpad, warm tyres) gives 0.983 g at 1.0 against the cited
# 1.10 g (Carrera T proxy); both axles alike keeps the balance. Still within 5 % on the Phase 5.1 suspension.
# LMUX stays 1.0: it gives the published 0-100 km/h within 3 % (Phase 4 report card). 1.3, tried against the 60-0 mph
# stop, makes the launch 3.83 s against 4.1 s; that stop's shortfall is the driver's (no ABS), not the tyre's.
LAMBDAS: dict[str, dict[str, float]] = {"front": {"LMUY": 1.12}, "rear": {"LMUY": 1.12}}


def file_name(axle: str, size: str) -> str:
    m = re.match(r"^(\d{3})/(\d{2}) Z?R ?(\d{2})$", size)
    return f"perf_{axle}_{m.group(1)}_{m.group(2)}R{m.group(3)}.tir"


def _set(text: str, key: str, value: float) -> str:
    pattern = re.compile(rf"^({re.escape(key)}\s*=\s*)(\S+)", re.M)
    if not pattern.search(text):
        raise KeyError(f"{key} not in the baseline")
    return pattern.sub(lambda m: m.group(1) + f"{value:.6g}", text, count=1)


def derive(axle: str, car: dict, baseline_text: str) -> tuple[str, str]:
    tyre = car["tyres"][axle]
    size = tyre["size"]["text"]
    radius, width = vv.tyre_radius(size)
    m = re.match(r"^(\d{3})/(\d{2}) Z?R ?(\d{2})$", size)
    aspect, rim_in = int(m.group(2)) / 100.0, int(m.group(3))
    base = mf.parse_tir(baseline_text)

    values = {
        "UNLOADED_RADIUS": radius,
        "WIDTH": width,
        "ASPECT_RATIO": aspect,
        "RIM_RADIUS": rim_in * INCH / 2.0,
        "RIM_WIDTH": tyre["rim_width"]["value"] * INCH,
        "FNOMIN": base["FNOMIN"] * width / base["WIDTH"],
        **LAMBDAS[axle],
    }
    text = baseline_text
    for key, value in values.items():
        text = _set(text, key, value)
    note = (f"$ {axle} {size} for {CAR.name}: derived from {mf.BASELINE.name} by Tools/Analysis/derive_tyres.py.\n"
            f"$ Dimensions from the tyre size, FNOMIN scaled with section width; do not hand-edit.\n")
    first, rest = text.split("\n", 1)
    return file_name(axle, size), first + "\n" + note + rest


def build() -> dict[pathlib.Path, str]:
    car = vv.load(CAR)
    baseline = mf.BASELINE.read_text(encoding="utf-8", errors="replace")
    out = {}
    for axle in ("front", "rear"):
        name, text = derive(axle, car, baseline)
        out[mf.TYRES / name] = text
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    stale = []
    for path, text in build().items():
        current = path.read_text(encoding="utf-8", errors="replace") if path.exists() else None
        if current is not None and current.replace("\r\n", "\n") == text.replace("\r\n", "\n"):
            continue
        if args.check:
            stale.append(path.name)
        else:
            path.write_bytes(text.encode("utf-8"))
            print(f"wrote {path.relative_to(mf.ROOT)}")
    if stale:
        print("stale: " + ", ".join(stale) + " (run py -3 Tools/Analysis/derive_tyres.py)")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
