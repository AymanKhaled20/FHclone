"""Magic Formula 6.1 tyre model in Python: a second implementation to check the C++ one against.

Written from Pacejka, Tyre and Vehicle Dynamics, 3rd ed. (2012), sec. 4.3.2 and appendix 3 (MF 6.1, turn
slip off), not from the C++ source. ISO-W axes: x forward, y left, z up. Not MFeval output: MATLAB is not
available here, so analytic identities (slope at the origin = K, peak = D) back these numbers up in the tests.

Usage:
  py -3 Tools/Analysis/magic_formula.py --reference          # rewrite Data/Tyres/reference/*.csv
  py -3 Tools/Analysis/magic_formula.py --plot out.png [--tir file.tir]
"""
from __future__ import annotations

import argparse
import math
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[2]
TYRES = ROOT / "Data" / "Tyres"
BASELINE = TYRES / "MagicFormula61_Paramerters.tir"
REFERENCE_DIR = TYRES / "reference"

AMU = 10.0
EPS = 1e-9

DEFAULTS = {  # same defaults as FDSMagicFormulaParams for keys a file may leave out
    "LMUV": 0.0, "VXLOW": 1.0, "FZMIN": 0.0, "FZMAX": 1e9, "KPUMIN": -1.0, "KPUMAX": 1.0,
    "ALPMIN": -1.5, "ALPMAX": 1.5, "CAMMIN": -1.0, "CAMMAX": 1.0, "PRESMIN": 0.0, "PRESMAX": 1e9,
}


def parse_tir(text: str) -> dict[str, float]:
    """Numeric KEY = value pairs of a .tir file; string values and comments skipped."""
    out: dict[str, float] = {}
    for line in text.splitlines():
        line = line.split("$", 1)[0].strip()
        if not line or line[0] in "![" or "=" not in line:
            continue
        key, value = (s.strip() for s in line.split("=", 1))
        if not value or value[0] == "'":
            continue
        out[key] = float(value)
    for key, value in DEFAULTS.items():
        out.setdefault(key, value)
    return out


def load_tir(path: pathlib.Path = BASELINE) -> dict[str, float]:
    return parse_tir(path.read_text(encoding="utf-8", errors="replace"))


def _sgn(x: float) -> float:
    return -1.0 if x < 0.0 else 1.0


def _seps(x: float) -> float:
    return -EPS if x < 0.0 else EPS


def _mf_sin(b, c, d, e, x):
    bx = b * x
    return d * math.sin(c * math.atan(bx - e * (bx - math.atan(bx))))


def _mf_cos(b, c, e, x):
    bx = b * x
    return math.cos(c * math.atan(bx - e * (bx - math.atan(bx))))


def evaluate(p: dict[str, float], fz: float, kappa: float, alpha: float, gamma: float = 0.0,
             vx: float = 16.7, pressure: float | None = None) -> dict[str, float]:
    """Steady-state MF 6.1 forces and moments. alpha is the ISO-W slip angle measured from |Vx|."""
    if fz <= 0.0:
        return {k: 0.0 for k in ("Fx", "Fy", "Mz", "My", "Fx0", "Fy0", "Kxk", "Kya", "mux", "muy", "trail")}
    # Clamp to the fitted ranges; outside the load range, evaluate at the limit and scale with the load.
    fz_in = fz
    fz = min(max(fz, p["FZMIN"], 1e-3), p["FZMAX"])
    scale = fz_in / fz
    kappa = min(max(kappa, p["KPUMIN"]), p["KPUMAX"])
    alpha = min(max(alpha, p["ALPMIN"]), p["ALPMAX"])
    gamma = min(max(gamma, p["CAMMIN"]), p["CAMMAX"])
    g = p.get
    r0 = p["UNLOADED_RADIUS"]
    fz0 = p["FNOMIN"] * g("LFZO", 1.0)
    dfz = (fz - fz0) / fz0
    pi_ = min(max(pressure if pressure else p.get("INFLPRES", p["NOMPRES"]), p["PRESMIN"]), p["PRESMAX"])
    dpi = (pi_ - p["NOMPRES"]) / p["NOMPRES"]
    gs = math.sin(gamma)
    a_s = math.tan(alpha)
    v_abs = abs(vx)
    vs = v_abs * math.hypot(kappa, a_s)
    lmux_s = g("LMUX", 1.0) / (1.0 + p["LMUV"] * vs / p["LONGVL"])
    lmuy_s = g("LMUY", 1.0) / (1.0 + p["LMUV"] * vs / p["LONGVL"])
    lmux_p = AMU * lmux_s / (1.0 + (AMU - 1.0) * lmux_s)
    lmuy_p = AMU * lmuy_s / (1.0 + (AMU - 1.0) * lmuy_s)
    vxlow = p["VXLOW"]
    w = 1.0 if v_abs >= vxlow or vxlow <= 0.0 else 0.5 * (1.0 - math.cos(math.pi * v_abs / vxlow))

    # Pure longitudinal
    cx = p["PCX1"] * g("LCX", 1.0)
    mux = (p["PDX1"] + p["PDX2"] * dfz) * (1 + p["PPX3"] * dpi + p["PPX4"] * dpi ** 2) * (1 - p["PDX3"] * gs ** 2) * lmux_s
    dx = mux * fz
    kxk = fz * (p["PKX1"] + p["PKX2"] * dfz) * math.exp(p["PKX3"] * dfz) * (1 + p["PPX1"] * dpi + p["PPX2"] * dpi ** 2) * g("LKX", 1.0)
    bx = kxk / (cx * dx + _seps(cx * dx))
    shx = (p["PHX1"] + p["PHX2"] * dfz) * g("LHX", 1.0) * w
    svx = fz * (p["PVX1"] + p["PVX2"] * dfz) * g("LVX", 1.0) * lmux_p * w

    def fx_pure(k):
        kx = k + shx
        ex = min((p["PEX1"] + p["PEX2"] * dfz + p["PEX3"] * dfz ** 2) * (1 - p["PEX4"] * _sgn(kx)) * g("LEX", 1.0), 1.0)
        return _mf_sin(bx, cx, dx, ex, kx) + svx

    def gxa(k):
        bxa = (p["RBX1"] + p["RBX3"] * gs ** 2) * math.cos(math.atan(p["RBX2"] * k)) * g("LXAL", 1.0)
        exa = min(p["REX1"] + p["REX2"] * dfz, 1.0)
        return _mf_cos(bxa, p["RCX1"], exa, a_s + p["RHX1"]) / _mf_cos(bxa, p["RCX1"], exa, p["RHX1"])

    fx0 = fx_pure(kappa)
    fx = gxa(kappa) * fx0

    # Pure lateral, at a given camber
    def lateral(gsl):
        kya = (p["PKY1"] * fz0 * (1 + p["PPY1"] * dpi) * (1 - p["PKY3"] * abs(gsl))
               * math.sin(p["PKY4"] * math.atan((fz / fz0) / ((p["PKY2"] + p["PKY5"] * gsl ** 2) * (1 + p["PPY2"] * dpi))))
               * g("LKY", 1.0))
        svyg = fz * (p["PVY3"] + p["PVY4"] * dfz) * gsl * g("LKYC", 1.0) * lmuy_p * w
        kyg0 = fz * (p["PKY6"] + p["PKY7"] * dfz) * (1 + p["PPY5"] * dpi) * g("LKYC", 1.0)
        shy = ((p["PHY1"] + p["PHY2"] * dfz) * g("LHY", 1.0) + (kyg0 * gsl - svyg) / (kya + _seps(kya))) * w
        svy = fz * (p["PVY1"] + p["PVY2"] * dfz) * g("LVY", 1.0) * lmuy_p * w + svyg
        cy = p["PCY1"] * g("LCY", 1.0)
        muy = (p["PDY1"] + p["PDY2"] * dfz) * (1 + p["PPY3"] * dpi + p["PPY4"] * dpi ** 2) * (1 - p["PDY3"] * gsl ** 2) * lmuy_s
        dy = muy * fz
        by = kya / (cy * dy + _seps(cy * dy))
        ay = a_s + shy
        ey = min((p["PEY1"] + p["PEY2"] * dfz) * (1 + p["PEY5"] * gsl ** 2 - (p["PEY3"] + p["PEY4"] * gsl) * _sgn(ay)) * g("LEY", 1.0), 1.0)
        return {"Fy0": _mf_sin(by, cy, dy, ey, ay) + svy, "Kya": kya, "By": by, "Cy": cy, "SHy": shy, "SVy": svy, "muy": muy}

    def gyk(gsl):
        byk = (p["RBY1"] + p["RBY4"] * gsl ** 2) * math.cos(math.atan(p["RBY2"] * (a_s - p["RBY3"]))) * g("LYKA", 1.0)
        eyk = min(p["REY1"] + p["REY2"] * dfz, 1.0)
        shyk = p["RHY1"] + p["RHY2"] * dfz
        return _mf_cos(byk, p["RCY1"], eyk, kappa + shyk) / _mf_cos(byk, p["RCY1"], eyk, shyk)

    lat = lateral(gs)
    dvyk = lat["muy"] * fz * (p["RVY1"] + p["RVY2"] * dfz + p["RVY3"] * gs) * math.cos(math.atan(p["RVY4"] * a_s))
    svyk = dvyk * math.sin(p["RVY5"] * math.atan(p["RVY6"] * kappa)) * g("LVYKA", 1.0) * w
    fy = gyk(gs) * lat["Fy0"] + svyk

    # Rolling resistance moment, as a magnitude
    vr = vx / p["LONGVL"]
    my = max(r0 * fz0 * g("LMY", 1.0)
             * (p["QSY1"] + p["QSY2"] * fx / fz0 + p["QSY3"] * abs(vr) + p["QSY4"] * vr ** 4
                + (p["QSY5"] + p["QSY6"] * fz / fz0) * gamma ** 2)
             * (fz / fz0) ** p["QSY7"] * (pi_ / p["NOMPRES"]) ** p["QSY8"], 0.0)

    # Aligning moment
    sgn_vx = _sgn(vx)
    cos_a = math.cos(alpha)
    kya_p = lat["Kya"] + _seps(lat["Kya"])
    sht = p["QHZ1"] + p["QHZ2"] * dfz + (p["QHZ3"] + p["QHZ4"] * dfz) * gs
    shf = lat["SHy"] + lat["SVy"] / kya_p
    at = a_s + sht
    ar = a_s + shf
    kk = (kxk / kya_p) ** 2 * kappa ** 2
    at_eq = math.sqrt(at ** 2 + kk) * _sgn(at)
    ar_eq = math.sqrt(ar ** 2 + kk) * _sgn(ar)
    bt = (p["QBZ1"] + p["QBZ2"] * dfz + p["QBZ3"] * dfz ** 2) * (1 + p["QBZ4"] * gs + p["QBZ5"] * abs(gs)) * g("LKY", 1.0) / lmuy_s
    ct = p["QCZ1"]
    dt = (fz * (r0 / fz0) * (p["QDZ1"] + p["QDZ2"] * dfz) * (1 - p["PPZ1"] * dpi) * g("LTR", 1.0) * sgn_vx
          * (1 + p["QDZ3"] * abs(gs) + p["QDZ4"] * gs ** 2))
    et = min((p["QEZ1"] + p["QEZ2"] * dfz + p["QEZ3"] * dfz ** 2) * (1 + (p["QEZ4"] + p["QEZ5"] * gs) * (2 / math.pi) * math.atan(bt * ct * at)), 1.0)
    br = p["QBZ9"] * g("LKY", 1.0) / lmuy_s + p["QBZ10"] * lat["By"] * lat["Cy"]
    dr = (fz * r0 * ((p["QDZ6"] + p["QDZ7"] * dfz) * g("LRES", 1.0)
                     + ((p["QDZ8"] + p["QDZ9"] * dfz) * (1 + p["PPZ2"] * dpi) + (p["QDZ10"] + p["QDZ11"] * dfz) * abs(gs)) * gs * g("LKZC", 1.0))
          * lmuy_s * sgn_vx * cos_a)
    trail = dt * _mf_cos(bt, ct, et, at_eq) * cos_a
    mzr = dr * math.cos(math.atan(br * ar_eq))
    fy_prime = gyk(0.0) * lateral(0.0)["Fy0"]
    s = r0 * (p["SSZ1"] + p["SSZ2"] * fy / fz0 + (p["SSZ3"] + p["SSZ4"] * dfz) * gs) * g("LS", 1.0)
    mz = -trail * fy_prime + mzr + s * fx

    return {"Fx": fx * scale, "Fy": fy * scale, "Mz": mz * scale, "My": my * scale, "Fx0": fx0 * scale,
            "Fy0": lat["Fy0"] * scale, "Kxk": kxk * scale, "Kya": lat["Kya"] * scale,
            "mux": mux, "muy": lat["muy"], "trail": trail}



def relaxation(p: dict[str, float], fz: float, pressure: float | None = None) -> dict[str, float]:
    """Carcass stiffness Cx, Cy (N/m, MF 6.1 [STRUCTURAL], as in MFeval) and relaxation lengths sigma = K / C (m)."""
    r = evaluate(p, fz, 0.0, 0.0, pressure=pressure)
    fz_e = min(max(fz, p["FZMIN"], 1e-3), p["FZMAX"])
    fz0 = p["FNOMIN"] * p.get("LFZO", 1.0)
    dfz = (fz_e - fz0) / fz0
    pi_ = min(max(pressure if pressure else p.get("INFLPRES", p["NOMPRES"]), p["PRESMIN"]), p["PRESMAX"])
    dpi = (pi_ - p["NOMPRES"]) / p["NOMPRES"]
    g = p.get
    cx = g("LONGITUDINAL_STIFFNESS", 0.0) * (1 + g("PCFX1", 0.0) * dfz + g("PCFX2", 0.0) * dfz ** 2) * (1 + g("PCFX3", 0.0) * dpi)
    cy = g("LATERAL_STIFFNESS", 0.0) * (1 + g("PCFY1", 0.0) * dfz + g("PCFY2", 0.0) * dfz ** 2) * (1 + g("PCFY3", 0.0) * dpi)
    kxk, kya = abs(r["Kxk"]), abs(r["Kya"])
    return {"Kxk": kxk, "Kya": kya, "Cx": cx, "Cy": cy,
            "sigma_x": kxk / cx if cx > 0 else 0.0, "sigma_y": kya / cy if cy > 0 else 0.0}

# Reference grid: loads, slips and speeds that cover pure, combined, both signs, and the low-speed fade.
def reference_cases() -> list[dict[str, float]]:
    cases = []
    for fz in (2000.0, 4000.0, 6752.0, 9000.0, 13504.0):
        for kappa in (-0.5, -0.12, -0.05, -0.01, 0.0, 0.01, 0.05, 0.12, 0.5):
            for alpha_deg in (-12.0, -5.0, -1.0, 0.0, 1.0, 5.0, 12.0):
                cases.append({"Fz": fz, "kappa": kappa, "alpha": math.radians(alpha_deg), "gamma": 0.0, "Vx": 20.0})
    for gamma_deg in (-3.0, 3.0):
        for alpha_deg in (-5.0, 0.0, 5.0):
            cases.append({"Fz": 6752.0, "kappa": 0.05, "alpha": math.radians(alpha_deg), "gamma": math.radians(gamma_deg), "Vx": 20.0})
    for fz, kappa, alpha_deg in ((24000.0, 0.05, 3.0), (6752.0, 2.0, 0.0), (6752.0, 0.0, 70.0)):  # beyond FZMAX, KPUMAX, ALPMAX
        cases.append({"Fz": fz, "kappa": kappa, "alpha": math.radians(alpha_deg), "gamma": 0.0, "Vx": 20.0})
    for vx in (0.0, 0.5, 40.0, -10.0):
        cases.append({"Fz": 6752.0, "kappa": 0.05, "alpha": math.radians(3.0), "gamma": 0.0, "Vx": vx})
    return cases


COLUMNS = ("Fz", "kappa", "alpha", "gamma", "Vx", "Fx", "Fy", "Mz", "My")


def reference_rows(tir: pathlib.Path) -> list[dict[str, float]]:
    p = load_tir(tir)
    rows = []
    for c in reference_cases():
        r = evaluate(p, c["Fz"], c["kappa"], c["alpha"], c["gamma"], c["Vx"])
        rows.append({**c, **{k: r[k] for k in ("Fx", "Fy", "Mz", "My")}})
    return rows


def reference_text(tir: pathlib.Path) -> str:
    lines = [f"# Tools/Analysis/magic_formula.py on {tir.relative_to(ROOT).as_posix()}. Do not edit: run --reference.",
             "# ISO-W axes; alpha, gamma in rad; forces N; moments N*m; My is a magnitude.",
             ",".join(COLUMNS)]
    for row in reference_rows(tir):
        lines.append(",".join(f"{row[c]:.10g}" for c in COLUMNS))
    return "\n".join(lines) + "\n"


def reference_path(tir: pathlib.Path) -> pathlib.Path:
    return REFERENCE_DIR / (tir.stem + ".csv")


def write_references() -> list[pathlib.Path]:
    REFERENCE_DIR.mkdir(parents=True, exist_ok=True)
    written = []
    for tir in sorted(TYRES.glob("*.tir")):
        path = reference_path(tir)
        path.write_text(reference_text(tir), encoding="utf-8", newline="\n")
        written.append(path)
    return written


def plot(tir: pathlib.Path, out: pathlib.Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    surface, ink, ink2, grid = "#fcfcfb", "#0b0b0b", "#52514e", "#e6e5e1"
    slots = ["#2a78d6", "#eb6834", "#1baf7a", "#8c5bd6"]
    p = load_tir(tir)
    fz0 = p["FNOMIN"]
    loads = [0.5 * fz0, fz0, 1.5 * fz0, 2.0 * fz0]

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.8), facecolor=surface)
    for ax, title, xl, yl in zip(axes, ("Fx against slip ratio (alpha = 0)", "Fy against slip angle (kappa = 0)",
                                        "Friction ellipse at Fz0 (kappa sweep per alpha)"),
                                 ("slip ratio", "slip angle (deg)", "Fx / Fz"), ("Fx / Fz", "-Fy / Fz", "-Fy / Fz")):
        ax.set_facecolor(surface)
        ax.set_title(title, loc="left", color=ink, fontsize=10)
        ax.set_xlabel(xl, color=ink2, fontsize=8)
        ax.set_ylabel(yl, color=ink2, fontsize=8)
        ax.tick_params(colors=ink2, labelsize=7, length=0)
        ax.grid(color=grid, lw=0.6)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(grid)

    kap = np.linspace(-0.6, 0.6, 601)
    alp = np.linspace(-20, 20, 401)
    for i, fz in enumerate(loads):
        label = f"Fz {fz / 1000:.1f} kN"
        axes[0].plot(kap, [evaluate(p, fz, k, 0.0)["Fx"] / fz for k in kap], color=slots[i], lw=2, label=label)
        axes[1].plot(alp, [-evaluate(p, fz, 0.0, math.radians(a))["Fy"] / fz for a in alp], color=slots[i], lw=2, label=label)
    kap_e = np.linspace(-0.5, 0.5, 201)
    for i, a in enumerate((2.0, 5.0, 8.0, 12.0)):
        pts = [evaluate(p, fz0, k, math.radians(a)) for k in kap_e]
        axes[2].plot([q["Fx"] / fz0 for q in pts], [-q["Fy"] / fz0 for q in pts], color=slots[i], lw=2, label=f"alpha {a:.0f} deg")
    for ax in axes:
        ax.legend(fontsize=7, frameon=False, labelcolor=ink2)
    axes[2].set_aspect("equal", adjustable="datalim")
    fig.suptitle(f"MF 6.1: {tir.name}", x=0.01, ha="left", color=ink, fontsize=11)
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130, facecolor=surface)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--reference", action="store_true", help="rewrite the reference points for every Data/Tyres/*.tir")
    ap.add_argument("--plot", type=pathlib.Path, help="write a Fx/Fy/ellipse plot to this PNG")
    ap.add_argument("--tir", type=pathlib.Path, default=BASELINE)
    args = ap.parse_args()
    if args.reference:
        for path in write_references():
            print(f"wrote {path.relative_to(ROOT)}")
    if args.plot:
        plot(args.tir, args.plot)
        print(f"wrote {args.plot}")


if __name__ == "__main__":
    main()
