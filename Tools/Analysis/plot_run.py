"""One-page plot of a telemetry run: speed, g-g diagram, and tyre force against slip.
Engine rpm and tyre temperature panels are added when the run has data in them.

Usage: py -3 Tools/Analysis/plot_run.py <file.dstl | latest> [--out run.png]
"""
from __future__ import annotations

import argparse
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import dstl  # noqa: E402

# Chart palette (light mode): categorical slots in fixed order, text and chrome tokens.
SLOT = ["#2a78d6", "#eb6834", "#1baf7a"]
SURFACE, INK, INK_2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e6e5e1"
AXLES = {"Front": ("FL", "FR"), "Rear": ("RL", "RR")}


def _style(ax, title, xlabel, ylabel):
    ax.set_facecolor(SURFACE)
    ax.set_title(title, loc="left", color=INK, fontsize=10)
    ax.set_xlabel(xlabel, color=INK_2, fontsize=8)
    ax.set_ylabel(ylabel, color=INK_2, fontsize=8)
    ax.tick_params(colors=INK_2, labelsize=7, length=0)
    ax.grid(color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)


def _has(run, names):
    return any(n in run.data and np.abs(run.data[n].to_numpy()).max() > 0 for n in names)


def _scatter_axles(ax, run, xname, yname, scale_x=1.0, every=1):
    for i, (label, corners) in enumerate(AXLES.items()):
        x = np.concatenate([run.data[f"{xname}_{c}"].to_numpy()[::every] for c in corners]) * scale_x
        y = np.concatenate([run.data[f"{yname}_{c}"].to_numpy()[::every] for c in corners]) / 1000.0
        ax.scatter(x, y, s=8, color=SLOT[i], alpha=0.5, linewidths=0, label=label)
    ax.legend(frameon=False, fontsize=8, labelcolor=INK_2, markerscale=1.6)


def plot(run: dstl.Run, out: pathlib.Path) -> pathlib.Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    d = run.data
    t = d["Time"].to_numpy() - d["Time"].iloc[0]
    every = max(1, len(d) // 4000)
    extra = [p for p, ok in (("rpm", _has(run, ["EngineRpm"])),
                             ("temp", _has(run, [f"TyreTempSurface_{w}" for w in "FL FR RL RR".split()])))
             if ok]
    rows = 2 + (1 if extra else 0)
    fig, axes = plt.subplots(rows, 2, figsize=(11, 3.6 * rows), dpi=130)
    fig.patch.set_facecolor(SURFACE)
    axes = np.atleast_2d(axes)

    ax = axes[0, 0]
    ax.plot(t, d["Speed"], color=SLOT[0], lw=2)
    _style(ax, "Speed", "time (s)", "km/h")
    ax.annotate(f"max {d['Speed'].max():.1f} km/h", xy=(t[int(d['Speed'].values.argmax())], d["Speed"].max()),
                xytext=(0, 6), textcoords="offset points", ha="center", fontsize=8, color=INK_2)

    ax = axes[0, 1]
    ax.scatter(d["Ay"][::every], d["Ax"][::every], s=8, color=SLOT[0], alpha=0.4, linewidths=0)
    lim = max(0.5, float(np.nanmax(np.abs(d[["Ax", "Ay"]].to_numpy()))) * 1.1)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    for r in (0.5, 1.0):
        ax.add_patch(plt.Circle((0, 0), r, fill=False, color=GRID, lw=1))
    _style(ax, "g-g diagram", "lateral Ay (g, + right)", "longitudinal Ax (g, + accelerating)")

    ax = axes[1, 0]
    _scatter_axles(ax, run, "SlipRatio", "Fx", every=every)
    _style(ax, "Longitudinal force vs slip ratio", "slip ratio", "Fx (kN)")

    ax = axes[1, 1]
    _scatter_axles(ax, run, "SlipAngle", "Fy", every=every)
    _style(ax, "Lateral force vs slip angle", "slip angle (deg)", "Fy (kN)")

    for i in range(2):
        if i >= len(extra):
            if rows > 2:
                axes[2, i].set_visible(False)
            continue
        ax = axes[2, i]
        if extra[i] == "rpm":
            ax.plot(t, d["EngineRpm"], color=SLOT[0], lw=2)
            _style(ax, "Engine speed", "time (s)", "rpm")
        else:
            for j, (label, corners) in enumerate(AXLES.items()):
                ax.plot(t, d[[f"TyreTempSurface_{c}" for c in corners]].mean(axis=1), color=SLOT[j], lw=2, label=label)
            ax.legend(frameon=False, fontsize=8, labelcolor=INK_2)
            _style(ax, "Tyre surface temperature (axle mean)", "time (s)", "°C")

    name = run.path.name if run.path else run.tag
    fig.suptitle(f"{name}  ·  {len(d)} frames at {run.rate_hz:g} Hz ({run.duration:.2f} s)",
                 x=0.01, ha="left", color=INK, fontsize=11)
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, facecolor=SURFACE)
    plt.close(fig)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", help=".dstl file, or 'latest'")
    ap.add_argument("--out", help="PNG path (default: next to the .dstl)")
    a = ap.parse_args(argv)
    path = dstl.latest() if a.file == "latest" else pathlib.Path(a.file)
    run = dstl.read(path)
    out = plot(run, pathlib.Path(a.out) if a.out else path.with_suffix(".png"))
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
