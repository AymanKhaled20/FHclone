"""Validation report card: compares measured results with cited reference targets.

Input JSON: a list of rows
    {"test": "0-100 km/h", "target": 4.1, "result": 4.18, "tolerance": 0.2, "unit": "s", "source": "..."}
`tolerance` is absolute in the row's unit; use "tolerance_pct" instead for a percentage of the target.

Output: <out>.md (table) and <out>.png (each test's error as a fraction of its tolerance band).
Exit code 1 if any row fails. Physics phases fill in the rows; Phase 7 runs the full suite.

Usage: py -3 Tools/Analysis/report_card.py rows.json --out Saved/ReportCards/911 [--title "911 Carrera"]
"""
import argparse
import json
import pathlib
import sys

# Status and chrome colours from the project's chart palette (status colours always ship with a text label).
GOOD = "#0ca30c"
CRITICAL = "#d03b3b"
SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK_2 = "#52514e"
GRID = "#e6e5e1"
BAND = "#eeede9"


def evaluate(row):
    tol = row["tolerance"] if "tolerance" in row else abs(row["target"]) * row["tolerance_pct"] / 100.0
    err = row["result"] - row["target"]
    return {**row, "tol": tol, "err": err, "norm": err / tol if tol else float("inf"), "pass": abs(err) <= tol}


def write_markdown(rows, out, title):
    passed = sum(r["pass"] for r in rows)
    lines = [f"# {title}", "", f"**{passed}/{len(rows)} passed**", "",
             "| Test | Target | Result | Tolerance | Error | Status | Source |", "|---|---|---|---|---|---|---|"]
    for r in rows:
        u = r.get("unit", "")
        lines.append(f"| {r['test']} | {r['target']:g} {u} | {r['result']:g} {u} | ±{r['tol']:g} {u} | "
                     f"{r['err']:+.3g} {u} | {'✅ PASS' if r['pass'] else '❌ FAIL'} | {r.get('source', '')} |")
    out.with_suffix(".md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_plot(rows, out, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    n = len(rows)
    fig, ax = plt.subplots(figsize=(8, 0.45 * n + 1.4), dpi=150)
    fig.patch.set_facecolor(SURFACE)
    ax.set_facecolor(SURFACE)
    lim = max(2.0, max(min(abs(r["norm"]), 5.0) for r in rows) * 1.15)
    ax.axvspan(-1, 1, color=BAND, zorder=0, label="within tolerance")
    ax.axvline(0, color=INK_2, lw=1, zorder=1)
    for i, r in enumerate(rows):
        y = n - 1 - i
        x = max(-lim * 0.97, min(lim * 0.97, r["norm"]))
        ax.plot([0, x], [y, y], color=GRID, lw=2, zorder=1, solid_capstyle="round")
        ax.scatter([x], [y], s=64, color=GOOD if r["pass"] else CRITICAL, edgecolor=SURFACE, linewidth=2, zorder=3)
        ax.text(lim * 1.02, y, "PASS" if r["pass"] else "FAIL", va="center", fontsize=8, color=INK_2)
    ax.set_yticks(range(n))
    ax.set_yticklabels([r["test"] for r in reversed(rows)], color=INK, fontsize=9)
    ax.set_xlim(-lim, lim)
    ax.set_xlabel("error / tolerance  (inside ±1 = pass)", color=INK_2, fontsize=9)
    ax.tick_params(axis="x", colors=INK_2, labelsize=8)
    ax.tick_params(axis="y", length=0)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.grid(axis="x", color=GRID, lw=0.8, zorder=0)
    ax.set_title(f"{title}: {sum(r['pass'] for r in rows)}/{n} passed", loc="left", color=INK, fontsize=11)
    fig.tight_layout()
    fig.savefig(out.with_suffix(".png"), facecolor=SURFACE)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rows", help="JSON file with result rows")
    ap.add_argument("--out", required=True, help="output path without extension")
    ap.add_argument("--title", default="Report card")
    args = ap.parse_args()

    rows = [evaluate(r) for r in json.loads(pathlib.Path(args.rows).read_text(encoding="utf-8"))]
    if not rows:
        print("no rows")
        return 1
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    write_markdown(rows, out, args.title)
    write_plot(rows, out, args.title)
    failed = [r["test"] for r in rows if not r["pass"]]
    print(f"{len(rows) - len(failed)}/{len(rows)} passed -> {out.with_suffix('.md')}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
