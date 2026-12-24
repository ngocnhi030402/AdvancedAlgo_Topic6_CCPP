"""Summarise results/ba_star_*.csv: print Markdown tables, draw figures.

Usage: python scripts/plot_ba_star_results.py [results_dir]
Needs numpy and matplotlib. STC rows come from results/stc_metrics.csv (same maps).
"""
import csv
import math
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

RES = Path(sys.argv[1] if len(sys.argv) > 1 else "results")
FIG = RES / "figures"
PAPER, OPT = "BA*-Paper", "BA*-Opt"


def rows(name):
    with open(RES / name, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def wilcoxon_less(x, y):
    """One-sided signed-rank test of x < y (normal approximation, tie-corrected).

    Zero differences are dropped. Returns (wins, ties, losses, p)."""
    d = np.asarray(x, float) - np.asarray(y, float)
    wins, ties, losses = int((d < 0).sum()), int((d == 0).sum()), int((d > 0).sum())
    d = d[d != 0]
    n = len(d)
    if n == 0:
        return wins, ties, losses, 1.0
    a = np.abs(d)
    values, counts = np.unique(a, return_counts=True)
    upper = np.cumsum(counts)
    rank_of = dict(zip(values, upper - (counts - 1) / 2))
    w_pos = sum(rank_of[v] for v, s in zip(a, d) if s > 0)
    mean = n * (n + 1) / 4
    var = n * (n + 1) * (2 * n + 1) / 24 - (counts**3 - counts).sum() / 48
    z = (w_pos - mean + 0.5) / math.sqrt(var)
    return wins, ties, losses, 0.5 * math.erfc(-z / math.sqrt(2))


def main():
    FIG.mkdir(parents=True, exist_ok=True)
    data = defaultdict(dict)
    for r in rows("ba_star_metrics.csv") + rows("stc_metrics.csv"):
        data[r["map_name"]][r["algorithm"]] = r
    maps = [m for m in data if PAPER in data[m] and "STC-Opt" in data[m]]
    for m in maps:  # Same map in both files?
        assert len({(r["free_cells"], r["reachable_free_cells"]) for r in data[m].values()}) == 1, m
    print(f"{len(maps)} common maps\n")

    algos = ["STC-DFS", "STC-Opt", PAPER, OPT]
    types = list(dict.fromkeys(data[m][PAPER]["map_type"] for m in maps))
    print("| type | maps | algorithm | reachable coverage % | length/covered | turns/covered | overlap % |")
    print("|---|---|---|---|---|---|---|")
    norm = defaultdict(list)
    for t in types:
        group = [m for m in maps if data[m][PAPER]["map_type"] == t]
        for a in algos:
            rs = [data[m][a] for m in group]
            col = lambda k: np.array([float(r[k]) for r in rs])
            covered = col("covered_cells")
            turns = np.mean(col("turn_count") / covered)
            norm[a].append(turns)
            print(f"| {t} | {len(group)} | {a} | {col('reachable_coverage_pct').mean():.2f} | "
                  f"{np.mean(col('path_length') / covered):.3f} | {turns:.3f} | {col('overlap_pct').mean():.2f} |")

    print("\nBA*-Opt vs BA*-Paper, one-sided Wilcoxon, maps fully covered by both")
    full = [m for m in maps if all(float(data[m][a]["reachable_coverage_pct"]) == 100 for a in (PAPER, OPT))]
    for key in ("path_length", "turn_count", "runtime_ms"):
        x = [float(data[m][OPT][key]) for m in full]
        y = [float(data[m][PAPER][key]) for m in full]
        w, t, l, p = wilcoxon_less(x, y)
        change = 100 * (np.array(x) / np.array(y) - 1)
        print(f"{key}: n={len(full)} W/T/L={w}/{t}/{l} mean={change.mean():+.2f}% "
              f"median={np.median(change):+.2f}% p={p:.3g}")

    fig, ax = plt.subplots(figsize=(9, 4))
    pos = np.arange(len(types))
    for i, a in enumerate(algos):
        ax.bar(pos + (i - 1.5) * 0.2, norm[a], 0.2, label=a)
    ax.set_xticks(pos, types)
    ax.set_ylabel("Turns per covered cell")
    ax.set_title("Turns per covered cell (STC covers fewer cells; see coverage table)")
    ax.legend()
    fig.tight_layout()
    fig.savefig(FIG / "ba_star_turns.png", dpi=150)

    print("\nRuntime scaling, log-log fit")
    fig, ax = plt.subplots(figsize=(7, 4.5))
    scale = rows("ba_star_scaling.csv")
    for kind in ("open", "clutter10"):
        for a in (PAPER, OPT):
            rs = [r for r in scale if r["map_type"] == kind and r["algorithm"] == a]
            n = np.array([float(r["cells"]) for r in rs])
            ms = np.array([float(r["median_runtime_ms"]) for r in rs])
            slope, icpt = np.polyfit(np.log(n), np.log(ms), 1)
            resid = np.log(ms) - (slope * np.log(n) + icpt)
            r2 = 1 - resid.var() / np.log(ms).var()
            print(f"{kind} {a}: N^{slope:.3f} (R2={r2:.4f})")
            ax.loglog(n, ms, "o-" if a == OPT else "s--", label=f"{a}, {kind}: N^{slope:.2f}")
    ax.set_xlabel("Grid cells N")
    ax.set_ylabel("Median runtime (ms)")
    ax.legend()
    ax.grid(True, which="both", alpha=0.3)
    fig.tight_layout()
    fig.savefig(FIG / "ba_star_scaling.png", dpi=150)


if __name__ == "__main__":
    main()
