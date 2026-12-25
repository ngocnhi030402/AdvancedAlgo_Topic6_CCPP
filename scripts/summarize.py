"""Makes the tables and figures of the report from the results of run_experiments.

    python scripts/summarize.py

Reads   results/benchmark/*.csv
Writes  Latex_report/generated/NAME.tex    the rows of one table, used in a chapter as \\rows{NAME}
        Latex_report/figures/*.png
Then it lists the numbers in the text of the report, \\kq{NAME}{value}, that no longer match the table NAME.

One map is one sample: the runs from its 10 start cells are averaged first.
"""
import platform
import re
from itertools import combinations
from pathlib import Path

import matplotlib
import numpy as np
import pandas as pd
import scipy
from scipy import stats

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

DIR = Path("results/benchmark")
REPORT = Path("Latex_report")
NAMES = {"stc": "STC", "stc_opt": "STC-Opt", "wavefront": "Wavefront", "wavefront_opt": "Wavefront-Opt",
         "ba_star": "BA*", "ba_star_opt": "BA*-Opt", "naive_dfs": "DFS"}
TYPES = {"room": "phòng", "maze": "mê cung", "city": "thành phố", "warehouse": "kho hàng", "office": "văn phòng",
         "random": "ngẫu nhiên"}
COLOURS = {"stc": "#257de0", "wavefront": "#00a383", "ba_star": "#e8641f", "naive_dfs": "#8a8a8a"}
COSTS = ["length", "turns100", "overlap", "cost", "runtime", "memory"]  # columns made by load()
TURN_COST = 2  # kTurnCost in planners.h

# Pairs of the Wilcoxon test: originals with each other, improved versions with each other, improved with original.
PAIRS = [(a, b) for a, b in combinations(NAMES, 2) if a.endswith("_opt") == b.endswith("_opt")]
PAIRS += [("stc_opt", "stc"), ("wavefront_opt", "wavefront"), ("ba_star_opt", "ba_star")]


# ---- Read the runs

def load(experiment):
    """One row per run. Costs are divided by the number of cells, so that maps of any size can be averaged."""
    runs = pd.read_csv(DIR / f"{experiment}.csv")
    runs["coverage"] = runs.coverage_pct.mask(runs.status == "refused", 0)
    runs["complete"] = (runs.status == "ok") & (runs.coverage_pct == 100)
    runs["length"] = runs.steps / (runs.cells - 1)
    runs["turns100"] = 100 * runs.turns / runs.cells
    runs["overlap"] = runs.overlap_pct
    runs["cost"] = runs.time / runs.cells
    runs["runtime"] = 1e5 * runs.runtime_ms / runs.cells
    runs["memory"] = 1024 * runs.peak_kb / runs.cells
    return runs


def per_map(runs, column):
    """Rows: maps. Columns: algorithms."""
    return runs.pivot_table(index="map", columns="algo", values=column)


def per_type(runs, column):
    """Rows: types of map. Columns: algorithms."""
    means = per_map(runs, column).groupby(runs.groupby("map").type.first()).mean()
    return means.loc[[t for t in TYPES if t in means.index]]


# ---- Write numbers and tables in LaTeX

def write(name, rows):
    text = "".join(" & ".join(row) + " \\\\\n" for row in rows)
    (REPORT / "generated" / f"{name}.tex").write_text(text.replace("BA*", r"\BA{}"), encoding="utf-8")


def number(x, digits=2):
    return "--" if np.isnan(x) else f"{x:.{digits}f}".replace("-", "$-$")


def signed(x):
    return ("$+$" if x >= 0 else "") + number(x, 1)


def thousands(x):
    return f"{x:,.0f}".replace(",", r"\,")


def mean_ci(values, digits=2):
    """Mean and half-width of its 95 % confidence interval."""
    half = stats.t.ppf(0.975, len(values) - 1) * stats.sem(values)
    return number(values.mean(), digits) + r" $\pm$ " + number(half, digits)


def p_value(x, y):
    """Wilcoxon signed-rank test, multiplied by the number of tests (Bonferroni)."""
    p = 1 if (x == y).all() else min(1, stats.wilcoxon(x, y).pvalue * len(PAIRS))
    return "$<$ 0.001" if p < 0.001 else number(p, 3)


# ---- The experiments

def coverage():
    table = per_type(load("coverage"), "coverage")
    write("coverage", [[NAMES[a], *(number(x, 1) for x in table[a])] for a in NAMES])


def cost():
    runs = load("cost")
    # A path that skips cells looks cheap: keep only the maps that every algorithm covers completely.
    keep = runs.groupby("map").complete.transform("all")
    print("cost: left out", *runs[~keep]["map"].unique())
    runs = runs[keep]
    tables = {c: per_map(runs, c) for c in COSTS}
    print(pd.DataFrame({c: tables[c].mean() for c in COSTS}).loc[list(NAMES)].round(2))
    write("cost", [[NAMES[a], *(mean_ci(tables[c][a]) for c in COSTS)] for a in NAMES])

    by_type = {c: per_type(runs, c) for c in COSTS}
    write("time_by_type", [[NAMES[a], *map(number, by_type["cost"][a])] for a in NAMES])
    write("turns_by_type", [[NAMES[a], *map(number, by_type["turns100"][a])] for a in NAMES])
    draw_cost(by_type["cost"])
    original = per_type(load("coverage"), "coverage")
    for t in ("room", "maze"):
        write(f"main_{t}", [[NAMES[a], number(original[a][t], 1), *(number(by_type[c][a][t]) for c in COSTS[:-1])]
                            for a in NAMES])
    compare(tables)
    rank(runs)


def compare(tables):
    """Is A better than B?"""
    rows = []
    for a, b in PAIRS:
        row = [NAMES[a], NAMES[b]]
        for column in ("cost", "turns100"):
            x, y = tables[column][a], tables[column][b]
            change = 100 * (x / y - 1)  # one value per map
            q1, median, q3 = (signed(q) for q in change.quantile([0.25, 0.5, 0.75]))
            row += [f"{median} [{q1}; {q3}]", f"{(x < y).sum()}/{len(x)}", p_value(x, y)]
        rows.append(row)
    write("wilcoxon", rows)

    rows = []
    for a, b in PAIRS[-3:]:
        for column, metric in (("turns100", "số lần quay"), ("length", "độ dài"), ("cost", "chi phí $E$")):
            x, y = tables[column][a], tables[column][b]
            if (x != y).any():
                rows.append([NAMES[a], metric, f"{(x < y).sum()}/{(x == y).sum()}/{(x > y).sum()}",
                             mean_ci(100 * (x / y - 1), 1), p_value(x, y)])
    write("improved", rows)


def rank(runs):
    """Does the ranking change when a turn costs 0, 1, 2 or 5 steps?"""
    rows = []
    for turn_cost in (0, 1, TURN_COST, 5):
        runs = runs.assign(E=(runs.steps + turn_cost * runs.turns) / runs.cells)
        mean = per_map(runs, "E").mean().round(6)
        order = sorted(NAMES, key=mean.get)
        text = NAMES[order[0]]
        for a, b in zip(order, order[1:]):
            text += (" $=$ " if mean[a] == mean[b] else " $<$ ") + NAMES[b]
        rows.append([str(turn_cost), text])
    write("ranking", rows)


def resolution():
    groups = load("resolution").groupby(["scale", "algo"])
    means = groups[["coverage", *COSTS]].mean()
    means[COSTS] = means[COSTS].where(groups.complete.all())  # no costs where a run missed cells
    scales = means.index.levels[0]
    write("resolution", [[f"{s:g}", NAMES[a], number(means.coverage[s, a], 1),
                          *(number(means[c][s, a]) for c in COSTS[:-1])] for s in scales for a in NAMES])
    write("resolution_coverage", [[NAMES[a], *(number(means.coverage[s, a], 1) for s in scales)] for a in NAMES])
    write("resolution_time", [[NAMES[a], *(number(means.cost[s, a]) for s in scales)] for a in NAMES])


def optimal():
    for corridors, runs in load("optimal").groupby("type"):
        rows = []
        for a in NAMES:
            mine = runs[runs.algo == a]
            full = mine[mine.complete]
            length_gap = 100 * (full.steps / full.steps_opt - 1)
            cost_gap = 100 * (full.time / full.time_opt - 1)
            more_turns = (full.turns - full.turns_opt).mean()
            rows.append([NAMES[a], f"{len(full)}/{len(mine)}", number(length_gap.mean(), 1),
                         "--" if full.empty else signed(more_turns), number(cost_gap.mean(), 1), number(cost_gap.max(), 0)])
        write(f"optimal_{corridors}", rows)


def scaling():
    runs = load("scaling")
    maps = runs["map"].unique()
    fig, axes = plt.subplots(2, len(maps), figsize=(11, 7), sharex=True, sharey="row")
    rows = []
    for a in NAMES:
        slopes, largest = {"runtime_ms": [], "peak_kb": []}, []
        for i, m in enumerate(maps):
            mine = runs[(runs.algo == a) & (runs["map"] == m)]
            for ax, key in zip(axes[:, i], slopes):
                ax.loglog(mine.cells, mine[key], "o--" if a.endswith("_opt") else "o-", color=colour(a), lw=1.8, ms=4.5,
                          label=NAMES[a])
                slopes[key].append(number(stats.linregress(np.log(mine.cells), np.log(mine[key])).slope))
            largest.append(thousands(mine.runtime_ms.iloc[-1]))
        rows.append([NAMES[a], *slopes["runtime_ms"], *slopes["peak_kb"], *largest])
    write("scaling", rows)
    write("scaling_n", [[m, thousands(runs[runs["map"] == m].cells.max())] for m in maps])

    n = np.array([4e3, 1e6])
    for row, label in zip(axes, ("thời gian chạy (ms)", "bộ nhớ đỉnh (KB)")):
        lowest = row[0].get_ylim()[0]
        row[0].set_ylabel(label)
        for ax in row:
            ax.loglog(n, lowest * 1.3 * n / n[0], ":", color="#666666", lw=1.5, label="số mũ 1 (tuyến tính)")
            ax.spines[["top", "right"]].set_visible(False)
    for i, m in enumerate(maps):
        axes[0][i].set_title(m, fontsize=10)
        axes[1][i].set_xlabel("số ô tự do n")
    fig.legend(*axes[0][0].get_legend_handles_labels(), frameon=False, ncol=4, loc="upper center")
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(REPORT / "figures/scaling.png", dpi=200)


# ---- Figures, the computer, the check of the text

def colour(algo):
    return COLOURS[algo.removesuffix("_opt")]


def draw_cost(table):
    fig, ax = plt.subplots(figsize=(10, 4))
    x, width = np.arange(len(table)), 0.8 / len(NAMES)
    for i, a in enumerate(NAMES):
        ax.bar(x + i * width, table[a], width * 0.88, label=NAMES[a], color=colour(a),
               hatch="////" if a.endswith("_opt") else None, edgecolor="white", lw=0)
    ax.set_xticks(x + 0.4 - width / 2, [TYPES[t] for t in table.index])
    ax.set_ylabel("chi phí E / n (thấp hơn là tốt hơn)")
    ax.grid(axis="y", color="#e4e4e4", lw=0.8)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, ncol=len(NAMES), loc="upper center", bbox_to_anchor=(0.5, 1.14))
    fig.tight_layout()
    fig.savefig(REPORT / "figures/cost_time.png", dpi=200)


def machine():
    text = (DIR / "machine.txt").read_text().strip().replace(" RAM", "").replace(" build", "")
    # Windows 11 still reports itself as version 10.0; its build numbers start at 22000.
    text = re.sub(r"Windows-10\.0\.(2[2-9]\d{3})", r"Windows 11 (build \1)", text)
    labels = ("CPU", "RAM khả dụng", "Hệ điều hành", "Trình biên dịch", "Chế độ build")
    versions = (f"{platform.python_version()}, numpy {np.__version__}, pandas {pd.__version__}, "
                f"scipy {scipy.__version__}, matplotlib {matplotlib.__version__}")
    write("machine", [*zip(labels, text.split(", ")), ("Python", versions)])


def check_text():
    for chapter in sorted((REPORT / "chapters").glob("*.tex")):
        for i, line in enumerate(chapter.read_text(encoding="utf-8").splitlines(), 1):
            for name, value in re.findall(r"\\kq\{(.*?)\}\{(.*?)\}", "" if line.startswith("%") else line):
                table = (REPORT / "generated" / f"{name}.tex").read_text(encoding="utf-8")
                if not re.search(rf"(?<![\d.,]){re.escape(value)}(?![\d.])", table):
                    print(f"out of date: {chapter}:{i}: {value} is not in the table {name}")


if __name__ == "__main__":
    for folder in ("generated", "figures"):
        (REPORT / folder).mkdir(parents=True, exist_ok=True)
    for make in (machine, coverage, cost, resolution, optimal, scaling, check_text):
        make()
