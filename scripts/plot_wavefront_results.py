"""Thống kê và hình cho phần Wavefront, từ các CSV do bench_wavefront sinh ra.

    python scripts/plot_wavefront_results.py [results_dir]

Sinh results/wavefront_summary.md (mọi con số dùng trong báo cáo) và 3 hình results/figures/wavefront_*.png.
"""
import csv
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import wilcoxon

RES = sys.argv[1] if len(sys.argv) > 1 else "results"
FIG = os.path.join(RES, "figures")
os.makedirs(FIG, exist_ok=True)
MUTED = "#666666"
COLOR = {"Wavefront": "#257de0", "Wavefront-Opt": "#f47230"}
METRICS = {"steps": "Độ dài", "turns": "Số lần quay", "time": "E = L + 2 Turns"}
plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "axes.titlelocation": "left", "axes.grid": True,
                     "grid.color": "#e4e4e4", "grid.linewidth": 0.6, "axes.axisbelow": True, "axes.spines.top": False,
                     "axes.spines.right": False, "legend.frameon": False, "savefig.dpi": 200, "savefig.bbox": "tight"})


def load(name):
    with open(os.path.join(RES, f"wavefront_{name}.csv"), encoding="utf-8") as f:
        return list(csv.DictReader(f))


def unique(items):
    return list(dict.fromkeys(items))


md = ["# Số liệu Wavefront", "", "Metric lấy từ `measure()`: quay đầu = 2 lần quay, E = số bước + 2 x số lần quay.", ""]

# ---- 1. Bản đồ báo cáo: median 30 ô xuất phát cho mỗi bản đồ
rows = load("metrics")
maps = unique(r["map"] for r in rows)
base = {r["map"]: r["base"] for r in rows}
values = defaultdict(list)
for r in rows:
    for k in ("steps", "turns", "time", "overlap_pct", "dead_ends", "cells"):
        values[r["map"], r["variant"], k].append(float(r[k]))
med = lambda m, v, k: np.median(values[m, v, k])
iqr = lambda m, v, k: "{:.0f}–{:.0f}".format(*np.percentile(values[m, v, k], [25, 75]))
assert all(float(r["coverage_pct"]) == 100 for r in rows)
md += [f"{len(rows)} lượt chạy, tất cả phủ 100% vùng tới được.", "", "## Từng bản đồ (median [IQR] của 30 ô xuất phát)", "",
       "| Bản đồ | n | Biến thể | Độ dài | Số lần quay | Overlap % | E | Số lần kẹt |", "|---|---:|---|---:|---:|---:|---:|---:|"]
for m in maps:
    for v in COLOR:
        md.append(f"| {m} | {med(m, v, 'cells'):.0f} | {v} | " + " | ".join(
            [f"{med(m, v, k):.0f} [{iqr(m, v, k)}]" for k in ("steps", "turns")] + [f"{med(m, v, 'overlap_pct'):.1f}",
             f"{med(m, v, 'time'):.0f} [{iqr(m, v, 'time')}]", f"{med(m, v, 'dead_ends'):.0f}"]) + " |")

md += ["", "## So với Wavefront (theo cặp trên cùng bản đồ)", "",
       "`p`: Wilcoxon signed-rank hai phía trên log tỉ số, chưa hiệu chỉnh. `p Holm`: hiệu chỉnh cho cả bảng.",
       "`p 7 gốc`: gộp các độ phân giải của cùng một bản đồ gốc trước khi kiểm định.", "",
       "| Biến thể | Metric | Thắng/Hoà/Thua | TB % | Median % | Nhỏ nhất % | Lớn nhất % | p | p Holm | p 7 gốc |",
       "|---|---|---|---:|---:|---:|---:|---:|---:|---:|"]
tests = []
for v in ("Wavefront-Opt", "TieStraight", "Chamfer", "NoWave"):
    for k, label in METRICS.items():
        d = np.log([med(m, v, k) / med(m, "Wavefront", k) for m in maps])
        groups = [np.mean([x for x, m in zip(d, maps) if base[m] == b]) for b in unique(base.values())]
        tests.append([v, label, d, wilcoxon(d).pvalue, wilcoxon(groups).pvalue])
holm, running = {}, 0.0
for rank, i in enumerate(np.argsort([t[3] for t in tests])):
    running = max(running, min(1.0, tests[i][3] * (len(tests) - rank)))
    holm[i] = running
for i, (v, label, d, p, p7) in enumerate(tests):
    pct = 100 * np.expm1(d)
    md.append(f"| {v} | {label} | {np.sum(d < 0)}/{np.sum(d == 0)}/{np.sum(d > 0)} | {pct.mean():+.1f} | {np.median(pct):+.1f} | "
              f"{pct.min():+.1f} | {pct.max():+.1f} | {p:.2g} | {holm[i]:.2g} | {p7:.2g} |")
md += ["", "| Bản đồ | Độ dài % | Số lần quay % | E % |", "|---|---:|---:|---:|"]
for i, m in enumerate(maps):
    md.append(f"| {m} | " + " | ".join(f"{100 * np.expm1(tests[j][2][i]):+.1f}" for j in range(3)) + " |")

# ---- 2. Độ nhạy turn_weight trên maps/dev
tune = defaultdict(list)
rows = load("tuning")
for r in rows:
    tune[r["map"], float(r["turn_weight"])].append([float(r[k]) for k in METRICS])
dev, weights = unique(r["map"] for r in rows), unique(float(r["turn_weight"]) for r in rows)
rel = {m: np.array([np.median(tune[m, w], axis=0) for w in weights]) for m in dev}
md += ["", "## Độ nhạy turn_weight trên maps/dev (median 30 ô xuất phát, độ dài / số lần quay / E)", "",
       "| Bản đồ | " + " | ".join(f"w={w:g}" for w in weights) + " |", "|---|" + "---:|" * len(weights)]
for m in dev:
    md.append(f"| {m} | " + " | ".join("/".join(f"{x:.0f}" for x in row) for row in rel[m]) + " |")
md.append("| E so với w=0, trung bình 8 bản đồ | " + " | ".join(
    f"{np.mean([100 * (rel[m][i, 2] / rel[m][0, 2] - 1) for m in dev]):+.1f}%" for i in range(len(weights))) + " |")

fig, axes = plt.subplots(2, 4, figsize=(11, 5), sharex=True)
for ax, m in zip(axes.flat, dev):
    for k, (label, c, mk) in enumerate((("độ dài", "#257de0", "o"), ("số lần quay", "#f47230", "s"), ("E", "#191919", "^"))):
        ax.plot(range(len(weights)), 100 * rel[m][:, k] / rel[m][0, k], marker=mk, ms=4, lw=1.5, color=c, label=label)
    ax.axvline(weights.index(1.9) + 0.5, color=MUTED, lw=1, ls=":")
    ax.set_xticks(range(len(weights)), [f"{w:g}" for w in weights], fontsize=7.5)
    ax.set_title(m)
for ax in axes[:, 0]:
    ax.set_ylabel("w = 0 là 100")
for ax in axes[1]:
    ax.set_xlabel("turn_weight")
fig.legend(*axes[0, 0].get_legend_handles_labels(), ncol=3, loc="upper center", bbox_to_anchor=(0.5, 1.05))
fig.tight_layout()
fig.savefig(os.path.join(FIG, "wavefront_tuning.png"))
plt.close(fig)

# ---- 3. Optimality gap
gap = load("gap")
md += ["", "## Optimality gap về độ dài", "", "| Instance | n | OPT | Wavefront | Wavefront-Opt |", "|---|---:|---:|---:|---:|"]
for r in gap:
    if r["group"] == "named":
        md.append(f"| {r['instance']} | {r['cells']} | {r['opt']} | " + " | ".join(
            f"{r[k]} ({100 * (int(r[k]) / int(r['opt']) - 1):.1f}%)" for k in ("wavefront", "wavefront_opt")) + " |")
for k in ("wavefront", "wavefront_opt"):
    g = np.array([100 * (int(r[k]) / int(r["opt"]) - 1) for r in gap if r["group"] == "window"])
    md.append(f"\n{len(g)} cửa sổ 5x5, {k}: tối ưu {np.sum(g == 0)}, gap trung bình {g.mean():.1f}%, lớn nhất {g.max():.1f}%")

# ---- 4. Thời gian chạy
fam = defaultdict(list)
for r in load("scaling"):
    fam[r["family"], r["variant"]].append(r)
families = unique(f for f, _ in fam)
md += ["", "## Thời gian chạy (trung vị 30 lần đo)", "",
       "| Họ | Biến thể | Số mũ | R² | ms ở 512x512 [IQR] | Lan sóng / quét / thoát kẹt % (512) | Ô BFS thoát kẹt / n ở 32..512 |",
       "|---|---|---:|---:|---:|---:|---|"]
fig, axes = plt.subplots(2, 3, figsize=(10.5, 6.2))
for ax, f in zip(axes.flat, families):
    for (v, c), mk in zip(COLOR.items(), "os"):
        rs = fam[f, v]
        n, t = (np.array([float(r[k]) for r in rs]) for k in ("cells", "runtime_ms"))
        slope, b = np.polyfit(np.log(n), np.log(t), 1)
        r2 = 1 - np.sum((np.log(t) - slope * np.log(n) - b) ** 2) / np.sum((np.log(t) - np.log(t).mean()) ** 2)
        phase = np.array([float(rs[-1][k]) for k in ("wave_ms", "sweep_ms", "relocation_ms")])
        md.append(f"| {f} | {v} | {slope:.2f} | {r2:.4f} | {t[-1]:.1f} [{float(rs[-1]['runtime_q1']):.1f}–{float(rs[-1]['runtime_q3']):.1f}] | "
                  + " / ".join(f"{x:.0f}" for x in 100 * phase / phase.sum()) + " | "
                  + ", ".join(f"{float(r['relocation_expanded']) / x:.2f}" for r, x in zip(rs, n)) + " |")
        ax.loglog(n, t, marker=mk, ms=5, lw=1.6, color=c, mec="white", label=f"{v} (số mũ {slope:.2f})")
    ref = np.array([3e2, 3e5])
    ax.loglog(ref, ref * 2.4e-5, "--", color=MUTED, lw=1, label="$n$")
    ax.loglog(ref, 0.012 * (ref / 3e2) ** 1.5 * np.log(ref) / np.log(3e2), ":", color=MUTED, lw=1.2, label="$n^{1.5}\\log n$ (cận trên)")
    ax.set(xlim=(2e2, 5e5), ylim=(4e-3, 3e4), title=f, xlabel="n (ô đến được)")
    ax.legend(fontsize=7.5, loc="upper left")
for ax in axes[:, 0]:
    ax.set_ylabel("thời gian chạy (ms)")
ax, left, y = axes[1, 2], np.zeros(len(families)), np.arange(len(families))[::-1]
for k, label, c in (("wave_ms", "lan sóng", "#257de0"), ("sweep_ms", "quét", "#f47230"), ("relocation_ms", "thoát kẹt", "#00b894")):
    total = np.array([sum(float(fam[f, "Wavefront"][-1][q]) for q in ("wave_ms", "sweep_ms", "relocation_ms")) for f in families])
    share = 100 * np.array([float(fam[f, "Wavefront"][-1][k]) for f in families]) / total
    ax.barh(y, share, left=left, height=0.55, color=c, edgecolor="white", linewidth=2, label=label)
    for yy, l, w in zip(y, left, share):
        if w > 9:
            ax.text(l + w / 2, yy, f"{w:.0f}%", ha="center", va="center", fontsize=8)
    left += share
ax.set_yticks(y, families)
ax.set(xlim=(0, 100), xlabel="% thời gian, Wavefront, 512×512")
ax.set_title("Thời gian từng pha", pad=20)
ax.grid(axis="y", visible=False)
ax.legend(ncol=3, fontsize=8, loc="lower left", bbox_to_anchor=(-0.02, 0.99), columnspacing=1, handlelength=1)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "wavefront_scaling.png"))
plt.close(fig)

# ---- 5. Thời gian và bộ nhớ trên bản đồ báo cáo (30 ô xuất phát, đo tuần tự)
cost = defaultdict(list)
for r in load("runtime"):
    cost[r["map"], r["variant"]].append((float(r["runtime_ms"]), int(r["peak_memory_bytes"])))
md += ["", "## Thời gian và bộ nhớ trên bản đồ báo cáo (median 30 ô xuất phát)", "",
       "| Bản đồ | Biến thể | ms [IQR] | Bộ nhớ MB | Byte / ô lưới |", "|---|---|---:|---:|---:|"]
for (m, v), values_ in cost.items():
    ms, memory = np.array(values_).T
    md.append(f"| {m} | {v} | {np.median(ms):.2f} [{np.percentile(ms, 25):.2f}–{np.percentile(ms, 75):.2f}] | "
              f"{np.median(memory) / 2**20:.2f} | {np.median(memory) / int(m.split('_')[-1]) ** 2:.1f} |")

# ---- 6. Đường đi trên floorplan_office_64
paths = defaultdict(list)
for r in load("paths"):
    paths[r["variant"]].append((int(r["r"]), int(r["c"])))
cells = np.array(paths["Wavefront"])
wall = np.ones((cells.max(axis=0) + 2))
wall[cells[:, 0], cells[:, 1]] = 0
fig, axes = plt.subplots(1, 2, figsize=(10, 5.2))
for ax, (v, path) in zip(axes, paths.items()):
    p = np.array(path)
    d = np.diff(p, axis=0)
    cos = np.sum(d[1:] * d[:-1], axis=1)
    n_turns = int(np.sum(cos == 0) + 2 * np.sum(cos == -1))
    ax.imshow(wall, cmap="Greys", vmin=0, vmax=2)
    ax.plot(p[:, 1], p[:, 0], color=COLOR[v], lw=0.8)
    ax.plot(p[0, 1], p[0, 0], "o", color="#191919", ms=6)
    ax.set_title(f"{v}: {len(p) - 1} bước, {n_turns} lần quay")
    ax.axis("off")
    md.append(f"\nfloorplan_office_64, {v}: {len(p) - 1} bước, {n_turns} lần quay")
fig.tight_layout()
fig.savefig(os.path.join(FIG, "wavefront_paths.png"))
plt.close(fig)

with open(os.path.join(RES, "wavefront_summary.md"), "w", encoding="utf-8", newline="\n") as f:
    f.write("\n".join(md) + "\n")
sys.stdout.reconfigure(encoding="utf-8")  # console Windows
print("\n".join(md))
