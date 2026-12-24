"""Hình cho phần BA*, từ các CSV do bench_ba_star sinh ra.

    ./build/bench_ba_star                      sinh results/ba_star_ablation.csv, ba_star_scaling.csv
    python scripts/plot_ba_star_results.py     sinh results/figures/ba_star_scaling.png, ba_star_turns.png

Số lần quay lấy từ turns() trong planners.h: 90 độ = 1, quay đầu = 2. Các con số của hình cũng được in ra.
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

RES = Path(sys.argv[1] if len(sys.argv) > 1 else "results")
FIG = RES / "figures"
INK, MUTED = "#222222", "#666666"
# biến thể trong CSV: (tên trên hình, màu, ký hiệu)
STYLE = {"Paper": ("BA*", "#257de0", "o"), "Opt": ("BA*-Opt", "#f47230", "s"),
         "Paper-EW": ("BA*, quét Đông-Tây", "#00b894", "^")}
SCALING_MAPS = {"empty-32-32": "Trống", "room-64-64-16": "Phòng", "maze-128-128-10": "Mê cung"}
plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "axes.titlelocation": "left", "axes.grid": True,
                     "grid.color": "#e4e4e4", "grid.linewidth": 0.6, "axes.axisbelow": True, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.edgecolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
                     "legend.frameon": False, "savefig.dpi": 200, "savefig.bbox": "tight"})


def plot_scaling():
    """Trên: thời gian chạy theo số ô. Dưới: phần thời gian của từng pha ở cỡ lớn nhất."""
    data = pd.read_csv(RES / "ba_star_scaling.csv")
    fig = plt.figure(figsize=(7.4, 5.2), layout="constrained")
    top, bottom = fig.subfigures(2, 1, height_ratios=[1.25, 1])

    print("Thời gian chạy ~ N^k")
    shares = []
    axes = top.subplots(1, len(SCALING_MAPS), sharex=True, sharey=True)
    for ax, (name, title) in zip(axes, SCALING_MAPS.items()):
        for variant in ("Paper", "Opt"):
            label, colour, marker = STYLE[variant]
            rows = data[(data["map"] == name) & (data["variant"] == variant)].sort_values("cells")
            k = np.polyfit(np.log(rows["cells"]), np.log(rows["runtime_ms"]), 1)[0]
            ax.loglog(rows["cells"], rows["runtime_ms"], color=colour, marker=marker, markersize=5, linewidth=1.8,
                      label=f"{label}, k = {k:.2f}")
            last = rows.iloc[-1]
            back = 100 * last["search_ms"] / last["runtime_ms"]
            shares.append((f"{title}, {label}", back, last["runtime_ms"]))
            print(f"  {name:16} {label:8} k = {k:.2f}   N = {last['cells']}: {last['runtime_ms']:.0f} ms, "
                  f"quay lui {back:.1f} %, {last['backtracks']} lần")
        ax.set_title(title)
        ax.set_xlabel("Số ô tự do N")
        ax.legend(loc="upper left", fontsize=8, handlelength=1.6, borderaxespad=0.2)
    axes[0].set_ylabel("Thời gian (ms)")
    axes[0].set_ylim(top=data["runtime_ms"].max() * 12)  # chỗ cho chú thích

    ax = bottom.subplots()
    names, back, total = zip(*shares[::-1])
    back = np.array(back)
    ax.barh(names, back, height=0.6, color="#3a4a63", edgecolor="white", label="Quay lui: chọn điểm và tìm đường")
    ax.barh(names, 100 - back, left=back, height=0.6, color="#c9ced6", edgecolor="white",
            label="Quét và cập nhật danh sách")
    for y, (b, ms) in enumerate(zip(back, total)):
        ax.text(101, y, f"quay lui {b:.1f} % của {ms:.0f} ms", va="center", fontsize=8, color=INK)
    ax.set_xlim(0, 100)
    ax.set_xlabel("Phần trăm thời gian chạy, ở N lớn nhất (khoảng 1 triệu ô)")
    ax.grid(axis="y", visible=False)
    ax.tick_params(axis="y", length=0, labelcolor=INK)
    ax.legend(loc="lower left", bbox_to_anchor=(0, 1), ncols=2, fontsize=8, borderaxespad=0.2)
    fig.savefig(FIG / "ba_star_scaling.png")


def plot_turns():
    """Số lần quay trên 100 ô ở tỉ lệ 2, trung bình trên các ô xuất phát mà mọi biến thể đều phủ hết."""
    data = pd.read_csv(RES / "ba_star_ablation.csv")
    data = data[data["scale"] == 2]
    full = data.groupby(["map", "start_r", "start_c"])["coverage_pct"].transform("min") == 100
    print(f"\nSố lần quay trên 100 ô ({full.sum() // data['variant'].nunique()} / "
          f"{len(data) // data['variant'].nunique()} lần chạy có mọi biến thể phủ hết)")
    data = data[full].assign(rate=lambda d: 100 * d["turns"] / d["cells"])
    table = data.pivot_table(index="map", columns="variant", values="rate")[list(STYLE)].sort_values("Paper")
    print(table.round(2).to_string())

    fig, ax = plt.subplots(figsize=(7.4, 3.4), layout="constrained")
    y = np.arange(len(table))
    ax.hlines(y, table.min(axis=1), table.max(axis=1), color="#c9ced6", linewidth=2, zorder=1)
    for variant, (label, colour, marker) in STYLE.items():
        ax.scatter(table[variant], y, s=52, color=colour, marker=marker, edgecolor="white", linewidth=1, label=label,
                   zorder=3)
    ax.set_yticks(y, table.index)
    ax.tick_params(axis="y", length=0, labelcolor=INK)
    ax.set_xlim(left=0)
    ax.set_xlabel("Số lần quay trên 100 ô (thấp hơn là tốt hơn)")
    ax.grid(axis="y", visible=False)
    ax.legend(loc="lower left", bbox_to_anchor=(0, 1), ncols=3, borderaxespad=0.2)
    fig.savefig(FIG / "ba_star_turns.png")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")  # console Windows
    FIG.mkdir(parents=True, exist_ok=True)
    plot_scaling()
    plot_turns()
