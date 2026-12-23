"""Pictures that explain the benchmark in the report: how a path is measured, why costs are
compared at scale 2, and the maps of the comparison.

    ./build/run_experiments cost        # saves the maps in results/benchmark/maps
    python scripts/draw_examples.py     # -> Latex_report/figures/example_*.png
"""
import shutil
import subprocess
import tempfile
from collections import Counter
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from summarize import DIR, REPORT, TURN_COST

WALL, FREE, MISSED, AGAIN, PATH = "#3d4450", "#ffffff", "#f3b7b0", "#ffd98a", "#257de0"
EXAMPLE = """\
...@.......
...@.......
...@...@@..
.......@@..
...@.......
...@.......
@.@@@@@@.@@
...........
..........."""
MAPS = {"room-64-64-8": "phòng (MovingAI)", "maze-128-128-10": "mê cung (MovingAI)", "Paris_1_256": "thành phố (MovingAI)",
        "warehouse-10-20-10-2-1": "kho hàng (MovingAI)", "gen-room-64-64-10-s1": "phòng (tự sinh)",
        "gen-maze-65-65-3-s1": "mê cung (tự sinh)", "gen-office-96-128-s1": "văn phòng (tự sinh)",
        "gen-random-64-64-20-s1": "ngẫu nhiên (tự sinh)"}


def measure(path):
    """(L, turns, E) by the rules of measure() in planners.h: up to the last new cell, a U-turn is 2."""
    seen, end = set(), 0
    for i, cell in enumerate(path):
        if cell not in seen:
            seen.add(cell)
            end = i
    moves = [(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:end], path[1:end + 1])]
    turns = sum(0 if a == b else 2 if a == (-b[0], -b[1]) else 1 for a, b in zip(moves, moves[1:]))
    return end, turns, end + TURN_COST * turns


def draw(ax, blocked, path, title):
    """White = covered, yellow = visited again, red = missed; the way back after the last new cell is dashed."""
    length, turns, cost = measure(path)
    visits = Counter(path[:length + 1])
    rows, cols = blocked.shape
    for r in range(rows):
        for c in range(cols):
            colour = WALL if blocked[r, c] else MISSED if (r, c) not in visits else AGAIN if visits[r, c] > 1 else FREE
            ax.add_patch(plt.Rectangle((c - 0.5, r - 0.5), 1, 1, facecolor=colour, edgecolor="#d5d8dd", lw=0.4))
    y, x = zip(*path)
    ax.plot(x[length:], y[length:], ":", color="#666666", lw=1.4)
    ax.plot(x[:length + 1], y[:length + 1], color=PATH, lw=1.4, solid_joinstyle="round")
    ax.plot(x[0], y[0], "o", color="#0b8a3a", ms=6)
    ax.plot(x[length], y[length], "s", color="#c0261c", ms=5)
    ax.set(xlim=(-0.6, cols - 0.4), ylim=(rows - 0.4, -0.6), aspect="equal", xticks=[], yticks=[])
    ax.spines[:].set_visible(False)
    ax.set_title(f"{title}\nL = {length}, số lần quay = {turns}, E = {cost}", fontsize=9)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(REPORT / "figures" / f"example_{name}.png", dpi=200, bbox_inches="tight")
    plt.close(fig)


def how_a_path_is_measured():
    fig, axes = plt.subplots(1, 3, figsize=(10, 2.2))
    room = np.zeros((4, 8), bool)
    along = [(r, c if r % 2 == 0 else 7 - c) for r in range(4) for c in range(8)]
    across = [(r if c % 2 == 0 else 3 - r, c) for c in range(8) for r in range(4)]
    draw(axes[0], room, along, "(a) quét theo chiều dài")
    draw(axes[1], room, across, "(b) quét theo chiều ngắn")
    junction = np.ones((4, 8), bool)
    junction[1, :] = junction[:, 3] = False
    branch = [(1, c) for c in range(8)] + [(1, c) for c in range(6, 2, -1)] + [(0, 3), (1, 3), (2, 3), (3, 3)]
    draw(axes[2], junction, branch, "(c) đi lại ô cũ, có quay đầu")
    save(fig, "measure")


def planned(algo, map_file, scale, folder):
    csv = Path(folder) / "path.csv"
    demo = shutil.which("demo", path="build")
    subprocess.run([demo, algo, str(map_file), str(scale), str(csv)], check=True, capture_output=True)
    return [tuple(map(int, line.split(","))) for line in csv.read_text().split()]


def stc_at_two_scales():
    rows = EXAMPLE.splitlines()
    blocked = np.array([[c == "@" for c in row] for row in rows])
    doubled = blocked.repeat(2, axis=0).repeat(2, axis=1)
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder) / "example.map"
        file.write_text(f"type octile\nheight {len(rows)}\nwidth {len(rows[0])}\nmap\n{EXAMPLE}\n")
        fig, axes = plt.subplots(1, 2, figsize=(9, 4.4))
        for ax, grid, scale, title in ((axes[0], blocked, 1, "bản đồ gốc"), (axes[1], doubled, 2, "mỗi ô chia thành 2 × 2 ô")):
            path = planned("stc", file, scale, folder)
            draw(ax, grid, path, f"STC, {title}: phủ {100 * len(set(path)) / np.sum(~grid):.0f} %")
        save(fig, "stc")


def maps_of_the_comparison():
    fig, axes = plt.subplots(2, 4, figsize=(10, 6.2))
    for ax, (name, title) in zip(axes.flat, MAPS.items()):
        lines = (DIR / "maps" / f"{name}.map").read_text().splitlines()[4:]
        blocked = np.array([[c != "." for c in line] for line in lines])
        ax.imshow(blocked, cmap="Greys", vmin=0, vmax=1.3, interpolation="nearest")
        ax.set_title(f"{title}\n{blocked.shape[1]} × {blocked.shape[0]} ô", fontsize=9)
        ax.set(xticks=[], yticks=[])
    save(fig, "maps")


if __name__ == "__main__":
    (REPORT / "figures").mkdir(parents=True, exist_ok=True)
    how_a_path_is_measured()
    stc_at_two_scales()
    maps_of_the_comparison()
    print(REPORT / "figures")
