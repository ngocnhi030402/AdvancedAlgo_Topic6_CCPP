"""Animates the paths of BA*, computed by the C++ code.

    ./build/ba_star_demo_paths            writes results/ba_star_demo_paths.json
    python scripts/animate_ba_star.py     writes results/figures/anim_ba_star_<scene>.gif

Options: --scene door (only one scene), --presenter "your name", --mp4 DIR (also MP4, needs ffmpeg).
"""
import argparse
import json
import os
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter, PillowWriter
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
import numpy as np

WALL, FREE, COVERED, MISSED = "#243045", "#f6f6f6", "#cfe6fb", "#f7b3ad"
SWEEP, BACK, LIST, ROBOT = "#0369a1", "#ea580c", "#15803d", "#dc2626"

# scene: (frames per second, path cells per frame, frames to wait where the robot gets stuck)
SPEED = {"steps": (5, 1, 9), "door": (4, 1, 9), "room": (20, 4, 0), "warehouse": (20, 4, 0)}


def rgb(colour):
    return matplotlib.colors.to_rgb(colour)


def turns_so_far(path):
    """A 90 degree turn = 1, a U-turn = 2, as in measure() of planners.h."""
    moves = np.diff(np.array(path), axis=0)
    total = [0, 0]
    for a, b in zip(moves[:-1], moves[1:]):
        total.append(total[-1] + (0 if (a == b).all() else 2 if (a == -b).all() else 1))
    return total[:len(path)]


def timeline(panel, reachable, skip, wait):
    """The frames of one panel: (index of the last cell shown, list to show, text)."""
    frames = []
    sweeps, last = panel["sweeps"], len(panel["path"]) - 1
    missed = reachable - panel["covered"]
    for k, sweep in enumerate(sweeps):
        frames += [(i, [], "Quét zig-zag") for i in range(sweep["first"], sweep["last"] + 1)]
        stuck = sweep["last"]
        if k + 1 == len(sweeps):
            text = f"Dừng: danh sách rỗng, còn sót {missed} ô" if missed else "Xong: đã phủ hết"
            frames += [(stuck, [], text)] * max(1, wait)
            break
        text = (f"Kẹt: danh sách quay lui có {len(sweep['list'])} ô" if sweep["list"]
                else "Danh sách rỗng: tìm ô đã phủ còn kề ô trống")
        frames += [(stuck, sweep["list"], text)] * wait
        frames += [(i, sweep["list"], "Quay lui qua các ô đã phủ") for i in range(stuck + 1, sweeps[k + 1]["first"] + 1)]
    assert frames[-1][0] == last
    return frames[::skip] + ([frames[-1]] if (len(frames) - 1) % skip else [])


class PanelView:
    def __init__(self, ax, scene, panel, skip, wait):
        self.ax, self.panel, self.reachable = ax, panel, scene["reachable"]
        self.path = np.array(panel["path"])
        self.turns = turns_so_far(panel["path"])
        # The C++ code and this script must count the same.
        assert (len(self.path) - 1, self.turns[-1]) == (panel["steps"], panel["turns"])
        self.frames = timeline(panel, self.reachable, skip, wait)
        self.free = np.array([[ch == "." for ch in row] for row in scene["grid"]])
        self.big = max(self.free.shape) <= 8

        self.first_visit = np.full(self.free.shape, len(self.path))
        for i in range(len(self.path) - 1, -1, -1):
            self.first_visit[tuple(self.path[i])] = i
        self.is_back = np.zeros(len(self.path), bool)  # move i-1 -> i belongs to a way back
        for a, b in zip(panel["sweeps"][:-1], panel["sweeps"][1:]):
            self.is_back[a["last"] + 1:b["first"] + 1] = True

        rows, cols = self.free.shape
        width = 3.2 if self.big else 1.5
        self.image = ax.imshow(np.zeros((rows, cols, 3)), interpolation="nearest")
        points = self.path[:, ::-1].astype(float)
        self.segments = np.stack([points[:-1], points[1:]], axis=1)
        self.lines = [ax.add_collection(LineCollection([], colors=c, linewidths=width, capstyle="round", zorder=z))
                      for c, z in ((SWEEP, 3), (BACK, 4))]
        size = 150 if self.big else 34
        ax.scatter(*points[0], marker="s", s=size * 0.7, color="#111827", zorder=5)
        self.robot = ax.scatter(*points[0], s=size, color=ROBOT, edgecolors="white", zorder=6)
        self.marks = []
        self.numbers = {}
        ax.set_xticks(np.arange(-0.5, cols), [])
        ax.set_yticks(np.arange(-0.5, rows), [])
        ax.tick_params(length=0)
        if self.big:
            ax.grid(color="#d1d5db", linewidth=0.8)
        self.head = ax.text(0.5, 1.115, "", transform=ax.transAxes, ha="center", va="bottom", fontsize=13, weight="bold")
        self.info = ax.text(0.5, 1.02, "", transform=ax.transAxes, ha="center", va="bottom", fontsize=11, color="#334155")
        self.state = ax.text(0.5, -0.03, "", transform=ax.transAxes, ha="center", va="top", fontsize=12, weight="bold")
        self.head.set_text(panel["title"])

    def draw(self, number):
        index, cells, text = self.frames[min(number, len(self.frames) - 1)]
        done = number >= len(self.frames) - 1 or text.startswith(("Dừng", "Xong"))
        covered = self.first_visit <= index
        image = np.full((*self.free.shape, 3), rgb(FREE))
        image[~self.free] = rgb(WALL)
        image[covered] = rgb(COVERED)
        if done:
            image[self.free & ~covered] = rgb(MISSED)
        self.image.set_data(image)

        back = self.is_back[1:index + 1]
        self.lines[0].set_segments(self.segments[:index][~back])
        self.lines[1].set_segments(self.segments[:index][back])
        self.robot.set_offsets(self.path[index][::-1])

        for mark in self.marks:
            mark.remove()
        self.marks = [self.ax.add_patch(Rectangle((c - 0.44, r - 0.44), 0.88, 0.88, fill=False, edgecolor=LIST,
                                                  linewidth=3, zorder=5)) for r, c in (cells if self.big else [])]
        if self.big:  # the order in which the cells are covered
            for r, c in np.argwhere(covered):
                if (r, c) not in self.numbers:
                    self.numbers[r, c] = self.ax.text(c - 0.4, r - 0.36, self.first_visit[r, c], fontsize=9,
                                                      color="#475569", va="center", zorder=7)
        self.info.set_text(f"Bước {index}   |   Quay {self.turns[index]}   |   "
                           f"Phủ {100 * covered.sum() / self.reachable:.1f} %")
        self.state.set_text(text)
        self.state.set_color("#b91c1c" if text.startswith("Dừng") else LIST if text.startswith("Xong")
                             else BACK if text.startswith(("Kẹt", "Quay", "Danh")) else SWEEP)


def animate(scene, folder, presenter, mp4):
    fps, skip, wait = SPEED[scene["name"]]
    panels = scene["panels"]
    rows, cols = len(scene["grid"]), len(scene["grid"][0])
    cell_width = 5.6 if len(panels) == 2 else 6.0
    height = cell_width * rows / cols
    top = 1.8 if presenter else 1.4
    size = np.array([len(panels) * (cell_width + 0.4) + 0.4, height + top + 1.0])
    figure, axes = plt.subplots(1, len(panels), figsize=size, squeeze=False)
    figure.subplots_adjust(left=0.4 / size[0], right=1 - 0.4 / size[0], bottom=1.0 / size[1],
                           top=1 - top / size[1], wspace=0.4 / cell_width)
    figure.text(0.5, 1 - 0.35 / size[1], scene["title"], ha="center", va="center", fontsize=15, weight="bold")
    if presenter:
        figure.text(0.5, 1 - 0.68 / size[1], f"Người trình bày: {presenter}", ha="center", va="center", fontsize=10.5,
                    color="#334155")
    views = [PanelView(ax, scene, p, skip, wait) for ax, p in zip(axes[0], panels)]
    for view in views:  # fixed distances to the map, whatever its shape
        view.head.set_position((0.5, 1 + 0.36 / height))
        view.info.set_position((0.5, 1 + 0.10 / height))
        view.state.set_position((0.5, -0.10 / height))
    legend = [Line2D([], [], color=SWEEP, linewidth=3, label="Quét"),
              Line2D([], [], color=BACK, linewidth=3, label="Quay lui"),
              Patch(facecolor="none", edgecolor=LIST, linewidth=2, label="Danh sách quay lui"),
              Patch(color=WALL, label="Vật cản"), Patch(color=MISSED, label="Ô bỏ sót")]
    if all(p["covered"] == scene["reachable"] for p in panels):
        legend.pop()
    if not wait:  # the list is on screen too briefly
        legend.pop(2)
    figure.legend(handles=legend, loc="lower center", ncol=5, frameon=False, fontsize=9.5, columnspacing=1.2,
                  handlelength=1.4, bbox_to_anchor=(0.5, 0.04 / size[1]))

    count = max(len(v.frames) for v in views) + 3 * fps  # 3 seconds to read the final numbers
    outputs = [(folder / f"anim_ba_star_{scene['name']}.gif", PillowWriter(fps=fps), 90)]
    if mp4:
        filters = ["-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2:color=white", "-pix_fmt", "yuv420p", "-crf", "18", "-r", "30"]
        outputs.append((mp4 / f"ba_star_{scene['name']}.mp4", FFMpegWriter(fps=fps, codec="libx264", extra_args=filters), 160))
    for _, writer, dpi in outputs:
        writer.setup(figure, str(_), dpi=dpi)
    for number in range(count):
        for view in views:
            view.draw(number)
        for _, writer, _dpi in outputs:
            writer.grab_frame()
    for file, writer, _ in outputs:
        writer.finish()
        print(f"{file}: {count / fps:.0f} s, {file.stat().st_size / 1024:.0f} KB")
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", choices=SPEED)
    parser.add_argument("--presenter", default="")
    parser.add_argument("--mp4", type=Path)
    args = parser.parse_args()
    if args.mp4:
        ffmpeg = os.environ.get("FFMPEG") or shutil.which("ffmpeg")
        if not ffmpeg:
            parser.error("--mp4 needs ffmpeg")
        matplotlib.rcParams["animation.ffmpeg_path"] = ffmpeg
        args.mp4.mkdir(parents=True, exist_ok=True)
    folder = Path("results/figures")
    folder.mkdir(parents=True, exist_ok=True)
    for scene in json.loads(Path("results/ba_star_demo_paths.json").read_text(encoding="utf-8"))["scenes"]:
        if args.scene in (None, scene["name"]):
            animate(scene, folder, args.presenter, args.mp4)


if __name__ == "__main__":
    main()
