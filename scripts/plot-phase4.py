#!/usr/bin/env python3
"""Render observed maps and the robot's estimated route from a Phase 4 run."""

import argparse
import csv
import json
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.colors import ListedColormap
from matplotlib.figure import Figure
from matplotlib.patches import Patch
from matplotlib.transforms import Affine2D
import numpy as np


MAP_COLORS = ("#a3adb7", "#f3f6f8", "#202a34")


def draw_map(ax, snapshot):
    data = np.asarray(snapshot["data"]).reshape(snapshot["height"], snapshot["width"])
    categories = np.where(data < 0, 0, np.where(data > 0, 2, 1))
    width = snapshot["width"] * snapshot["resolution"]
    height = snapshot["height"] * snapshot["resolution"]
    x, y, angle = snapshot["origin"]
    transform = Affine2D().rotate(angle).translate(x, y)
    ax.imshow(
        categories, origin="lower", interpolation="nearest", vmin=0, vmax=2,
        cmap=ListedColormap(MAP_COLORS),
        extent=(0, width, 0, height), transform=transform + ax.transData,
    )
    ax.set_facecolor(MAP_COLORS[0])
    ax.set(xlabel="Map x (m)", ylabel="Map y (m)", aspect="equal")
    return transform.transform([(0, 0), (width, 0), (width, height), (0, height)])


def set_limits(axes, corners):
    low = corners.min(axis=0) - 0.15
    high = corners.max(axis=0) + 0.15
    for ax in axes:
        ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    maps = json.loads((args.run / "maps.json").read_text())
    trajectory = np.genfromtxt(args.run / "trajectory.csv", delimiter=",", names=True)
    summary = json.loads((args.run / "summary.json").read_text())
    goals_path = args.run / "goals.csv"
    with goals_path.open() as file:
        goals = list(csv.DictReader(file))

    compare = Figure(figsize=(10, 5.4), layout="constrained")
    FigureCanvasAgg(compare)
    axes = compare.subplots(1, 2)
    corners = np.concatenate([draw_map(ax, maps[name]) for ax, name in zip(axes, ("initial", "final"))])
    set_limits(axes, corners)
    axes[0].set_title(f"Before exploration · {summary['initial_known_cells']} observed cells", loc="left", fontsize=11)
    axes[1].set_title(f"After exploration · {summary['final_known_cells']} observed cells", loc="left", fontsize=11)
    compare.suptitle("How the SLAM map grew", fontsize=16, weight="bold")
    compare.legend(
        handles=[Patch(facecolor=color, edgecolor="#52606d", label=label)
                 for color, label in zip(MAP_COLORS, ("Unknown", "Free", "Occupied"))],
        loc="outside lower center", ncols=3, frameon=False,
    )
    compare.savefig(args.run / "slam-before-after.png", dpi=145)

    route = Figure(figsize=(7, 6.2), layout="constrained")
    FigureCanvasAgg(route)
    ax = route.subplots()
    set_limits([ax], draw_map(ax, maps["final"]))
    ax.plot(trajectory["x"], trajectory["y"], color="#006ac1", linewidth=2, label="SLAM-estimated route")
    ax.scatter(trajectory["x"][0], trajectory["y"][0], color="#143b6b", s=46, zorder=4, label="Start")
    for goal in goals:
        x, y = float(goal["x"]), float(goal["y"])
        arrived = goal["outcome"] == "succeeded"
        ax.scatter(x, y, color="#00785b" if arrived else "#be4519",
                   marker="o" if arrived else "x", s=50, zorder=5)
        ax.annotate(goal["goal"], (x, y), xytext=(5, 5), textcoords="offset points", fontsize=8)
    ax.scatter([], [], color="#00785b", marker="o", label="Goal reached")
    if any(goal["outcome"] != "succeeded" for goal in goals):
        ax.scatter([], [], color="#be4519", marker="x", label="Goal unfinished")
    ax.legend(loc="upper left", fontsize=8)
    ax.set_title("Autonomous frontier exploration", loc="left", fontsize=15, weight="bold")
    route.savefig(args.run / "exploration-route.png", dpi=145)


if __name__ == "__main__":
    main()
