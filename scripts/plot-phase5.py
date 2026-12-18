#!/usr/bin/env python3
"""Plot the fused SLAM map and centrally assigned goals from a Phase 5 run."""

import csv
import json
from pathlib import Path
import sys

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.colors import ListedColormap
from matplotlib.figure import Figure
from matplotlib.patches import Patch
import numpy as np


MAP_COLORS = ("#a3adb7", "#f3f6f8", "#202a34")
ROBOT_COLORS = ("#006ac1", "#ad421a")


def draw_map(ax, snapshot):
    data = np.asarray(snapshot["rows"])
    y_count, x_count = data.shape
    x, y, res = snapshot["x"], snapshot["y"], snapshot["resolution"]
    bounds = x, x + x_count * res, y, y + y_count * res
    ax.imshow(
        np.where(data < 0, 0, np.where(data > 0, 2, 1)), origin="lower", interpolation="nearest",
        vmin=0, vmax=2, cmap=ListedColormap(MAP_COLORS), extent=bounds,
    )
    ax.set(xlabel="Shared x (m)", ylabel="Shared y (m)", aspect="equal", facecolor=MAP_COLORS[0])
    return bounds


def main():
    evidence = Path(sys.argv[1])
    maps = json.loads((evidence / "shared_maps.json").read_text())
    if not maps["initial"] or not maps["final"]:
        raise SystemExit("The run did not produce a shared SLAM map")
    summary = json.loads((evidence / "summary.json").read_text())
    routes = json.loads((evidence / "trajectories.json").read_text())
    with (evidence / "assignments.csv").open() as log:
        assignments = list(csv.DictReader(log))

    comparison = Figure(figsize=(10, 6), layout="constrained")
    FigureCanvasAgg(comparison)
    axes = comparison.subplots(1, 2)
    bounds = [draw_map(ax, maps[key]) for ax, key in zip(axes, ("initial", "final"))]
    for ax, extent in zip(axes, ("initial", "final")):
        ax.set(
            xlim=(min(b[0] for b in bounds), max(b[1] for b in bounds)),
            ylim=(min(b[2] for b in bounds), max(b[3] for b in bounds)),
            title=f"{extent.title()} · {summary[f'{extent}_known_cells']:,} observed cells",
        )
    comparison.suptitle("Shared SLAM map", fontsize=16, weight="bold")
    comparison.legend(
        handles=[Patch(facecolor=color, edgecolor="#52606d", label=label)
                 for color, label in zip(MAP_COLORS, ("Unknown", "Free", "Occupied"))],
        loc="outside lower center", ncols=3, frameon=False,
    )
    comparison.savefig(evidence / "shared-map-before-after.png", dpi=150)

    figure = Figure(figsize=(8, 6.5), layout="constrained")
    FigureCanvasAgg(figure)
    ax = figure.subplots()
    draw_map(ax, maps["final"])
    for (name, positions), color in zip(sorted(routes.items()), ROBOT_COLORS):
        if positions:
            _, x, y = zip(*positions)
            ax.plot(x, y, color=color, linewidth=2.2, label=f"{name} estimated track")
            ax.scatter(x[0], y[0], color=color, marker="s", s=38, zorder=4)
        goals = [row for row in assignments if row["event"] == "assigned" and row["robot"] == name]
        for number, goal in enumerate(goals, 1):
            point = float(goal["goal_x"]), float(goal["goal_y"])
            ax.scatter(*point, color=color, marker="x", s=65, zorder=5)
            ax.annotate(str(number), point, xytext=(6, 5), textcoords="offset points", color=color)
    ax.set_title("Two-robot frontier assignments", loc="left", fontsize=15, weight="bold")
    ax.scatter([], [], marker="s", color="#252b32", label="Start")
    ax.scatter([], [], marker="x", color="#252b32", label="Assigned target")
    ax.legend(fontsize=8)
    figure.savefig(evidence / "coordinated-robot-routes.png", dpi=150)


if __name__ == "__main__":
    main()
