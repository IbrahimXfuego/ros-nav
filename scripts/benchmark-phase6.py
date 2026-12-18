#!/usr/bin/env python3
"""Run matched native trials and compile their measured metrics."""

import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
import numpy as np


MODES = ("single", "independent", "coordinated")
LABELS = ("One robot", "Two independent", "Two coordinated")


def process_tree(root_pid):
    """Snapshot CPU ticks and RSS for the launcher and its Linux descendants."""
    records = {}
    for item in Path("/proc").iterdir():
        if not item.name.isdecimal():
            continue
        try:
            row = (item / "stat").read_text()
            fields = row[row.rfind(")") + 2:].split()
            records[int(item.name)] = (int(fields[1]), int(fields[11]) + int(fields[12]), int(fields[21]))
        except (OSError, ValueError, IndexError):
            continue
    family = {root_pid}
    while True:
        children = {pid for pid, (parent, _, _) in records.items() if parent in family}
        if children <= family:
            break
        family.update(children)
    return {pid: records[pid][1:] for pid in family if pid in records}


def measure_process(root_pid):
    return time.monotonic(), process_tree(root_pid)


def resources(snapshot, start, stop):
    window = [(t, state) for t, state in snapshot if start <= t <= stop]
    if len(window) < 2:
        raise RuntimeError("Insufficient resource samples in the evaluation window")
    pages = os.sysconf("SC_PAGE_SIZE")
    ticks_per_second = os.sysconf("SC_CLK_TCK")
    elapsed = window[-1][0] - window[0][0]
    ticks = 0
    for (_, previous), (_, current) in zip(window, window[1:]):
        ticks += sum(max(0, value[0] - previous.get(pid, (0, 0))[0])
                     for pid, value in current.items())
    return {
        "cpu_pct_one_core": 100.0 * ticks / ticks_per_second / elapsed,
        "peak_rss_mib": max(sum(value[1] for value in state.values()) for _, state in window) * pages / 2 ** 20,
        "resource_samples": len(window),
    }


def run_trial(directory, mode, seed, duration):
    directory.mkdir(parents=True, exist_ok=False)
    environment = os.environ | {
        "ROS_LOG_DIR": str(directory / "ros"),
        "ROS_DOMAIN_ID": str(90 + MODES.index(mode)),
        "GZ_PARTITION": f"phase6-{mode}-{seed}-{os.getpid()}",
    }
    command = [
        "ros2", "launch", "multi_robot_bringup", "phase5.launch.py",
        f"mode:={mode}", f"output_dir:={directory}", f"seed:={seed}",
        f"duration_sim_s:={duration}", "goals_per_robot:=12",
    ]
    print(f"Starting {mode}, Gazebo seed {seed}", flush=True)
    began = time.monotonic()
    process_samples = []
    with (directory / "launch.txt").open("w") as log:
        process = subprocess.Popen(command, env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while process.poll() is None:
                if time.monotonic() - began > 240:
                    raise RuntimeError(f"{mode} exceeded its wall-time watchdog")
                process_samples.append(measure_process(process.pid))
                time.sleep(0.9)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
    launch_wall = time.monotonic() - began
    summary_path, metrics_path = directory / "summary.json", directory / "metrics.json"
    if process.returncode or not summary_path.exists() or not metrics_path.exists():
        raise RuntimeError(f"{mode} exited {process.returncode} without full evidence in {directory}")
    summary = json.loads(summary_path.read_text())
    metrics = json.loads(metrics_path.read_text())
    if (
        summary["stop_reason"] != "fixed_sim_time" or not summary["clock_advanced"]
        or metrics["elapsed_sim_s"] < duration or len(summary["scans"]) != (1 if mode == "single" else 2)
        or any(distance["distance_m"] is None for distance in metrics["robots"].values())
    ):
        raise RuntimeError(f"{mode} failed window, sensor or ground-truth checks in {directory}")
    with (directory / "assignments.csv").open() as file:
        goal_events = list(csv.DictReader(file))
    failed = {"failed", "rejected", "timed_out", "invalidated"}
    row = {
        "mode": mode, "seed": seed, "directory": str(directory),
        "coverage_pct": metrics["coverage_pct"], "initial_coverage_pct": metrics["initial_coverage_pct"],
        "time_to_coverage_sim_s": metrics["time_to_coverage_sim_s"],
        "coverage_target_pct": metrics["coverage_target_pct"],
        "duplicate_pct": metrics["duplicate_pct"], "duplicate_cells": metrics["duplicate_cells"],
        "map_accuracy_pct": metrics["map_accuracy_pct"], "occupied_iou_pct": metrics["occupied_iou_pct"],
        "collision_events": metrics["collision_events"], "completed_goals": sum(summary["completed"].values()),
        "failed_goals": sum(item["event"] in failed for item in goal_events),
        "censored_goals": sum(summary["attempts"].values()) - sum(
            item["event"] in failed | {"succeeded"} for item in goal_events
        ),
        "completion_sim_s": summary["completion_sim_s"], "elapsed_sim_s": metrics["elapsed_sim_s"],
        "elapsed_wall_s": metrics["elapsed_wall_s"], "launch_wall_s": launch_wall,
        "real_time_factor": metrics["real_time_factor"],
    }
    for robot in ("robot1", "robot2"):
        robot_metrics = metrics["robots"].get(robot, {})
        row[f"{robot}_distance_m"] = robot_metrics.get("distance_m")
        row[f"{robot}_odom_rmse_m"] = robot_metrics.get("odom_rmse_m")
    row.update(resources(process_samples, metrics["wall_start_monotonic"], metrics["wall_stop_monotonic"]))
    row["nav2_teardown_faults"] = sum(
        "component_container" in line and "exit code -11" in line
        for line in (directory / "launch.txt").read_text().splitlines()
    )
    print(f"{mode}: {row['coverage_pct']:.1f}% coverage, {row['completed_goals']} completed goals", flush=True)
    return row


def render(directory, rows):
    with (directory / "comparison.csv").open("w") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    figure = Figure(figsize=(11, 6.3), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.subplots(1, 2)
    colors = ("#0065b0", "#ad4a16", "#007e61")
    for row in rows:
        index = MODES.index(row["mode"])
        with (Path(row["directory"]) / "coverage.csv").open() as file:
            samples = list(csv.DictReader(file))
        axes[0].plot(
            [float(item["sim_s"]) for item in samples], [float(item["coverage_pct"]) for item in samples],
            color=colors[index], linewidth=2.1, label=LABELS[index],
        )
    axes[0].axhline(rows[0]["coverage_target_pct"], color="#9aa0a9", linewidth=1, linestyle="--")
    axes[0].set(title="Observed ground-truth free space", xlabel="Simulation time (s)", ylabel="Coverage (%)")
    axes[0].legend(fontsize=8)
    modes = [mode for mode in MODES if any(row["mode"] == mode for row in rows)]
    positions = np.arange(len(modes))
    for offset, key, label, color in (
        (-0.19, "coverage_pct", "Final coverage", "#0065b0"),
        (0.19, "duplicate_pct", "Overlap of observed free cells", "#bd5e2e"),
    ):
        values = [np.mean([row[key] for row in rows if row["mode"] == mode]) for mode in modes]
        bars = axes[1].bar(positions + offset, values, width=0.37, color=color, label=label)
        axes[1].bar_label(bars, fmt="%.1f%%", fontsize=8, padding=3)
    axes[1].set(ylim=(0, 100), title="Coverage and duplicate observation", ylabel="Percent")
    axes[1].set_xticks(positions, [LABELS[MODES.index(mode)] for mode in modes], rotation=12)
    axes[1].legend(fontsize=8)
    figure.suptitle("Phase 6 · Matched exploration trials", fontsize=17, weight="bold")
    figure.savefig(directory / "benchmark-comparison.png", dpi=155)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--mode", choices=MODES, action="append")
    parser.add_argument("--seed", type=int, action="append")
    parser.add_argument("--duration", type=float, default=60.0)
    options = parser.parse_args()
    directory = options.output.resolve()
    rows = []
    errors = []
    for seed in options.seed or [31]:
        for mode in options.mode or MODES:
            try:
                rows.append(run_trial(directory / f"{mode}-{seed}", mode, seed, options.duration))
            except RuntimeError as error:
                errors.append(str(error))
                print(error, flush=True)
    if rows:
        render(directory, rows)
    if errors:
        raise SystemExit(f"{len(errors)} trial(s) need attention")


if __name__ == "__main__":
    main()
