"""Ground-truth scoring for the box-geometry office used in Phase 6."""

import math
import xml.etree.ElementTree as ET

import numpy as np


def office_reference(world_path, resolution=0.10):
    """Rasterize static box interiors at cell centres on the 10 m office footprint."""
    centres = -5.0 + (np.arange(round(10.0 / resolution)) + 0.5) * resolution
    xx, yy = np.meshgrid(centres, centres)
    occupied = np.zeros(xx.shape, dtype=bool)
    for model in ET.parse(world_path).findall("world/model"):
        if model.get("name") == "floor":
            continue
        x, y, _z, roll, pitch, yaw = map(float, model.findtext("pose").split())
        boxes = model.findall("link/collision/geometry/box/size")
        if model.findtext("static") != "true" or len(boxes) != 1 or roll or pitch:
            raise ValueError("The office reference expects one upright static box per model")
        width, length, _ = map(float, boxes[0].text.split())
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = c * (xx - x) + s * (yy - y), -s * (xx - x) + c * (yy - y)
        occupied |= (np.abs(u) < width / 2) & (np.abs(v) < length / 2)
    return xx, yy, occupied


def project_to_reference(rows, resolution, origin, xx, yy):
    """Sample one occupancy grid at the fixed reference grid's cell centres."""
    x, y, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    u = np.floor((c * (xx - x) + s * (yy - y)) / resolution).astype(int)
    v = np.floor((-s * (xx - x) + c * (yy - y)) / resolution).astype(int)
    inside = (u >= 0) & (v >= 0) & (u < rows.shape[1]) & (v < rows.shape[0])
    projected = np.full(xx.shape, -1, dtype=np.int8)
    projected[inside] = rows[v[inside], u[inside]]
    return projected


def map_metrics(projected, occupied):
    """Score the union of observed cells and its agreement with static ground truth."""
    grid = np.stack(projected)
    known_count = np.sum(grid >= 0, axis=0)
    known = known_count > 0
    free_domain = ~occupied
    observed_free = int(np.count_nonzero(known & free_domain))
    repeated = int(np.count_nonzero((known_count > 1) & free_domain))
    estimated_occupied = np.max(grid, axis=0) > 0
    correct = int(np.count_nonzero(known & (estimated_occupied == occupied)))
    occupied_union = int(np.count_nonzero(known & (estimated_occupied | occupied)))
    return {
        "coverage_pct": 100.0 * observed_free / np.count_nonzero(free_domain),
        "duplicate_cells": repeated,
        "duplicate_pct": 100.0 * repeated / observed_free if observed_free else 0.0,
        "map_accuracy_pct": 100.0 * correct / np.count_nonzero(known) if np.any(known) else None,
        "occupied_iou_pct": (
            100.0 * np.count_nonzero(known & estimated_occupied & occupied) / occupied_union
            if occupied_union else None
        ),
        "observed_free_cells": observed_free,
    }
