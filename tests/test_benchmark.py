"""Coverage and map accuracy checks for the Phase 6 evaluator."""

from pathlib import Path

import numpy as np
import pytest

from multi_robot_coordination.benchmark import map_metrics, office_reference, project_to_reference


def test_known_free_domain_and_duplicate_observations():
    reference = np.array([[False, False], [False, True]])
    first = np.array([[0, 100], [-1, -1]])
    second = np.array([[0, -1], [0, 100]])
    result = map_metrics([first, second], reference)
    assert result["coverage_pct"] == 100
    assert result["duplicate_cells"] == 1
    assert result["duplicate_pct"] == pytest.approx(100 / 3)
    assert result["map_accuracy_pct"] == 75
    assert result["occupied_iou_pct"] == 50
    assert map_metrics([first], reference)["duplicate_pct"] == 0


def test_rotated_map_projection_keeps_outside_cells_unknown():
    rows = np.array([[0, 100]])
    x, y = np.meshgrid([0.5, 1.5], [0.5, 1.5])
    projected = project_to_reference(rows, 1.0, (1.0, 0.0, np.pi / 2), x, y)
    assert projected.tolist() == [[0, -1], [100, -1]]


def test_office_reference_uses_collision_geometry_from_sdf():
    world = Path(__file__).resolve().parents[1] / "src/multi_robot_bringup/worlds/phase1_office.sdf"
    x, y, occupied = office_reference(world)
    assert occupied.shape == (100, 100)
    obstacle = (abs(x + 1.0) < 0.20) & (abs(y + 2.0) < 0.30)
    open_floor = (abs(x + 3.0) < 0.20) & (abs(y + 2.0) < 0.30)
    assert np.all(occupied[obstacle])
    assert not np.any(occupied[open_floor])
