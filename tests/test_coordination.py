"""Pure-Python map fusion and assignment fixtures."""

import math

from multi_robot_coordination.allocation import Candidate, allocate
from multi_robot_coordination.fusion import AlignedMap, align_geometry, fuse_maps
from multi_robot_coordination.planning import candidates_for
from multi_robot_exploration import OccupancyGrid
from multi_robot_exploration.map_geometry import MapGeometry


def local_map(rows, resolution=1.0, x=0.0, y=0.0, heading=0.0):
    return AlignedMap(OccupancyGrid(rows, resolution), MapGeometry(x, y, heading, resolution))


def test_fusion_preserves_known_values_and_prefers_obstacles():
    first = local_map([[0, -1, 0], [100, 0, -1]])
    second = local_map([[100, 20, -1], [-1, -1, 0]], x=1)
    expected = ((0, 100, 20, -1), (100, 0, -1, 0))
    assert fuse_maps([first, second], 1.0).grid.rows == expected
    assert fuse_maps([second, first], 1.0).grid.rows == expected


def test_fusion_uses_rotation_spawn_and_nonzero_source_origin():
    initial = local_map([[100, 0]], x=1.0, y=2.0)
    aligned = align_geometry(initial.geometry, (4.0, -2.0, math.pi / 2))
    fused = fuse_maps([AlignedMap(initial.grid, aligned)], 1.0)
    assert (fused.geometry.x, fused.geometry.y) == (1.0, -1.0)
    assert fused.grid.rows == ((100,), (0,))


def test_mixed_resolution_fusion_retains_fine_obstacle():
    coarse = local_map([[0, 0]], 1.0)
    fine = local_map([[100, 0], [0, 0]], 0.25)
    assert fuse_maps([coarse, fine], 1.0).grid.rows == ((100, 0),)
    assert fuse_maps([coarse], 0.5).grid.rows == ((0, 0, 0, 0), (0, 0, 0, 0))


def option(robot, region, goal, cost=4, size=10):
    return Candidate(robot, region, goal, goal, 0.0, cost, size)


def test_allocate_greedily_reserves_distinct_regions_and_targets():
    first = option("robot1", (1.0, 1.0), (0.0, 1.0), cost=1)
    conflict = option("robot2", (1.0, 1.1), (2.0, 1.0), cost=2)
    target_conflict = option("robot2", (5.0, 5.0), (0.3, 1.0), cost=3)
    second = option("robot2", (5.0, 5.0), (4.0, 5.0), cost=4)
    options = [second, conflict, target_conflict, first]
    assert allocate(options) == (first, second)
    assert allocate(options, [first]) == (second,)
    assert allocate([conflict]) == (conflict,)


def test_allocate_ties_are_deterministic_and_empty_pool_has_no_work():
    first = option("robot1", (1.0, 1.0), (0.0, 1.0))
    second = option("robot2", (1.0, 1.0), (2.0, 1.0))
    assert allocate([second, first]) == allocate([first, second]) == (first,)
    assert allocate([]) == ()


def test_candidate_keeps_nav2_endpoint_inside_robot_local_observed_space():
    shared = local_map([[0] * 20 for _ in range(8)] + [[-1] * 20], 0.1)
    local = local_map([[0] * 12 for _ in range(8)] + [[-1] * 12], 0.1)
    start = (0.45, 0.25)
    goals = candidates_for("robot1", shared, local, (0.0, 0.0, 0.0), start, [])
    assert goals
    assert all(local.geometry.to_cell(*goal.local_goal) in local.grid.traversable(0.14) for goal in goals)
    blocked_start = local_map([[-1] * 12 for _ in range(9)], 0.1)
    assert candidates_for("robot1", shared, blocked_start, (0.0, 0.0, 0.0), start, []) == []
