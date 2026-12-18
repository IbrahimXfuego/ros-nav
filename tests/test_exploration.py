"""Phase 3 tests with explicit occupancy grids and an independent BFS oracle."""

from collections import deque
import math
import random

import pytest

from multi_robot_exploration import OccupancyGrid, PathResult, astar, detect_frontiers, rank_frontiers


def grid(*rows, resolution=0.10):
    values = {".": 0, "#": 100, "?": -1}
    return OccupancyGrid([[values[cell] for cell in row] for row in rows], resolution)


def test_grid_snapshots_input_and_uses_xy_coordinates():
    source = [[0, 35, 100], [0, -1, 0]]
    occupancy = OccupancyGrid(source, 0.1)
    source[1][1] = 0
    assert (occupancy.width, occupancy.height) == (3, 2)
    assert occupancy.occupancy((1, 1)) == -1
    assert occupancy.traversable(0.0) == {(0, 0), (0, 1), (2, 1)}
    with pytest.raises(IndexError):
        occupancy.occupancy((-1, 0))


@pytest.mark.parametrize(
    ("rows", "resolution"),
    [([], .1), ([[]], .1), ([[0], [0, 0]], .1), ([[101]], .1),
     ([[-2]], .1), ([[0.5]], .1), ([[0]], 0), ([[0]], math.nan)],
)
def test_malformed_grid(rows, resolution):
    with pytest.raises(ValueError):
        OccupancyGrid(rows, resolution)


def test_shortest_detour_uses_only_axial_steps():
    occupancy = grid(".....", ".##?.", ".....")
    result = astar(occupancy, (0, 1), (4, 1))
    assert result.cost == 6
    assert result.path[0] == (0, 1)
    assert result.path[-1] == (4, 1)
    assert all(occupancy.occupancy(cell) == 0 for cell in result.path)
    assert all(math.dist(a, b) == 1 for a, b in zip(result.path, result.path[1:]))


@pytest.mark.parametrize(
    ("start", "goal"),
    [((-1, 0), (0, 0)), ((0, 0), (5, 0)), ((0, 0), (1, 0)),
     ((2, 1), (3, 0)), ((0, 0), (3, 0)), ((0, 0), (0, 1)), ((0.0, 0), (0, 0))],
)
def test_invalid_blocked_and_unreachable_endpoints(start, goal):
    occupancy = grid(".?#.", "##?.")
    assert astar(occupancy, start, goal) == PathResult((), None)


def test_start_equals_goal():
    occupancy = grid(".?")
    assert astar(occupancy, (0, 0), (0, 0)) == PathResult(((0, 0),), 0)
    assert astar(occupancy, (1, 0), (1, 0)) == PathResult((), None)


def test_robot_clearance_rejects_narrow_passage():
    occupancy = grid("...........", "...........", "...........", "....###....", "...........",
                     "....###....", "...........", "...........", "...........")
    start, goal = (2, 4), (8, 4)
    assert astar(occupancy, start, goal, clearance_m=0.049).cost == 6
    assert astar(occupancy, start, goal, clearance_m=0.05).cost == 12
    assert astar(occupancy, start, goal, clearance_m=0.14).cost == 12
    assert {start, goal} <= occupancy.traversable(0.15)
    assert astar(occupancy, start, goal, clearance_m=0.15).cost is None
    assert astar(occupancy, (0, 4), start, clearance_m=0.05).cost is None


def test_clearance_measures_distance_to_square_corners():
    occupancy = grid(".....", ".....", "..#..", ".....", ".....")
    assert (1, 1) in occupancy.traversable(0.07)
    assert (1, 1) not in occupancy.traversable(0.071)
    assert (1, 2) not in occupancy.traversable(0.05)


@pytest.mark.parametrize("clearance", [-0.01, math.nan, math.inf])
def test_invalid_clearance(clearance):
    with pytest.raises(ValueError):
        astar(grid("."), (0, 0), (0, 0), clearance_m=clearance)


def test_frontiers_use_only_in_map_unknown_and_do_not_join_diagonally():
    occupancy = grid(".?#", "?.#", "###")
    assert detect_frontiers(occupancy) == (((0, 0),), ((1, 1),))
    assert detect_frontiers(grid("...", "...")) == ()
    assert detect_frontiers(grid(".#", "#?")) == ()


def test_rank_uses_cluster_size_over_shortest_path_cost():
    occupancy = grid("?????????", ".........", ".........", ".........", "####.####", "####?####")
    ranked = rank_frontiers(occupancy, (4, 3))
    large, near = ranked
    assert (large.goal, large.size, large.cost, large.score) == ((4, 1), 9, 2, 3.0)
    assert (near.goal, near.size, near.cost, near.score) == ((4, 4), 1, 1, 0.5)


def test_selects_a_clear_standoff_and_skips_disconnected_cluster():
    occupancy = grid("#############", "#....?#...??#", "#....?#...??#", "#....?#...??#",
                     "#....?#...??#", "#....?#...??#", "#############")
    ranked = rank_frontiers(occupancy, (2, 3), clearance_m=0.06, max_standoff_cells=1)
    assert len(detect_frontiers(occupancy)) == 2
    assert len(ranked) == 1
    assert ranked[0].goal == (3, 3)
    assert ranked[0].path == ((2, 3), (3, 3))
    assert all(cell in occupancy.traversable(0.06) for cell in ranked[0].path)
    assert rank_frontiers(occupancy, (2, 3), clearance_m=0.06, max_standoff_cells=0) == ()


def test_no_reachable_frontiers_and_invalid_standoff():
    occupancy = grid("..#.?", "..#.?", "..#.?", resolution=1.0)
    assert detect_frontiers(occupancy)
    assert rank_frontiers(occupancy, (0, 1)) == ()
    assert rank_frontiers(occupancy, (2, 1)) == ()
    with pytest.raises(ValueError):
        rank_frontiers(occupancy, (0, 1), max_standoff_cells=-1)


def bfs_cost(rows, start, goal):
    pending = deque([(start, 0)])
    visited = {start}
    while pending:
        (x, y), cost = pending.popleft()
        if (x, y) == goal:
            return cost
        for cx, cy in ((x, y - 1), (x, y + 1), (x - 1, y), (x + 1, y)):
            if (0 <= cy < len(rows) and 0 <= cx < len(rows[0])
                    and rows[cy][cx] == 0 and (cx, cy) not in visited):
                visited.add((cx, cy))
                pending.append(((cx, cy), cost + 1))
    return None


def test_astar_matches_reference_bfs_on_seeded_grids():
    random_source = random.Random(187)
    for _ in range(100):
        rows = [random_source.choices([0, 100, -1], weights=[7, 2, 1], k=9) for _ in range(7)]
        rows[0][0] = rows[-1][-1] = 0
        start, goal = (0, 0), (8, 6)
        result = astar(OccupancyGrid(rows, 0.1), start, goal)
        assert result.cost == bfs_cost(rows, start, goal)
        if result.cost is not None:
            assert len(result.path) == result.cost + 1


def test_rank_can_choose_an_alternate_approach_to_the_same_frontier():
    occupancy = grid("?????", ".....", ".....", ".....")
    original, = rank_frontiers(occupancy, (2, 3))
    alternate, = rank_frontiers(occupancy, (2, 3), excluded_goals={(2, 1)})
    assert original.goal == (2, 1)
    assert alternate.goal == (2, 2)
    assert alternate.cells == original.cells


def test_map_geometry_round_trips_rotated_cells_and_floors_outside():
    from multi_robot_exploration.map_geometry import MapGeometry

    geometry = MapGeometry(-2.0, 4.0, math.pi / 2, 0.1)
    assert geometry.to_map((2, 3)) == pytest.approx((-2.35, 4.25))
    assert geometry.to_cell(*geometry.to_map((2, 3))) == (2, 3)
    assert geometry.to_cell(*geometry.to_map((-1, 0))) == (-1, 0)
