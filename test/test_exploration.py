import math

from explore_and_find.exploration import (
    CameraCoverage,
    driving_distance,
    find_regions,
    frontier_cells,
    GridMap,
)
import numpy as np


def room():
    """Return a 4 x 4 m room with walls on three sides, open to the right."""
    data = np.zeros((80, 80), dtype=np.int8)
    data[0, :] = data[-1, :] = data[:, 0] = 100
    data[:, 60:] = -1
    return GridMap(data, 0.05, 0.0, 0.0)


def test_cells_and_points_match():
    grid = room()
    assert grid.to_cell(*grid.to_point(12, 34)) == (12, 34)


def test_frontier_is_next_to_unknown_space():
    rows, columns = np.nonzero(frontier_cells(room()))
    assert set(columns) == {59}
    assert rows.size == 78


def test_driving_distance_goes_around_walls():
    safe = np.ones((20, 20), dtype=bool)
    safe[:19, 10] = False
    distance = driving_distance(safe, (0, 0), 0.1)
    assert distance[0, 19] > 5.0
    assert not np.isfinite(distance[0, 10])


def test_camera_does_not_see_through_walls():
    grid = room()
    grid.data[:, 30] = 100
    grid = GridMap(grid.data, 0.05, 0.0, 0.0)
    coverage = CameraCoverage(math.radians(60), 0.9, 3.0)
    coverage.update(grid, 0.5, 2.0, 0.0)
    seen = coverage.seen_on(grid)
    assert not seen[40, 20]  # too close to count
    assert not seen[:, 31:].any()


def test_open_side_is_the_target():
    coverage = CameraCoverage(math.radians(60), 0.9, 3.0)
    regions = find_regions(room(), coverage, (1.0, 2.0), 0.3, 0.5, 0.25, 0.5)
    frontier = [r for r in regions if r.kind == 'frontier'][0]
    assert abs(frontier.x - 2.975) < 0.1
    assert abs(frontier.goal_yaw) < math.radians(60)


def test_door_to_a_partly_seen_room_is_not_skipped():
    data = np.full((80, 120), -1, dtype=np.int8)
    data[2:38, 2:78] = 0       # known room
    data[38:42, 2:78] = 100    # wall with a door
    data[38:42, 30:50] = 0
    data[42:78, 38:41] = 0     # narrow strip seen through the door
    data[:2, :80] = data[:40, :2] = data[:40, 78:80] = 100
    grid = GridMap(data, 0.05, 0.0, 0.0)
    coverage = CameraCoverage(math.radians(60), 0.9, 3.0)
    regions = find_regions(grid, coverage, (1.0, 1.0), 0.3, 0.5, 0.25, 0.5)
    frontier = [r for r in regions if r.kind == 'frontier']
    assert frontier
    assert 1.5 < frontier[0].x < 2.5


def test_camera_marks_what_it_sees_from_far_enough():
    grid = room()
    coverage = CameraCoverage(math.radians(60), 0.9, 3.0)
    coverage.update(grid, 0.5, 2.0, 0.0)
    seen = coverage.seen_on(grid)
    assert not seen[40, 20]  # 0.5 m away
    assert seen[40, 40]      # 1.5 m away
