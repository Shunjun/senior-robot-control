"""Geometry in metres, independent of ROS."""

from math import pi

import numpy as np
from senior_contracts.snapshot import RobotPosePayload, VehicleDimensions

from minimal_vehicle.frontier import Frontier, contains, world
from minimal_vehicle.raster import Geometry, Raster


def pose(x, y, yaw=0.0):
    return RobotPosePayload(x=x, y=y, yaw=yaw)


def scene(cells, length=0.5, width=0.5):
    rows, cols = cells.shape
    grid = Geometry(cols, rows, 0.1, 0, 0, 0)
    return Frontier(
        Raster.build(grid, cells.tobytes(), version=2),
        VehicleDimensions(length_m=length, width_m=width),
    )


def test_rotated_half_open_grid():
    grid = Geometry(10, 20, 0.1, 4, -3, pi / 4)
    center = world(grid, 9.5, 19.5, 0)
    assert np.allclose(
        (center.x, center.y, center.yaw), (4 - 1 / np.sqrt(2), -3 + 2.9 / np.sqrt(2), pi / 4)
    )
    assert contains(grid, center)
    assert contains(grid, world(grid, 0, 2.5, 0))
    assert not contains(grid, world(grid, 10, 2.5, 0))
    assert not contains(grid, world(grid, -0.1, 2.5, 0))


def test_width_uses_both_walls_and_inferred_free_space():
    cells = np.zeros((50, 50), dtype=np.uint8)
    cells[10:15, :40] = 1
    cells[9, :40] = 3
    cells[15, :39] = 4
    cells[15:21, 39] = 1  # Long frontier, narrow throat behind it.
    cells[30:37, :39] = 2
    cells[33, 39] = 2  # One frontier cell, room for the whole vehicle.
    cells[29, :40] = 3
    cells[37, :40] = 4
    front = scene(cells)
    assert not front.cells.flags.writeable
    choices = front.candidates(pose(2, 1), pose(6, 1))
    forward = [p for p in choices if p.x > 3]
    assert any(np.isclose(p.x, 4 - 0.275) for p in forward)
    assert all(3 < p.y < 3.7 and p.x <= 4 - 0.275 for p in forward)


def test_oriented_footprint_includes_cell_area():
    cells = np.ones((40, 40), dtype=np.uint8)
    cells[16, :] = 3
    cells[27, :] = 4  # The rotated corner overlaps this row but misses its cell centres.
    front = scene(cells, length=0.8, width=0.5)
    assert front.fits(pose(2, 2.2))
    assert not front.fits(pose(2, 2.2, pi / 4))


def test_representative_openings_include_detour():
    cells = np.ones((100, 100), dtype=np.uint8)
    cells[:, -1] = 4
    front = scene(cells)
    choices = front.candidates(pose(5, 5), pose(12, 5))
    assert any(p.x < 1 for p in choices)
    assert any(p.y > 9 for p in choices)
    assert len(choices) < 10


def test_path_length_and_intermediate_bottleneck():
    cells = np.ones((60, 60), dtype=np.uint8)
    cells[33, 30] = 4
    front = scene(cells)
    start, end, goal = pose(1, 2), pose(5, 2), pose(9, 2)
    direct = front.score([start, pose(4.95, 2)], end, goal, 0.25)
    detour = front.score([start, pose(2, 3), pose(4, 3), end], end, goal, 0.25)
    assert direct < detour
    assert np.allclose([direct.bottleneck, detour.bottleneck], [1.3, 0.3])
    assert np.isclose(detour.remaining_and_travel, 6 + 2 * np.sqrt(2))


def test_planner_tolerance_is_not_controller_plus_planner():
    front = scene(np.ones((60, 60), dtype=np.uint8))
    assert front.score([pose(1, 1), pose(4.7, 2)], pose(5, 2), pose(9, 2), 0.25) is None


def test_sparse_path_cannot_cross_throat_narrower_than_body():
    cells = np.ones((60, 60), dtype=np.uint8)
    cells[:18, 30] = 4
    cells[22:, 30] = 3
    front = scene(cells)
    a, b = pose(1, 2), pose(5, 2)
    assert not front.fits(pose(3.05, 2))
    assert front.score([a, b], b, pose(7, 2), 0.25) is None


def test_diagonal_opening_has_a_reachable_oriented_representative():
    y, x = np.indices((100, 100))
    cells = np.full((100, 100), 4, dtype=np.uint8)
    cells[abs(x - y) <= 5] = 1
    cells[x + y >= 140] = 0
    front = scene(cells, length=0.8, width=0.5)
    start, final = pose(3, 3), pose(12, 12)
    assert front.usable(pose(6.55, 6.55, pi / 4))
    diagonal = [p for p in front.candidates(start, final) if np.isclose(p.yaw, pi / 4)]
    assert diagonal
    p = diagonal[0]
    assert front.usable(p)
    # Project to the inward steps x+y=14 m. The front face just reaches them.
    assert np.isclose((14 - p.x - p.y) / np.sqrt(2), 0.44)
    score = front.score([start, p], p, final, 0.25)
    assert score is not None
    assert np.isclose(score.bottleneck, 0.5 / np.sqrt(2))


def test_translated_unrotated_grid_excludes_upper_edge():
    grid = Geometry(10, 10, 0.03, -5, 0, 0)
    assert not contains(grid, world(grid, 10, 5, 0))
