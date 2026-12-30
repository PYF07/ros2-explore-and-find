"""Decide where to drive next, using only the map and what the camera has seen."""

from collections import deque, namedtuple
import math

import cv2
import numpy as np

Region = namedtuple('Region', 'kind x y size goal_x goal_y goal_yaw cost')


class GridMap:
    """Occupancy grid with helpers to convert between metres and cells."""

    def __init__(self, data, resolution, origin_x, origin_y):
        self.data = data
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.free = (data >= 0) & (data < 50)
        self.unknown = data < 0
        self.occupied = data >= 50

    def to_cell(self, x, y):
        """Return (row, column) of a point in metres."""
        return (int((y - self.origin_y) / self.resolution),
                int((x - self.origin_x) / self.resolution))

    def to_point(self, row, column):
        """Return the centre of a cell in metres."""
        return (self.origin_x + (column + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def inside(self, row, column):
        """Tell if a cell is part of the map."""
        return 0 <= row < self.data.shape[0] and 0 <= column < self.data.shape[1]

    def safe(self, clearance):
        """Return the free cells that keep a distance to all obstacles."""
        distance = cv2.distanceTransform(
            (~self.occupied).astype(np.uint8), cv2.DIST_L2, 5) * self.resolution
        return self.free & (distance > clearance)

    def line_is_clear(self, x1, y1, x2, y2):
        """Tell if nothing blocks the view between two points."""
        steps = max(int(math.hypot(x2 - x1, y2 - y1) / self.resolution), 1)
        for i in range(steps):
            row, column = self.to_cell(x1 + (x2 - x1) * i / steps, y1 + (y2 - y1) * i / steps)
            if not self.inside(row, column) or self.occupied[row, column]:
                return False
        return True


class CameraCoverage:
    """Remember which places the camera has already looked at."""

    def __init__(self, fov, min_range, max_range, size=40.0, resolution=0.05):
        self.angles = np.linspace(-fov / 2, fov / 2, 60)
        self.ranges = np.arange(0.2, max_range, resolution)
        # Up close an object does not fit in the picture, so that does not count.
        self.useful = self.ranges >= min_range
        self.half = size / 2
        self.resolution = resolution
        cells = int(size / resolution)
        self.seen = np.zeros((cells, cells), dtype=bool)

    def update(self, grid, x, y, yaw):
        """Mark everything the camera sees from this pose."""
        angles = (yaw + self.angles)[:, None]
        px = x + np.cos(angles) * self.ranges
        py = y + np.sin(angles) * self.ranges
        rows = ((py - grid.origin_y) / grid.resolution).astype(int)
        columns = ((px - grid.origin_x) / grid.resolution).astype(int)
        inside = ((rows >= 0) & (rows < grid.data.shape[0])
                  & (columns >= 0) & (columns < grid.data.shape[1]))
        clear = np.zeros_like(inside)
        clear[inside] = grid.free[rows[inside], columns[inside]]
        visible = np.logical_and.accumulate(clear, axis=1) & self.useful
        r = ((py[visible] + self.half) / self.resolution).astype(int)
        c = ((px[visible] + self.half) / self.resolution).astype(int)
        self.seen[r, c] = True

    def seen_on(self, grid):
        """Return the seen cells in the shape of the given map."""
        rows, columns = np.indices(grid.data.shape)
        r = ((grid.origin_y + (rows + 0.5) * grid.resolution + self.half)
             / self.resolution).astype(int)
        c = ((grid.origin_x + (columns + 0.5) * grid.resolution + self.half)
             / self.resolution).astype(int)
        limit = self.seen.shape[0] - 1
        return self.seen[np.clip(r, 0, limit), np.clip(c, 0, limit)]


def driving_distance(safe, start, resolution):
    """Return the distance in metres from the start to every reachable cell."""
    distance = np.full(safe.shape, np.inf)
    height, width = safe.shape
    if not safe[start]:  # begin at the closest safe cell
        rows, columns = np.nonzero(safe)
        if rows.size == 0:
            return distance
        nearest = np.argmin((rows - start[0]) ** 2 + (columns - start[1]) ** 2)
        start = (rows[nearest], columns[nearest])
    distance[start] = 0.0
    queue = deque([start])
    while queue:
        row, column = queue.popleft()
        for r, c in ((row + 1, column), (row - 1, column), (row, column + 1), (row, column - 1)):
            if (0 <= r < height and 0 <= c < width
                    and safe[r, c] and distance[r, c] == np.inf):
                distance[r, c] = distance[row, column] + resolution
                queue.append((r, c))
    return distance


def frontier_cells(grid):
    """Return the free cells that touch unknown space."""
    near_unknown = cv2.dilate(grid.unknown.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    return grid.free & near_unknown


def unseen_cells(grid, coverage):
    """Return the free cells the camera has not looked at, without thin lines."""
    unseen = (grid.free & ~coverage.seen_on(grid)).astype(np.uint8)
    return cv2.morphologyEx(unseen, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)) > 0


def clusters(mask, min_cells):
    """Split a mask into connected groups of cells."""
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] >= min_cells:
            yield np.nonzero(labels == label)


def best_view(grid, reach_x, reach_y, travel, x, y, near, far):
    """Return the index of the best reachable cell to look at a point, or None."""
    gap = np.hypot(reach_x - x, reach_y - y)
    candidates = np.nonzero((gap >= near) & (gap <= far))[0]
    # Prefer a short way, but drive close to the target.
    for i in candidates[np.argsort(travel[candidates] + 2.0 * gap[candidates])][:40]:
        if grid.line_is_clear(reach_x[i], reach_y[i], x, y):
            return i
    return None


def find_regions(grid, coverage, robot, clearance, min_frontier, min_unseen, size_gain):
    """List all places worth driving to, the best one first."""
    distance = driving_distance(
        grid.safe(clearance), grid.to_cell(*robot), grid.resolution)
    reach_rows, reach_columns = np.nonzero(np.isfinite(distance))
    if reach_rows.size == 0:
        return []
    reach_x = grid.origin_x + (reach_columns + 0.5) * grid.resolution
    reach_y = grid.origin_y + (reach_rows + 0.5) * grid.resolution
    travel = distance[reach_rows, reach_columns]
    to_reachable = cv2.distanceTransform(
        (~np.isfinite(distance)).astype(np.uint8), cv2.DIST_L2, 5) * grid.resolution

    regions = []
    frontier_cells_needed = min_frontier / grid.resolution
    unseen_cells_needed = min_unseen / grid.resolution ** 2
    for kind, mask, needed, near, far in (
            ('frontier', frontier_cells(grid), frontier_cells_needed, 0.0, 0.8),
            ('unseen', unseen_cells(grid, coverage), unseen_cells_needed, 1.0, 2.2)):
        for rows, columns in clusters(mask, needed):
            size = rows.size * grid.resolution
            if kind == 'unseen':
                size *= grid.resolution
            # A group can reach deep into a room that is still closed off.
            # Only aim at the part next to the space the robot can reach.
            close = to_reachable[rows, columns] <= far
            rows, columns = rows[close], columns[close]
            if rows.size == 0:
                continue
            order = np.argsort((rows - rows.mean()) ** 2 + (columns - columns.mean()) ** 2)
            for cell in order[::max(order.size // 6, 1)]:  # the middle first
                x, y = grid.to_point(rows[cell], columns[cell])
                view = best_view(grid, reach_x, reach_y, travel, x, y, near, far)
                if view is not None:
                    regions.append(Region(
                        kind, x, y, size, reach_x[view], reach_y[view],
                        math.atan2(y - reach_y[view], x - reach_x[view]),
                        travel[view] - size_gain * size))
                    break
    return sorted(regions, key=lambda region: region.cost)
