"""Single-floor, online occupancy mapping and frontier routing (row, column)."""
import math
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Frontier:
    cell: tuple
    support: set
    visible: set


class Grid:
    def __init__(self, resolution=.30, side=480, radius=8.0):
        self.res = resolution
        self.side = side
        self.radius = radius
        self.votes = np.zeros((side, side), np.int16)
        self.version = 0
        # Same range as the map. Precompute the rays once for all candidate views.
        angles = np.deg2rad(np.arange(0, 360, 2))[:, None]
        steps = np.arange(1, int(radius / resolution) + 1)
        self.rays = (np.rint(np.sin(angles)*steps).astype(int),
                     np.rint(np.cos(angles)*steps).astype(int))

    def cell(self, x, y):
        return (math.floor(y / self.res) + self.side // 2,
                math.floor(x / self.res) + self.side // 2)

    def xy(self, cell):
        row, col = cell
        return ((col - self.side // 2 + .5) * self.res,
                (row - self.side // 2 + .5) * self.res)

    def inside(self, cell):
        return all(0 <= value < self.side for value in cell)

    def waypoint(self, route, lookahead):
        start, bend = self.xy(route[0]), self.xy(route[1])
        fraction = min(1., lookahead / math.dist(start, bend))
        return tuple(a+(b-a)*fraction for a,b in zip(start, bend))

    def update(self, origin, points, peer):
        # Garage sensor height 0.75 m. Cast each azimuth only to its
        # first body-height return, or to the furthest ground return.
        x, y, z = origin
        start = self.cell(x, y)
        if not self.inside(start):
            return
        dx, dy, dz = points[:, 0]-x, points[:, 1]-y, points[:, 2]-z
        distance = np.hypot(dx, dy)
        keep = (distance > .55) & (dz >= -.95) & (dz < .5)
        azimuth = np.mod(np.arctan2(dy[keep], dx[keep]), 2*math.pi)
        bins = np.minimum((azimuth * 360/(2*math.pi)).astype(int), 359)
        ranges = distance[keep]
        wall = dz[keep] > -.53
        teammate = np.zeros(len(ranges), bool)
        if peer is not None:
            teammate = np.hypot(points[keep, 0]-peer[0], points[keep, 1]-peer[1]) < .65
        far = np.zeros(360)
        near = np.full(360, np.inf)
        dynamic = np.full(360, np.inf)
        np.maximum.at(far, bins, ranges)
        np.minimum.at(near, bins[wall], ranges[wall])
        np.minimum.at(dynamic, bins[teammate], ranges[teammate])
        lengths = np.minimum.reduce([far, near, dynamic, np.full(360, self.radius)])
        # Keep the measured bearing at the chosen return. Using the bin
        # centre can move a wall on a cell boundary into its neighbour.
        bearings = np.radians(np.arange(360)+.5)
        selected = ranges == np.minimum.reduce([far, near, dynamic])[bins]
        bearings[bins[selected]] = azimuth[selected]
        free = np.zeros_like(self.votes, np.uint8)
        occupied = np.zeros_like(free)
        cv2.circle(free, start[::-1], 1, 1, -1)
        for direction in np.flatnonzero(lengths):
            angle = bearings[direction]
            length = lengths[direction]
            end = self.cell(x + length*math.cos(angle), y + length*math.sin(angle))
            cv2.line(free, start[::-1], end[::-1], 1)
            if self.inside(end) and near[direction] <= length and near[direction] < dynamic[direction]:
                occupied[end] = 1
        self.votes += np.where(occupied, 4, -free.astype(np.int16))
        np.clip(self.votes, -6, 10, out=self.votes)
        self.version += 1

    def occupancy(self):
        result = np.full(self.votes.shape, -1, np.int8)
        result[self.votes < 0] = 0
        result[self.votes > 0] = 100
        return result

    def layers(self):
        clearance = cv2.distanceTransform((self.votes <= 0).astype('uint8'), cv2.DIST_L2, 5)*self.res
        safe = (self.votes < 0) & (clearance > .52)
        return safe, clearance

    def visible_unknown(self, center):
        """Count unknown cells once, stopping each ray at its first wall."""
        y, x = self.rays[0] + center[0], self.rays[1] + center[1]
        inside = (y >= 0) & (y < self.side) & (x >= 0) & (x < self.side)
        values = np.ones(y.shape, self.votes.dtype)
        values[inside] = self.votes[y[inside], x[inside]]
        visible = (values == 0) & ~np.maximum.accumulate(values > 0, axis=1)
        return set(zip(y[visible].tolist(), x[visible].tolist()))

    def frontiers(self, safe):
        unknown = (self.votes == 0).astype('uint8')
        # Ignore narrow holes in otherwise surveyed floor and speckle behind columns.
        kernel = np.ones((3, 3), np.uint8)
        open_unknown = cv2.morphologyEx(unknown, cv2.MORPH_OPEN, kernel)
        edge = safe & (cv2.dilate(open_unknown, kernel) > 0)
        # Split long continuous fronts into assignable observation patches.
        blocks = {}
        for row, col in zip(*np.nonzero(edge)):
            blocks.setdefault((row//12, col//12), []).append((int(row), int(col)))
        result = []
        for cells in blocks.values():
            patch = np.zeros((12, 12), np.uint8)
            for row, col in cells:
                patch[row%12, col%12] = 1
            count, labels = cv2.connectedComponents(patch)
            for label in range(1, count):
                group = [p for p in cells if labels[p[0]%12, p[1]%12] == label]
                if len(group) < 3:
                    continue
                cy, cx = np.mean(group, axis=0)
                center = min(group, key=lambda p: (p[0]-cy)**2 + (p[1]-cx)**2)
                visible = self.visible_unknown(center)
                if len(visible)*self.res**2 >= 4.0:
                    result.append(Frontier(center, set(group), visible))
        return result


def routes(safe, start, goals):
    """Unit-cost four-neighbour shortest paths; unknown and inflated cells stay closed."""
    pending = set(goals)
    parent = {start: None}
    queue = deque([start])
    height, width = safe.shape
    found = {}
    if not (0 <= start[0] < height and 0 <= start[1] < width and safe[start]):
        return found
    while queue and pending:
        cell = queue.popleft()
        if cell in pending:
            pending.remove(cell)
            path = [cell]
            while path[-1] != start:
                path.append(parent[path[-1]])
            found[cell] = path[::-1]
        y, x = cell
        for p in ((y+1, x), (y-1, x), (y, x+1), (y, x-1)):
            if 0 <= p[0] < height and 0 <= p[1] < width and safe[p] and p not in parent:
                parent[p] = cell
                queue.append(p)
    return found


def clear_line(safe, start, end):
    """Check every cell crossed between cell centres, including both sides of corners."""
    y, x = start
    dy, dx = abs(end[0]-y), abs(end[1]-x)
    sy, sx = (1 if end[0] > y else -1), (1 if end[1] > x else -1)
    ty, tx = dx, dy
    while (y, x) != end:
        if tx == ty and not (safe[y+sy, x] and safe[y, x+sx]):
            return False
        step_y, step_x = ty <= tx, tx <= ty
        if step_y:
            y += sy
            ty += 2*dx
        if step_x:
            x += sx
            tx += 2*dy
        if not safe[y, x]:
            return False
    return True


def shortcuts(safe, path):
    """Pull a grid path taut, retaining the necessary bends around walls."""
    bends = [path[0]]
    i = 0
    while i < len(path)-1:
        # Long return paths can span hundreds of cells. Probe at increasing
        # distances, then refine the last unobstructed segment.
        j = i+1
        while j < len(path)-1:
            end = min(len(path)-1, i+2*(j-i))
            if clear_line(safe, path[i], path[end]):
                j = end
                continue
            while end-j > 1:
                mid = (end+j)//2
                if clear_line(safe, path[i], path[mid]):
                    j = mid
                else:
                    end = mid
            break
        bends.append(path[j])
        i = j
    return bends


def trace(bends):
    """Dense cells for the passage manager, also when a shortcut crosses a corridor."""
    result = [bends[0]]
    for (y,x), (v,u) in zip(bends, bends[1:]):
        n = max(abs(v-y), abs(u-x))
        result.extend((round(y+(v-y)*i/n), round(x+(u-x)*i/n)) for i in range(1, n+1))
    return result


def length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))
