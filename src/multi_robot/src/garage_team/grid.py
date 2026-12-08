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

    def cell(self, x, y):
        return (math.floor(y / self.res) + self.side // 2,
                math.floor(x / self.res) + self.side // 2)

    def xy(self, cell):
        row, col = cell
        return ((col - self.side // 2 + .5) * self.res,
                (row - self.side // 2 + .5) * self.res)

    def inside(self, cell):
        return all(0 <= value < self.side for value in cell)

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

    def frontiers(self, safe):
        unknown = (self.votes == 0).astype('uint8')
        edge = safe & (cv2.dilate(unknown, np.ones((3, 3), np.uint8)) > 0)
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
                visible = set()
                for angle in range(0, 360, 10):
                    ux, uy = math.cos(math.radians(angle)), math.sin(math.radians(angle))
                    for step in range(1, 11):
                        p = (round(center[0]+uy*step), round(center[1]+ux*step))
                        if not self.inside(p) or self.votes[p] > 0:
                            break
                        if self.votes[p] == 0:
                            visible.add(p)
                if visible:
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
