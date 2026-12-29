"""Frontier identity, exclusive allocation, and narrow-passage reservations."""
import itertools
import math

import cv2
import numpy as np

from .grid import length, routes, shortcuts, trace


class TaskBook:
    def __init__(self):
        self.tasks = {}
        self.next_id = 1

    def update(self, observations):
        # Match one-to-one. Splits inherit at most one old ID.
        pairs = []
        for old_id, old in self.tasks.items():
            for index, obs in enumerate(observations):
                distance = math.dist(old.cell, obs.cell)
                overlap = len(old.support & obs.support)
                if overlap or distance <= 3:
                    pairs.append((-overlap, distance, old_id, index))
        current, used = {}, set()
        for _, _, old_id, index in sorted(pairs):
            if old_id not in current and index not in used:
                current[old_id] = observations[index]
                used.add(index)
        for index, obs in enumerate(observations):
            if index not in used:
                current[self.next_id] = obs
                self.next_id += 1
        self.tasks = current
        return current


def heading(path):
    a, b = path[:2]
    return math.atan2(b[0]-a[0], b[1]-a[1])


def allocation(robots, options, tasks, previous, res, weights, released=(),
               headings=None, radius=8.):
    """Prefer two distinct jobs, then compare gain, detour and separation."""
    choices = [[None] + list(options[r]) for r in robots]
    best, best_count, best_score = {}, -1, -float('inf')
    old_score = None
    old = {r: previous.get(r) for r in robots}
    utility = {}
    # Score each route once. Moving frontiers can change ID without changing direction.
    distances = {(r,i): length(path)*res for r in robots for i,path in options[r].items()}
    for (r,i), distance in distances.items():
        nearest = min(distances.get((peer,i), math.inf) for peer in robots)
        turn = 0.
        if headings and r in headings:
            turn = 1 - math.cos(heading(options[r][i]) - headings[r])
        # Pay for route length plus extra travel relative to the closest bidder.
        utility[r,i] = (len(tasks[i].visible)*res**2 * weights['gain']
                        - weights['travel']*(distance + distance-nearest)
                        - weights['turn']*turn
                        - weights['switch']*(old[r] not in (None,i))
                        + weights['handoff']*(i in released))
    conflicts = {}
    for ids in itertools.product(*choices):
        proposal = dict(zip(robots, ids))
        selected = [i for i in ids if i is not None]
        if len(selected) != len(set(selected)):
            continue
        score = sum(utility[r,i] for r,i in proposal.items() if i is not None)
        if len(selected) == 2:
            pair = tuple(sorted(selected))
            if pair not in conflicts:
                a, b = (tasks[i] for i in pair)
                gap = max(0., 2*radius - math.dist(a.cell, b.cell)*res)
                common = len(a.visible & b.visible) if gap else 0
                conflicts[pair] = common*res**2*weights['gain'] + weights['separation']*gap
            score -= conflicts[pair]
        if proposal == old:
            old_score = score
        # First maximize the number of distinct jobs, then their joint utility.
        if (len(selected), score) > (best_count, best_score):
            best_count, best_score, best = len(selected), score, proposal
    # Retain a feasible assignment when the gain is too small to justify a switch.
    if (old_score is not None
            and best_count == sum(i is not None for i in old.values())
            and best_score-old_score < abs(old_score)*weights['hysteresis']):
        return old
    return best


def corridors(grid, safe, half_width):
    # Opposing walls along a map axis distinguish a passage from a single wall.
    wall = grid.votes > 0
    span = 2 * half_width/grid.res
    def between_walls(rows):
        column = np.arange(rows.shape[1])
        left = np.maximum.accumulate(np.where(rows, column, -rows.shape[1]), axis=1)
        right = np.minimum.accumulate(np.where(rows, column, 2*rows.shape[1])[:, ::-1],
                                      axis=1)[:, ::-1]
        return (right-left <= span) & ~rows
    narrow = between_walls(wall) | between_walls(wall.T).T
    return cv2.connectedComponents((narrow & safe).astype('uint8'))[1]


class Passage:
    def __init__(self):
        self.owners = {}

    def resolve(self, labels, positions, paths, horizon):
        # Labels may change on every map update. Store a cell inside each
        # reserved component, then resolve its new label before arbitration.
        current = {}
        for anchor, owner in self.owners.items():
            label = labels[anchor]
            if label:
                current[label] = owner
        requests = {}
        for r, cell in positions.items():
            for step, p in enumerate(paths.get(r, [cell])[:horizon]):
                label = labels[p]
                if label:
                    requests.setdefault(label, {})[r] = (step, p)
                    break
        held, waiting = {}, {}
        for label, candidates in requests.items():
            occupants = sorted(r for r, cell in positions.items() if labels[cell] == label)
            owner = current.get(label)
            if occupants:
                owner = owner if owner in occupants else occupants[0]
            elif owner not in candidates:
                owner = min(candidates, key=lambda r: (candidates[r][0], r))
            held[candidates[owner][1]] = owner
            for r in candidates:
                if r != owner:
                    waiting[r] = owner
        self.owners = held
        return waiting


class Planner:
    def __init__(self, grid, weights):
        self.grid, self.weights = grid, weights
        self.book, self.passage = TaskBook(), Passage()
        self.previous, self.progress, self.cooldowns = {}, {}, {}
        self.revision = 0
        self.transfers = {}
        self.events = []
        self.last_version = 0
        self.headings = {}

    def plan(self, positions, active, now):
        safe, clearance = self.grid.layers()
        old_tasks = self.book.tasks
        self.events = []
        tasks = self.book.update(self.grid.frontiers(safe))
        labels = corridors(self.grid, safe, self.weights['passage_half_width'])
        options = {}
        released = {i for r, i in self.previous.items() if r not in active and i in tasks}
        for task in released:
            self.transfers[task] = now+20
        self.transfers = {i:t for i,t in self.transfers.items() if i in tasks and t>now}
        self.cooldowns = {key:t for key,t in self.cooldowns.items() if t>now}
        reachable = set()
        for r in active:
            traversable = safe.copy()
            # A new return may put our current free cell inside the inflated
            # margin. Permit a short, strictly uphill exit to normal clearance.
            start = positions[r]
            if not safe[start] and self.grid.votes[start] < 0:
                fringe = [start]
                traversable[start] = True
                for y,x in fringe:
                    if safe[y,x]:
                        continue
                    for p in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)):
                        if (self.grid.inside(p) and not traversable[p]
                                and self.grid.votes[p] < 0 and math.dist(start,p) <= 3
                                and clearance[p] > clearance[y,x]):
                            traversable[p] = True
                            fringe.append(p)
            for other, cell in positions.items():
                if other != r:
                    if other not in active:
                        occupied = labels[cell]
                        if occupied and labels[start] != occupied:
                            traversable[labels == occupied] = False
                    cv2.circle(traversable.view('uint8'), cell[::-1],
                               math.ceil(.75/self.grid.res), 0, -1)
            paths = routes(traversable, positions[r], [obs.cell for obs in tasks.values()])
            candidates = {i:paths[obs.cell] for i, obs in tasks.items()
                          if obs.cell in paths and len(paths[obs.cell]) > 2}
            reachable.update(candidates)
            options[r] = {i:shortcuts(traversable, path) for i,path in candidates.items()
                          if (r,i) not in self.cooldowns}
        self.reachable = len(reachable)
        if len(active) == 1:
            robot = active[0]
            pending = {i:path for i,path in options[robot].items() if i in self.transfers}
            if pending:
                options[robot] = pending
        chosen = allocation(active, options, tasks, self.previous,
                            self.grid.res, self.weights, self.transfers, self.headings, self.grid.radius)
        paths = {r:options[r][i] for r,i in chosen.items() if i is not None}
        dense = {r:trace(path) for r,path in paths.items()}
        waiting = self.passage.resolve(labels, positions, dense, math.ceil(6./self.grid.res)+1)
        reasons = {}
        for r in positions:
            task = chosen.get(r)
            if r not in active:
                reasons[r] = 'unavailable'
            elif task is None:
                reasons[r] = 'idle' if self.reachable else 'no_reachable_task'
            elif r in waiting:
                reasons[r] = 'yield_to_' + waiting[r]
            elif task in self.transfers:
                reasons[r] = 'handoff'
                self.transfers.pop(task)
            elif task != self.previous.get(r):
                reasons[r] = 'assign'
            else:
                reasons[r] = 'retain'
            if task is None or r in waiting:
                self.progress.pop(r, None)
                continue
            old_task, cell, since = self.progress.get(r, (None,None,now))
            if task != old_task or math.dist(positions[r], cell) >= 2:
                self.progress[r] = (task, positions[r], now)
            elif now-since > self.weights['stall_seconds']:
                self.cooldowns[r,task] = now+15
                chosen[r] = None
                paths.pop(r)
                reasons[r] = 'stalled'
                self.progress.pop(r)
        for r, old_id in self.previous.items():
            if old_id is None or chosen.get(r) == old_id:
                continue
            old = old_tasks.get(old_id)
            if r not in active:
                change = 'release'
            elif old_id not in tasks and old and math.dist(positions[r], old.cell)*self.grid.res <= 1:
                observed = any(self.grid.votes[cell] != 0 for cell in old.visible)
                change = 'observed' if observed and self.grid.version > self.last_version else 'retired'
            elif old_id not in tasks:
                change = 'retired'
            else:
                change = 'reassign'
            self.events.append(dict(robot=r, task=old_id, change=change))
        self.headings = {r:heading(path) for r,path in paths.items() if r not in waiting}
        self.last_version = self.grid.version
        if chosen != self.previous:
            self.revision += 1
        self.previous = chosen.copy()
        return chosen, paths, waiting, reasons
