#!/usr/bin/env python3
import unittest

import cv2
import numpy as np

from garage_team.coordination import Passage, TaskBook, allocation, corridors
from garage_team.grid import Frontier, Grid, routes


class Frontiers(unittest.TestCase):
    def test_ray_hits_wall_and_stops(self):
        grid = Grid(.25, 80)
        xyz = np.array([[2.,0.,.6],[4.,0.,0.]])
        grid.update((0,0,.75), xyz, None)
        cells = [grid.cell(x,0) for x in (1,2,3)]
        self.assertEqual([grid.occupancy()[p] for p in cells], [0,100,-1])
        grid = Grid(.25, 80)
        grid.update((0,0,.75), xyz, (2,0,.75))
        self.assertFalse((grid.votes > 0).any())
        self.assertEqual(grid.occupancy()[cells[2]], -1)

    def test_route_around_wall(self):
        safe = np.ones((8,8), bool)
        safe[1:,3] = False
        goal = (6,6)
        path = routes(safe,(6,1),[goal])[goal]
        self.assertIn((0,3),path)
        safe[0,3] = False
        self.assertFalse(routes(safe,(6,1),[goal]))

    def test_distinct_branches_by_union_gain(self):
        tasks = {i:Frontier((0,i), set(), set(range(20))) for i in (1,2)}
        tasks[3] = Frontier((0,3), set(), set(range(20,40)))
        paths = {'a':{1:[1,2],2:[1,2,3]}, 'b':{2:[4,5],3:[4,6,7]}}
        weights = dict(travel=.28,shared_route=.6,switch=1.5,handoff=3,hysteresis=.15)
        self.assertEqual(allocation('ab',paths,tasks,{},'nearest',1,weights), {'a':1,'b':2})
        self.assertEqual(allocation('ab',paths,tasks,{},'cooperative',1,weights), {'a':1,'b':3})

    def test_frontier_identity_split(self):
        book = TaskBook()
        old = Frontier((2,3),{(2,2),(2,3),(2,4)},set())
        first = next(iter(book.update([old])))
        left = Frontier((2,2),{(2,2),(2,3)},set())
        right = Frontier((2,4),{(2,4)},set())
        new = book.update([right,left])
        self.assertEqual(new[first].cell,left.cell)
        self.assertEqual(len(new),2)

    def test_passage_stale_occupant_and_release(self):
        grid = Grid(.3,24)
        grid.votes[:] = -5
        grid.votes[8,5:18] = grid.votes[14,5:18] = 10
        safe,_ = grid.layers()
        labels = corridors(grid,safe,1.35)
        self.assertGreater(labels[11,10],0)
        a = [(11,x) for x in range(3,21)]
        b = [(11,x) for x in range(19,1,-1)]
        mgr = Passage()
        self.assertEqual(mgr.resolve(labels,{'a':a[0],'b':b[0]}, {'a':a,'b':b},12),{'b':'a'})
        # Wall shape/labels may change. Last-known occupant still owns the passage.
        positions = {'a':(11,10),'b':b[0]}
        self.assertEqual(mgr.resolve(labels*3,positions,{'b':b},12),{'b':'a'})
        positions['a'] = (11,2)
        self.assertEqual(mgr.resolve(labels,positions,{'b':b},12),{})
        self.assertEqual(list(mgr.owners.values()),['b'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
