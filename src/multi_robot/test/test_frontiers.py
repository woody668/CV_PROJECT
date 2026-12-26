#!/usr/bin/env python3
import json
import unittest
from pathlib import Path

import cv2
import numpy as np

from garage_team.coordination import Passage, Planner, TaskBook, allocation, corridors
from garage_team.grid import Frontier, Grid, routes, shortcuts, clear_line, trace


WEIGHTS = dict(travel=.28, gain=.10, separation=.55, turn=3, switch=1.5,
               handoff=3, hysteresis=.15, passage_half_width=1.35, stall_seconds=10)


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

    def test_visibility_uses_map_range_and_wall_occlusion(self):
        grid = Grid(.3, 80, 8.)
        self.assertIn((40,60), grid.visible_unknown((40,40)))
        grid.votes[:,52] = 4
        visible = grid.visible_unknown((40,40))
        self.assertTrue(all(x < 52 for _,x in visible))
        self.assertNotIn((40,12), visible)
        self.assertTrue(all(grid.inside(p) for p in grid.visible_unknown((1,1))))

    def test_shortcut_and_lookahead(self):
        grid = Grid(.3, 80)
        safe = np.ones((80,80), bool)
        start, goal = (10,10), (50,40)
        path = routes(safe, start, [goal])[goal]
        self.assertEqual(shortcuts(safe, path), [start, goal])
        x,y = grid.xy(start)
        np.testing.assert_allclose(grid.waypoint([start, goal], 5.), (x+3,y+4))
        bend = (10,14)
        self.assertEqual(grid.waypoint([start, bend, goal], 5.), grid.xy(bend))

    def test_shortcut_cannot_cross_wall_or_clip_corner(self):
        safe = np.ones((12,12), bool)
        safe[1:,5] = False
        self.assertFalse(clear_line(safe, (1,4), (0,5)))
        self.assertFalse(clear_line(safe, (0,5), (1,4)))
        start, goal = (9,2), (9,9)
        path = shortcuts(safe, routes(safe, start, [goal])[goal])
        self.assertGreater(len(path), 2)
        self.assertTrue(all(clear_line(safe,a,b) for a,b in zip(path,path[1:])))
        self.assertIn((0,5), trace(path))

    def test_prefer_forward_when_frontier_id_changes(self):
        tasks = {i:Frontier((5,i), set(), set()) for i in (1,9)}
        options = {'a':{i:[(5,5), t.cell] for i,t in tasks.items()}}
        chosen = allocation(['a'], options, tasks, {'a':12},
                            .3, WEIGHTS, headings={'a':0.})
        self.assertEqual(chosen, {'a':9})

    def test_partner_rejoins_even_if_second_task_has_low_gain(self):
        tasks = {1:Frontier((2,3),set(),set(range(100))),
                 2:Frontier((2,50),set(),{101})}
        options = {'a':{1:[(2,1),(2,3)]}, 'b':{2:[(2,5),(2,50)]}}
        self.assertEqual(allocation('ab', options, tasks, {'a':1},
                                    .3, WEIGHTS), {'a':1,'b':2})

    def test_team_splits_then_hands_off(self):
        grid = Grid(.3, 90)
        grid.votes[20:70,20:70] = -4
        planner = Planner(grid, WEIGHTS)
        positions = {'a':(35,45), 'b':(55,45)}
        chosen, paths, _, _ = planner.plan(positions, ['a','b'], 0.)
        self.assertEqual(len(set(chosen.values())), 2)
        self.assertLess(paths['a'][-1][0], paths['b'][-1][0])
        after, _, _, reasons = planner.plan(positions, ['b'], 1.)
        self.assertEqual(after['b'], chosen['a'])
        self.assertEqual(reasons, {'a':'unavailable', 'b':'handoff'})

    def test_cooldown_does_not_exhaust_frontiers(self):
        grid = Grid(.3, 90)
        grid.votes[20:70,20:70] = -4
        planner = Planner(grid, WEIGHTS)
        pos = {'a':(35,45)}
        planner.plan(pos, ['a'], 0.)
        planner.cooldowns = {('a', task): 20. for task in planner.book.tasks}
        _, paths, _, _ = planner.plan(pos, ['a'], 1.)
        self.assertFalse(paths)
        self.assertGreater(planner.reachable, 0)

    def test_final_garage_map_has_no_reachable_goal(self):
        # Repeat the final reachability check without a blocked teammate or cooldown.
        folder = Path(__file__).resolve().parents[3]/'docs/evidence/garage_full_20261226'
        status = json.loads((folder/'summary.json').read_text(encoding='utf-8'))['status']
        with np.load(folder/'map.npz') as data:
            occupancy = data['occupancy']
            grid = Grid(round(float(data['resolution']), 2), len(occupancy))
        grid.votes[:] = np.where(occupancy < 0, 0, np.where(occupancy == 0, -1, 1))
        safe, _ = grid.layers()
        targets = [front.cell for front in grid.frontiers(safe)]
        self.assertEqual(len(targets), 6)
        for robot in status['robots'].values():
            start = grid.cell(*robot['pose'][:2])
            self.assertTrue(safe[start])
            self.assertFalse(routes(safe, start, targets))
        self.assertTrue(status['complete'])
        self.assertGreaterEqual(status['empty_seconds'], 5.)

    def test_distinct_branches_by_union_gain(self):
        tasks = {i:Frontier((0,i), set(), set(range(20))) for i in (1,2)}
        tasks[3] = Frontier((0,3), set(), set(range(20,40)))
        paths = {'a':{1:[(0,0),(0,1)],2:[(0,0),(0,2)]}, 'b':{2:[(1,2),(0,2)],3:[(1,2),(1,3),(0,3)]}}
        weights = WEIGHTS
        self.assertEqual(allocation('ab',paths,tasks,{},1,weights), {'a':1,'b':3})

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
