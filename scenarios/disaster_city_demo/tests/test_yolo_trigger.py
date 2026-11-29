import json
import math
from pathlib import Path
import unittest
from types import SimpleNamespace

from disaster_city.engine import Mission
from disaster_city.grid import CityGrid
from disaster_city.policy import Baseline
from disaster_city.yolo_trigger import Confirmation, TASK_KIND, associate


class TriggerTest(unittest.TestCase):
    def test_confirmation_uses_class_threshold_and_consecutive_frames(self):
        tracker = Confirmation()
        box = (.3, .3, .7, .7)
        self.assertEqual(tracker.update(1., [('large_rubble', box, .60)]), [])
        self.assertEqual(tracker.update(1.4, [('large_rubble', box, .70)]), [])
        self.assertEqual(tracker.update(1.8, [('large_rubble', box, .70)]),
                         [('large_rubble', box)])
        self.assertEqual(tracker.update(4., [('large_rubble', box, .70)]), [])

    def test_association_and_discovery_are_bearing_gated_and_idempotent(self):
        cfg = {'starts': [[0, 0]], 'initial_battery': [100],
               'tasks': [{'kind': 'large_debris', 'xy': [3, 0], 'seconds': 50},
                         {'kind': 'small_debris', 'xy': [0, 3], 'seconds': 10}]}
        mission = Mission(cfg, SimpleNamespace(visible=lambda a, b: True))
        mission.pose(0, [0, 0], 0., 0.)
        index = associate(mission, 'large_rubble', 0, .5)
        self.assertEqual(index, 0)
        self.assertIsNone(associate(mission, 'small_rubble', 0, .5))
        self.assertTrue(mission.discover(index, 'yolo', 0))
        self.assertFalse(mission.discover(index, 'yolo', 0))
        self.assertEqual(len(mission.events), 1)

    def test_configured_incidents_can_trigger_a_complete_team(self):
        profile = Path(__file__).resolve().parents[1] / 'disaster_city/profiles/junyong_30m'
        cfg = json.loads((profile / 'scenario.json').read_text())
        grid = CityGrid(profile / 'city.pgm')
        for kind, task_kind in TASK_KIND.items():
            with self.subTest(kind=kind):
                index, task = next((i, t) for i, t in enumerate(cfg['tasks'])
                                   if t['kind'] == task_kind)
                mission = Mission(dict(cfg, tasks_known=False), grid)
                for robot in mission.robots:
                    robot.update(ready=True, battery=100)
                tx, ty = task['xy']
                for x, y in task['work_positions']:
                    mission.pose(0, [x, y], math.atan2(ty-y, tx-x), 0.)
                    if associate(mission, kind, 0, .5) == index:
                        break
                else:
                    self.fail('No configured approach has a valid association')
                self.assertTrue(mission.discover(index, 'yolo', 0))
                work = [p for p in Baseline(grid).decide(mission.observe())
                        if p[1] == 'work' and p[3] == str(index)]
                self.assertEqual(len(work), task['minimum'])
