"""The live 4-sonar scan builds a usable grid, and goals are planned on it."""
import math
import os
import unittest

from jetank.config import load_config
from jetank.gridmap import GridMap
from jetank.livescan import LiveSession
from jetank.mapbuild import FREE, compare_maps, mounts_from_config
from jetank.navigator import ARRIVED, Navigator
from jetank.runner import run_goal
from jetank.sim import SimWorld, create_sim_robot

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "config", "robot.json")
MAP = os.path.join(ROOT, "maps", "demo", "map.json")


class FakeBridge(object):
    def __init__(self):
        self.published = []
        self.commands = []

    def client_count(self):
        return 1

    def poll_commands(self):
        commands, self.commands = self.commands, []
        return commands

    def publish_status(self, status):
        self.published.append(status)


class LiveScanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config(CONFIG)
        cls.truth = GridMap.load(MAP)
        cls.world = SimWorld(cls.truth, cls.cfg, (0.6, 0.6, 0.0), seed=3)
        robot = create_sim_robot(cls.world)
        cls.bridge = FakeBridge()
        cls.session = LiveSession(cls.cfg, cls.truth, cls.world, robot, cls.bridge,
                                  mounts_from_config(cls.cfg))
        cls.session._publish = _publish_every_tick(cls.session)
        cls.reached = cls.session.run_scan()

    def test_robot_has_four_sonars(self):
        self.assertEqual(sorted(self.session.robot.range_sensors),
                         ["back", "front", "left", "right"])

    def test_every_station_is_reached_without_collisions(self):
        self.assertEqual(self.reached, len(self.session.stations))
        self.assertEqual(self.world.collisions, 0)

    def test_all_four_sonars_contributed(self):
        sonars = self.bridge.published[-1]["sonars"]
        self.assertEqual(len(sonars), 4)
        self.assertGreater(self.session.feed.readings, 1000)

    def test_map_grows_while_scanning(self):
        free = [s["scan"]["cells"].count("0") for s in self.bridge.published]
        self.assertLess(free[0], free[-1] / 4.0)

    def test_scanned_grid_matches_the_room(self):
        score = compare_maps(self.session.feed.builder.built(), self.truth)
        self.assertGreater(score["wall_coverage"], 0.95)
        self.assertGreater(score["occupied_within_tolerance"], 0.9)
        self.assertLess(score["free_cells_on_real_walls"] / float(score["free_cells"]), 0.01)

    def test_goals_are_planned_and_reached_on_the_scanned_grid(self):
        grid = self.session.nav_grid
        world = SimWorld(self.truth, self.cfg, (0.6, 0.6, 0.0), seed=8)
        robot = create_sim_robot(world)
        navigator = Navigator(self.cfg, grid, robot)
        for goal in ((4.3, 0.6), (1.0, 4.3), (4.3, 4.3)):
            result = run_goal(robot, navigator, goal, 0.1, self.cfg.nav.goal_timeout_s)
            self.assertEqual(result["state"], ARRIVED, goal)
            self.assertLess(math.hypot(world.pose.x - goal[0], world.pose.y - goal[1]), 0.2)
        self.assertEqual(world.collisions, 0)

    def test_status_cells_cover_the_grid(self):
        cells = self.bridge.published[-1]["scan"]["cells"]
        self.assertEqual(len(cells), self.truth.width * self.truth.height)
        self.assertTrue(set(cells) <= set("012"))
        self.assertIn(str(FREE), cells)


def _publish_every_tick(session):
    original = session._publish
    count = [0]

    def publish(navigator, force=False):
        count[0] += 1
        if count[0] % 20 == 0:  # The wall-clock throttle would skip most ticks here.
            original(navigator, force=True)
    return publish


if __name__ == "__main__":
    unittest.main()
