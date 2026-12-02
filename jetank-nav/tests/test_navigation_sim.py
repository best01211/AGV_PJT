import math
import os
import unittest

from jetank.config import load_config
from jetank.geometry import Pose
from jetank.gridmap import GridMap
from jetank.navigator import ARRIVED, FAILED, IDLE, Navigator, PoseEstimator, RELOCALIZE
from jetank.runner import run_goal
from jetank.sim import SimWorld, create_sim_robot

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "config", "robot.json")


def open_room():
    """A 5 m x 5 m walled room."""
    grid = GridMap(100, 100, 0.05)
    grid.fill_rect(0.0, 0.0, 4.99, 0.09)
    grid.fill_rect(0.0, 4.9, 4.99, 4.99)
    grid.fill_rect(0.0, 0.0, 0.09, 4.99)
    grid.fill_rect(4.9, 0.0, 4.99, 4.99)
    return grid


class Harness(object):
    def __init__(self, grid, start=(0.5, 2.5, 0.0), seed=3, **world_args):
        self.cfg = load_config(CONFIG)
        self.world = SimWorld(grid, self.cfg, start, seed=seed, **world_args)
        self.robot = create_sim_robot(self.world)
        self.states = []
        self.nav = Navigator(self.cfg, grid, self.robot, on_event=self._record)

    def _record(self, _t, message):
        self.states.append(message)

    def go(self, x, y, timeout=300):
        return run_goal(self.robot, self.nav, (x, y), 0.1, timeout)


class NavigationTest(unittest.TestCase):
    def test_reaches_goal_across_seeds(self):
        for seed in range(5):
            harness = Harness(open_room(), seed=seed)
            result = harness.go(4.0, 1.0)
            self.assertEqual(result["state"], ARRIVED, "seed {}".format(seed))
            self.assertEqual(harness.world.collisions, 0, "seed {}".format(seed))
            gap = math.hypot(harness.world.pose.x - 4.0, harness.world.pose.y - 1.0)
            self.assertLess(gap, 0.2, "seed {}".format(seed))

    def test_wall_behind_the_goal_is_not_an_obstacle(self):
        harness = Harness(open_room())
        result = harness.go(4.6, 2.5)
        self.assertEqual(result["state"], ARRIVED)
        self.assertEqual(result["replans"], 0)

    def test_unmapped_obstacle_is_detected_and_avoided(self):
        harness = Harness(open_room(), obstacles=[{"x": 2.5, "y": 2.5, "r": 0.25}])
        result = harness.go(4.5, 2.5)
        self.assertEqual(result["state"], ARRIVED)
        self.assertGreaterEqual(result["replans"], 1)
        self.assertEqual(harness.world.collisions, 0)

    def test_fully_blocked_passage_gives_up_and_stops(self):
        # Probing along an obstacle can brush it side-on, where a single forward
        # sonar cannot see. So contacts are bounded here, not ruled out.
        grid = open_room()
        grid.fill_rect(2.45, 0.0, 2.54, 2.0)
        grid.fill_rect(2.45, 3.0, 2.54, 4.99)
        for seed in range(4):
            harness = Harness(grid, seed=seed, obstacles=[{"x": 2.5, "y": 2.5, "r": 0.55}])
            result = harness.go(4.5, 2.5, timeout=600)
            self.assertEqual(result["state"], FAILED, "seed {}".format(seed))
            self.assertIn(result["reason"], ("too_many_replans", "no_path"))
            self.assertLessEqual(harness.world.collisions, 3, "seed {}".format(seed))
            self.assertEqual(harness.world.command, (0.0, 0.0))

    def test_sweep_measures_a_wide_obstacle_before_replanning(self):
        harness = Harness(open_room(), obstacles=[{"x": 2.5, "y": 2.5, "r": 0.5}])
        result = harness.go(4.5, 2.5)
        self.assertEqual(result["state"], ARRIVED)
        self.assertTrue(any("OBSTACLE_SWEEP" in s for s in harness.states))
        self.assertGreaterEqual(sum("obstacle at" in s for s in harness.states), 2)

    def test_goal_on_a_wall_is_rejected(self):
        harness = Harness(open_room())
        result = harness.go(4.95, 2.5)
        self.assertEqual((result["state"], result["reason"]), (FAILED, "goal_blocked"))

    def test_goal_outside_the_map_is_rejected(self):
        result = Harness(open_room()).go(9.0, 9.0)
        self.assertEqual((result["state"], result["reason"]), (FAILED, "goal_blocked"))

    def test_sealed_off_goal_fails_with_no_path(self):
        grid = open_room()
        grid.fill_rect(3.0, 3.0, 4.2, 3.09)
        grid.fill_rect(3.0, 4.1, 4.2, 4.19)
        grid.fill_rect(3.0, 3.0, 3.09, 4.19)
        grid.fill_rect(4.1, 3.0, 4.19, 4.19)
        result = Harness(grid).go(3.6, 3.6)
        self.assertEqual((result["state"], result["reason"]), (FAILED, "no_path"))

    def test_recovers_when_only_one_view_is_featureless(self):
        zone = {"x0": 2.0, "y0": 2.0, "x1": 2.6, "y1": 3.0,
                "yaw_deg": 0, "half_width_deg": 30}
        harness = Harness(open_room(), lost_zones=[zone])
        result = harness.go(4.0, 2.5)
        self.assertEqual(result["state"], ARRIVED)
        self.assertTrue(any(RELOCALIZE in s for s in harness.states))
        self.assertEqual(harness.world.collisions, 0)

    def test_gives_up_when_localization_stays_lost(self):
        zone = {"x0": 2.0, "y0": 0.0, "x1": 5.0, "y1": 5.0}
        harness = Harness(open_room(), lost_zones=[zone])
        result = harness.go(4.0, 2.5)
        self.assertEqual((result["state"], result["reason"]), (FAILED, "localization_lost"))
        self.assertEqual(harness.world.collisions, 0)

    def test_robot_never_moves_without_any_pose(self):
        zone = {"x0": 0.0, "y0": 0.0, "x1": 5.0, "y1": 5.0}
        harness = Harness(open_room(), lost_zones=[zone])
        start = harness.world.pose
        result = harness.go(4.0, 2.5)
        self.assertEqual((result["state"], result["reason"]), (FAILED, "localization_lost"))
        self.assertEqual(harness.world.pose, start)

    def test_path_around_a_wall_end_does_not_cut_the_corner(self):
        # A regression test: the robot used to turn early and clip this corner.
        grid = open_room()
        grid.fill_rect(2.45, 0.0, 2.54, 3.0)
        for seed in range(6):
            harness = Harness(grid, start=(1.0, 2.0, 0.0), seed=seed)
            result = harness.go(4.0, 2.0)
            self.assertEqual(result["state"], ARRIVED, "seed {}".format(seed))
            self.assertEqual(harness.world.collisions, 0, "seed {}".format(seed))

    def test_blind_driving_is_bounded(self):
        zone = {"x0": 2.0, "y0": 0.0, "x1": 5.0, "y1": 5.0}
        harness = Harness(open_room(), lost_zones=[zone])
        harness.go(4.0, 2.5)
        # Keeps going at most max_blind_distance_m past the last fix, plus slip.
        self.assertLess(harness.world.pose.x, 2.0 + harness.cfg.nav.max_blind_distance_m + 0.1)

    def test_gets_free_after_pushing_into_an_unseen_obstacle(self):
        harness = Harness(open_room(), obstacles=[{"x": 2.5, "y": 2.5, "r": 0.25}])
        harness.cfg.sim.range_miss_prob = 1.0  # A soft object that returns no echo.
        result = harness.go(4.5, 2.5)
        self.assertEqual(result["state"], ARRIVED)
        self.assertTrue(any("BACKUP" in s for s in harness.states))

    def test_driving_with_only_dead_reckoning_is_not_called_stuck(self):
        zone = {"x0": 2.0, "y0": 2.0, "x1": 2.6, "y1": 3.0,
                "yaw_deg": 0, "half_width_deg": 30}
        harness = Harness(open_room(), lost_zones=[zone])
        harness.go(4.0, 2.5)
        self.assertFalse(any("stuck" in s for s in harness.states))

    def test_cancel_stops_the_motors(self):
        harness = Harness(open_room())
        harness.nav.set_goal(4.0, 2.5)
        for _ in range(60):
            harness.nav.tick()
            harness.robot.clock.sleep(0.1)
        self.assertNotEqual(harness.world.command, (0.0, 0.0))
        harness.nav.cancel()
        self.assertEqual(harness.world.command, (0.0, 0.0))
        self.assertEqual(harness.nav.state, IDLE)

    def test_status_path_is_only_what_remains(self):
        grid = open_room()
        grid.fill_rect(2.45, 0.0, 2.54, 3.0)  # Forces a corner into the route.
        harness = Harness(grid, start=(1.0, 2.0, 0.0))
        harness.nav.set_goal(4.0, 2.0)
        lengths = []
        while not harness.nav.is_done():
            harness.nav.tick()
            harness.robot.clock.sleep(0.1)
            status = harness.nav.status()
            if status["path"]:
                self.assertEqual(tuple(status["path"][0]), (status["pose"]["x"], status["pose"]["y"]))
                self.assertAlmostEqual(status["path"][-1][0], 4.0, delta=0.05)
                self.assertAlmostEqual(status["path"][-1][1], 2.0, delta=0.05)
                lengths.append(len(status["path"]))
        self.assertEqual(harness.nav.state, ARRIVED)
        self.assertGreater(lengths[0], lengths[-1])
        self.assertEqual(lengths[-1], 2)  # The robot and the goal.
        self.assertEqual(harness.nav.status()["path"], [])

    def test_motors_stop_when_the_loop_raises(self):
        harness = Harness(open_room())

        def crash(_nav):
            if harness.world.command != (0.0, 0.0):
                raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            run_goal(harness.robot, harness.nav, (4.0, 2.5), 0.1, 300, crash)
        self.assertEqual(harness.world.command, (0.0, 0.0))


class PoseEstimatorTest(unittest.TestCase):
    def setUp(self):
        self.estimator = PoseEstimator(load_config(CONFIG).nav)
        self.estimator.correct(Pose(1.0, 1.0, 0.0), 0.0)

    def test_single_far_fix_is_rejected(self):
        self.assertFalse(self.estimator.correct(Pose(4.0, 4.0, 0.0), 0.1))
        self.assertEqual(self.estimator.pose[:2], (1.0, 1.0))

    def test_repeated_far_fix_is_accepted(self):
        for t in (0.1, 0.2):
            self.assertFalse(self.estimator.correct(Pose(4.0, 4.0, 0.0), t))
        self.assertTrue(self.estimator.correct(Pose(4.0, 4.0, 0.0), 0.3))
        self.assertEqual(self.estimator.pose[:2], (4.0, 4.0))

    def test_stale_pose_is_replaced_outright(self):
        self.assertTrue(self.estimator.correct(Pose(4.0, 4.0, 0.0), 10.0))
        self.assertEqual(self.estimator.pose[:2], (4.0, 4.0))

    def test_yaw_blends_across_the_wrap_point(self):
        self.estimator.pose = Pose(1.0, 1.0, 3.1)
        self.estimator.correct(Pose(1.0, 1.0, -3.1), 0.1)
        self.assertGreater(abs(self.estimator.pose.yaw), 3.1)

    def test_motion_without_fixes_becomes_lost_but_rest_does_not(self):
        self.estimator.predict(0.0, 0.0, 1000.0)
        self.assertFalse(self.estimator.is_lost())
        self.estimator.predict(0.1, 0.0, 4.0)
        self.assertTrue(self.estimator.is_lost())
        self.estimator.correct(Pose(1.4, 1.0, 0.0), 1004.0)
        self.assertFalse(self.estimator.is_lost())


if __name__ == "__main__":
    unittest.main()
