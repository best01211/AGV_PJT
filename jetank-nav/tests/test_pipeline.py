"""The pre-scan pipeline: logging, map building, SLAM alignment, evaluation, tools."""
import importlib.util
import json
import math
import os
import random
import socket
import sys
import tempfile
import threading
import time
import types
import unittest

from jetank import slam_align
from jetank.calibrate import compute_max_speed, compute_track, run_calibration
from jetank.config import load_config
from jetank.geometry import Pose
from jetank.gridmap import GridMap
from jetank.locate_eval import evaluate
from jetank.mapbuild import (FREE, OCCUPIED, UNKNOWN, PoseTrack, build_map, compare_maps,
                             readings_from_log, track_from_log,
                             mounts_from_config)
from jetank.navigator import ARRIVED, Navigator
from jetank.real.backend import UdpPoseSource
from jetank.runner import run_goal
from jetank.scan import autopilot_scan, scan_stations
from jetank.scanlog import ScanLog, read_log, with_logging
from jetank.sim import SimWorld, create_sim_robot
from jetank.slam_align import SlamToMap, forward_from_quaternion, load_tum_trajectory
from jetank.slam_relay import convert_packet, run_relay
from jetank.teleop import teleop

try:
    import numpy
except ImportError:
    numpy = None
try:
    import cv2
except ImportError:
    cv2 = None

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "config", "robot.json")
sys.path.insert(0, ROOT)


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(ROOT, "tools", name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def demo_grid():
    return load_tool("make_demo_map").build_demo_map()


def open_room():
    grid = GridMap(100, 100, 0.05)
    grid.fill_rect(0.0, 0.0, 4.99, 0.09)
    grid.fill_rect(0.0, 4.9, 4.99, 4.99)
    grid.fill_rect(0.0, 0.0, 0.09, 4.99)
    grid.fill_rect(4.9, 0.0, 4.99, 4.99)
    return grid


class ScanLogTest(unittest.TestCase):
    def test_truncated_last_line_is_ignored(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "scan.jsonl")
            with open(path, "w", encoding="utf-8") as handle:
                handle.write('{"k": "r", "t": 1.0, "d": 0.5}\n{"k": "p", "t"')
            self.assertEqual(read_log(path), [{"k": "r", "t": 1.0, "d": 0.5}])

    def test_logging_wrapper_records_sensors_and_motors(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "scan.jsonl")
            log = ScanLog(path)
            world = SimWorld(open_room(), load_config(CONFIG), (2.5, 2.5, 0.0))
            robot = with_logging(create_sim_robot(world), log)
            robot.drive.set_wheels(0.5, 0.5)
            robot.clock.sleep(1.0)
            robot.range_sensor.read()
            robot.pose_source.read()
            robot.drive.stop()
            log.close()
            kinds = [entry["k"] for entry in read_log(path)]
        self.assertEqual(world.command, (0.0, 0.0))
        self.assertEqual(sorted(set(kinds)), ["c", "p", "r"])


class PoseTrackTest(unittest.TestCase):
    def setUp(self):
        self.track = PoseTrack([(0.0, Pose(0.0, 0.0, 3.1)), (1.0, Pose(1.0, 2.0, -3.1)),
                                (5.0, Pose(9.0, 9.0, 0.0))])

    def test_interpolates_position_and_wraps_yaw(self):
        pose = self.track.at(0.5, 2.0)
        self.assertAlmostEqual(pose.x, 0.5)
        self.assertAlmostEqual(pose.y, 1.0)
        self.assertGreater(abs(pose.yaw), 3.1)

    def test_refuses_long_gaps_and_times_outside_the_track(self):
        self.assertIsNone(self.track.at(3.0, 2.0))
        self.assertIsNone(self.track.at(-1.0, 2.0))
        self.assertIsNone(self.track.at(6.0, 2.0))


class MapBuildTest(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(CONFIG)
        self.track = PoseTrack([(t * 0.5, Pose(1.0, 1.0, 0.0)) for t in range(21)])

    def state_at(self, built, x, y):
        cx = int((x - built.origin[0]) / built.resolution)
        cy = int((y - built.origin[1]) / built.resolution)
        return built.states[cy * built.width + cx]

    def test_beam_marks_free_space_then_a_hit_and_leaves_the_rest_unknown(self):
        readings = [(t * 0.5, 1.0) for t in range(1, 11)]
        built, counts = build_map(readings, self.track, self.cfg.mapping, 0.0)
        self.assertEqual(counts["used"], 10)
        self.assertEqual(self.state_at(built, 1.5, 1.0), FREE)
        self.assertEqual(self.state_at(built, 2.0, 1.0), OCCUPIED)
        self.assertEqual(self.state_at(built, 2.4, 1.0), UNKNOWN)
        self.assertEqual(self.state_at(built, 1.0, 2.0), UNKNOWN)

    def test_no_echo_is_not_evidence_of_free_space(self):
        built, counts = build_map([(1.0, None)] * 5, self.track, self.cfg.mapping, 0.0)
        self.assertEqual(counts["no_echo"], 5)
        self.assertEqual(self.state_at(built, 1.5, 1.0), UNKNOWN)

    def test_echo_beyond_trusted_range_clears_space_without_a_wall(self):
        readings = [(1.0, 3.5)] * 5
        built, _ = build_map(readings, self.track, self.cfg.mapping, 0.0)
        self.assertEqual(self.state_at(built, 2.0, 1.0), FREE)
        self.assertNotEqual(self.state_at(built, 1.0 + self.cfg.mapping.max_range_m, 1.0), OCCUPIED)

    def test_readings_without_a_pose_are_skipped(self):
        _, counts = build_map([(99.0, 1.0)], self.track, self.cfg.mapping, 0.0)
        self.assertEqual((counts["used"], counts["skipped_no_pose"]), (0, 1))

    def test_scan_without_poses_is_an_error(self):
        with self.assertRaisesRegex(ValueError, "no poses"):
            build_map([(1.0, 1.0)], PoseTrack([]), self.cfg.mapping, 0.0)

    def test_unknown_cells_load_as_blocked(self):
        built, _ = build_map([(1.0, 1.0)] * 5, self.track, self.cfg.mapping, 0.0)
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "map.json")
            built.save(path)
            loaded = GridMap.load(path)
        self.assertEqual(loaded.cells, built.to_grid().cells)
        self.assertTrue(loaded.occupied_at(1.0, 2.0))
        self.assertFalse(loaded.occupied_at(1.5, 1.0))


class FullPipelineTest(unittest.TestCase):
    """The user's whole goal, in simulation: scan, build a map, navigate on it."""

    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config(CONFIG)
        cls.truth = demo_grid()
        start = (0.6, 0.6, 0.0)
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "scan.jsonl")
            log = ScanLog(path)
            world = SimWorld(cls.truth, cls.cfg, start, seed=1)
            robot = with_logging(create_sim_robot(world), log)
            navigator = Navigator(cls.cfg, cls.truth, robot)
            cls.stations = scan_stations(cls.cfg, cls.truth, start)
            cls.reached = autopilot_scan(robot, navigator, cls.cfg, cls.stations)
            log.close()
            entries = read_log(path)
        cls.built, _ = build_map(readings_from_log(entries, mounts_from_config(cls.cfg)),
                                 track_from_log(entries),
                                 cls.cfg.mapping, cls.cfg.nav.sensor_offset_m)

    def test_every_station_is_reached(self):
        self.assertEqual(self.reached, len(self.stations))

    def test_built_map_meets_the_plan_criteria(self):
        score = compare_maps(self.built, self.truth)
        self.assertGreater(score["occupied_within_tolerance"], 0.9)
        self.assertGreater(score["wall_coverage"], 0.95)
        self.assertLess(score["free_cells_on_real_walls"] / float(score["free_cells"]), 0.01)

    def test_robot_navigates_the_real_world_using_only_the_built_map(self):
        grid = self.built.to_grid()
        world = SimWorld(self.truth, self.cfg, (0.6, 0.6, 0.0), seed=7)
        robot = create_sim_robot(world)
        navigator = Navigator(self.cfg, grid, robot)
        for goal in ((4.3, 0.6), (1.0, 4.3), (4.3, 4.3), (0.6, 0.6)):
            result = run_goal(robot, navigator, goal, 0.1, self.cfg.nav.goal_timeout_s)
            self.assertEqual(result["state"], ARRIVED, goal)
            self.assertLess(math.hypot(world.pose.x - goal[0], world.pose.y - goal[1]), 0.2, goal)
        self.assertEqual(world.collisions, 0)


class ToSlamFrame(object):
    """A made-up SLAM frame: tilted, shifted, scaled and possibly mirrored."""

    def __init__(self, scale=0.37, seed=4, mirror=False):
        rng = random.Random(seed)
        a, b, c = [rng.uniform(-3, 3) for _ in range(3)]
        cos_a, sin_a, cos_b, sin_b = math.cos(a), math.sin(a), math.cos(b), math.sin(b)
        cos_c, sin_c = math.cos(c), math.sin(c)
        rz = numpy.array([[cos_a, -sin_a, 0], [sin_a, cos_a, 0], [0, 0, 1]])
        ry = numpy.array([[cos_b, 0, sin_b], [0, 1, 0], [-sin_b, 0, cos_b]])
        rx = numpy.array([[1, 0, 0], [0, cos_c, -sin_c], [0, sin_c, cos_c]])
        self.rotation = rz.dot(ry).dot(rx)
        self.scale = scale
        self.mirror = -1.0 if mirror else 1.0
        self.shift = numpy.array([rng.uniform(-2, 2) for _ in range(3)])

    def point(self, x, y):
        flat = numpy.array([x, self.mirror * y, 0.0])
        return (self.scale * self.rotation.dot(flat) + self.shift).tolist()

    def direction(self, yaw):
        flat = numpy.array([math.cos(yaw), self.mirror * math.sin(yaw), 0.0])
        return self.rotation.dot(flat).tolist()


@unittest.skipIf(numpy is None, "numpy is not installed")
class AlignmentTest(unittest.TestCase):
    MAP_POINTS = [[0.5, 0.5], [4.0, 0.6], [3.8, 4.1], [0.7, 3.9]]

    def trajectory(self, frame, noise=0.0, seed=1):
        rng = random.Random(seed)
        result = []
        for i in range(200):
            x, y = 2.2 + 1.7 * math.cos(i * 0.1), 2.3 + 1.6 * math.sin(i * 0.1)
            point = frame.point(x, y)
            result.append([value + rng.gauss(0.0, noise) for value in point])
        return result

    def check_recovers(self, frame, noise=0.0):
        slam_points = [frame.point(x, y) for x, y in self.MAP_POINTS]
        transform, rms = slam_align.fit_transform(self.trajectory(frame, noise), slam_points, self.MAP_POINTS)
        self.assertLess(rms, 0.05)
        for x, y, yaw in ((1.0, 2.0, 0.5), (3.5, 1.0, -2.0), (2.0, 3.5, 3.0)):
            pose = transform.apply(frame.point(x, y), frame.direction(yaw))
            self.assertAlmostEqual(pose.x, x, delta=0.05)
            self.assertAlmostEqual(pose.y, y, delta=0.05)
            off = math.atan2(math.sin(pose.yaw - yaw), math.cos(pose.yaw - yaw))
            self.assertLess(abs(off), math.radians(3))

    def test_recovers_rotation_scale_and_shift(self):
        self.check_recovers(ToSlamFrame())

    def test_recovers_either_handedness(self):
        self.check_recovers(ToSlamFrame(seed=9, mirror=True))

    def test_tolerates_slam_noise(self):
        self.check_recovers(ToSlamFrame(seed=2), noise=0.003)

    def test_camera_offset_moves_the_pose_to_the_turning_centre(self):
        frame = ToSlamFrame()
        slam_points = [frame.point(x, y) for x, y in self.MAP_POINTS]
        transform, _ = slam_align.fit_transform(self.trajectory(frame), slam_points,
                                                self.MAP_POINTS, camera_forward_offset_m=0.1)
        pose = transform.apply(frame.point(2.0, 2.0), frame.direction(0.0))
        self.assertAlmostEqual(pose.x, 1.9, delta=0.02)
        self.assertAlmostEqual(pose.y, 2.0, delta=0.02)

    def test_too_few_or_collinear_points_are_refused(self):
        frame = ToSlamFrame()
        trajectory = self.trajectory(frame)
        with self.assertRaisesRegex(ValueError, "at least 3"):
            slam_align.fit_transform(trajectory, [frame.point(0, 0)] * 2, [[0, 0], [1, 1]])
        line = [[0.0, 0.0], [1.0, 1.0], [2.0, 2.0]]
        with self.assertRaisesRegex(ValueError, "in a line"):
            slam_align.fit_transform(trajectory, [frame.point(*p) for p in line], line)

    def test_saved_transform_loads_and_gives_the_same_answer(self):
        frame = ToSlamFrame()
        slam_points = [frame.point(x, y) for x, y in self.MAP_POINTS]
        transform, _ = slam_align.fit_transform(self.trajectory(frame), slam_points, self.MAP_POINTS)
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "slam_to_map.json")
            transform.save(path)
            loaded = SlamToMap.load(path)
        probe = (frame.point(1.0, 1.0), frame.direction(1.0))
        self.assertEqual(transform.apply(*probe), loaded.apply(*probe))


def quaternion_with_optical_axis(forward, up):
    """A camera-to-world quaternion whose +z is forward and whose -y is up."""
    z = numpy.asarray(forward, dtype=float)
    z = z / numpy.linalg.norm(z)
    y = -numpy.asarray(up, dtype=float)
    y = y - z * y.dot(z)
    y = y / numpy.linalg.norm(y)
    x = numpy.cross(y, z)
    m = numpy.stack([x, y, z], axis=1)
    candidates = [
        (1 + m[0, 0] + m[1, 1] + m[2, 2], lambda s: ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s,
                                                     (m[1, 0] - m[0, 1]) / s, s / 4)),
        (1 + m[0, 0] - m[1, 1] - m[2, 2], lambda s: (s / 4, (m[0, 1] + m[1, 0]) / s,
                                                     (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s)),
        (1 - m[0, 0] + m[1, 1] - m[2, 2], lambda s: ((m[0, 1] + m[1, 0]) / s, s / 4,
                                                     (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s)),
        (1 - m[0, 0] - m[1, 1] + m[2, 2], lambda s: ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s,
                                                     s / 4, (m[1, 0] - m[0, 1]) / s)),
    ]
    trace, build = max(candidates, key=lambda candidate: candidate[0])
    return build(2.0 * math.sqrt(trace))


def run_cli(argv):
    """Run run.py's main in-process. Return (exit code, printed text)."""
    import contextlib
    import io
    import run

    output = io.StringIO()
    saved = sys.argv
    sys.argv = ["run.py"] + argv
    try:
        with contextlib.redirect_stdout(output):
            code = run.main()
    finally:
        sys.argv = saved
    return code, output.getvalue()


@unittest.skipIf(numpy is None, "numpy is not installed")
class CommandLineFlowTest(unittest.TestCase):
    """The real robot's offline flow through the actual commands, with SLAM faked.

    A simulated scan stands in for the recording, and its true poses, moved into a
    made-up SLAM frame, stand in for ORB-SLAM3's trajectory file.
    """

    MEASURED = {"M1": (1.0, 1.0), "M2": (4.0, 0.6), "M3": (4.2, 4.2), "M4": (0.8, 4.3)}

    def test_scan_align_build_and_evaluate(self):
        truth_path = os.path.join(ROOT, "maps", "demo", "map.json")
        frame = ToSlamFrame(seed=6)
        up = frame.rotation[:, 2]
        with tempfile.TemporaryDirectory() as folder:
            code, _ = run_cli(["sim-scan", "--out", folder, "--seed", "5"])
            self.assertEqual(code, 0)
            log_path = os.path.join(folder, "scan.jsonl")
            entries = read_log(log_path)
            fixes = [e for e in entries if e["k"] == "p"]

            # Mark, and "measure", the fix nearest each spot, as a person would on the floor.
            points = {}
            with open(log_path, "a", encoding="utf-8") as handle:
                for name, spot in self.MEASURED.items():
                    fix = min(fixes, key=lambda e: math.hypot(e["x"] - spot[0], e["y"] - spot[1]))
                    handle.write(json.dumps({"k": "m", "t": fix["t"], "name": name}) + "\n")
                    points[name] = {"x": fix["x"], "y": fix["y"]}
            points_path = os.path.join(folder, "points.json")
            with open(points_path, "w", encoding="utf-8") as handle:
                json.dump(points, handle)

            trajectory = os.path.join(folder, "trajectory.txt")
            with open(trajectory, "w", encoding="utf-8") as handle:
                for e in fixes:
                    p = frame.point(e["x"], e["y"])
                    q = quaternion_with_optical_axis(frame.direction(e["yaw"]), up)
                    handle.write(" ".join(str(v) for v in [e["t"]] + p + list(q)) + "\n")

            transform_path = os.path.join(folder, "slam_to_map.json")
            code, text = run_cli(["align", "--log", log_path, "--trajectory", trajectory,
                                  "--points", points_path, "--out", transform_path])
            self.assertEqual(code, 0, text)
            self.assertIn("4 points", text)

            map_path = os.path.join(folder, "built", "map.json")
            code, text = run_cli(["build-map", "--log", log_path, "--trajectory", trajectory,
                                  "--transform", transform_path, "--out", map_path,
                                  "--compare", truth_path])
            self.assertEqual(code, 0, text)
            score = json.loads(text.split("reference:", 1)[1])
            self.assertGreater(score["occupied_within_tolerance"], 0.9)
            self.assertGreater(score["wall_coverage"], 0.95)

            # The map from the SLAM route must also work for driving.
            built = GridMap.load(map_path)
            cfg = load_config(CONFIG)
            world = SimWorld(GridMap.load(truth_path), cfg, (0.6, 0.6, 0.0), seed=3)
            robot = create_sim_robot(world)
            result = run_goal(robot, Navigator(cfg, built, robot), (4.3, 0.6), 0.1, 180)
            self.assertEqual(result["state"], ARRIVED)
            self.assertEqual(world.collisions, 0)

            code, text = run_cli(["eval-loc", "--log", log_path, "--points", points_path])
            self.assertEqual(code, 0, text)
            self.assertIn("GO:", text)

    def test_commands_that_move_the_robot_require_confirmation(self):
        with tempfile.TemporaryDirectory() as folder:
            for argv in (["record", "--out", folder], ["calibrate"],
                         ["real", "--map", "x", "--goal", "1", "1"]):
                code, text = run_cli(argv)
                self.assertEqual(code, 2, argv)
                self.assertIn("refusing to move", text)


class RealCommandTest(unittest.TestCase):
    def test_real_command_never_moves_without_localization(self):
        fake_gpio = types.ModuleType("Jetson.GPIO")
        fake_gpio.BOARD, fake_gpio.OUT, fake_gpio.IN, fake_gpio.LOW, fake_gpio.HIGH = "B", "O", "I", 0, 1
        fake_gpio.setmode = lambda _mode: None
        fake_gpio.setup = lambda *_args, **_kwargs: None
        fake_gpio.output = lambda *_args: None
        fake_gpio.input = lambda _pin: 0
        fake_gpio.cleanup = lambda _pins: None
        package = types.ModuleType("Jetson")
        package.GPIO = fake_gpio
        calls = []

        class FakeRobot(object):
            def set_motors(self, left, right):
                calls.append((left, right))

            def stop(self):
                calls.append("stop")

        jetbot = types.ModuleType("jetbot")
        jetbot.Robot = FakeRobot
        names = {"Jetson": package, "Jetson.GPIO": fake_gpio, "jetbot": jetbot}
        saved = {name: sys.modules.get(name) for name in names}
        sys.modules.update(names)
        with open(CONFIG, encoding="utf-8") as handle:
            settings = json.load(handle)
        settings["hardware"]["ultrasonic_trig_board_pin"] = 11
        settings["hardware"]["ultrasonic_echo_board_pin"] = 13
        settings["hardware"]["ultrasonic_timeout_s"] = 0.001
        settings["hardware"]["pose_udp_port"] = 0
        settings["nav"]["relocalize_timeout_s"] = 0.3
        try:
            with tempfile.TemporaryDirectory() as folder:
                config_path = os.path.join(folder, "robot.json")
                with open(config_path, "w", encoding="utf-8") as handle:
                    json.dump(settings, handle)
                code, text = run_cli(["--config", config_path, "real",
                                      "--map", os.path.join(ROOT, "maps", "demo", "map.json"),
                                      "--goal", "1.0", "1.0", "--confirm-motion"])
        finally:
            for name, module in saved.items():
                if module is None:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = module
        self.assertEqual(code, 1)
        self.assertIn("localization_lost", text)
        self.assertTrue(calls)
        self.assertEqual(set(calls), {"stop"})


IDENTITY = {"axis_u": [1, 0, 0], "axis_v": [0, 1, 0], "centre": [0, 0, 0], "scale": 2.0,
            "rotation_rad": 0.0, "translation": [1.0, 0.0]}


class TumAndRelayTest(unittest.TestCase):
    def test_forward_of_identity_quaternion_is_optical_axis(self):
        self.assertEqual(forward_from_quaternion(0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 1.0))

    def test_forward_of_quarter_turn_about_y(self):
        half = math.sqrt(0.5)
        forward = forward_from_quaternion(0.0, half, 0.0, half)
        self.assertAlmostEqual(forward[0], 1.0)
        self.assertAlmostEqual(forward[2], 0.0)

    def test_tum_loader_sorts_and_skips_comments(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "traj.txt")
            with open(path, "w", encoding="utf-8") as handle:
                handle.write("# comment\n2.0 1 2 3 0 0 0 1\n1.0 4 5 6 0 0 0 1\nbad line\n")
            samples = load_tum_trajectory(path)
        self.assertEqual([s[0] for s in samples], [1.0, 2.0])
        self.assertEqual(samples[0][1], [4.0, 5.0, 6.0])

    def test_convert_packet(self):
        transform = SlamToMap(IDENTITY)
        good = json.dumps({"t": 5.0, "p": [1.0, 2.0, 9.0], "f": [0.0, 1.0, 0.0]}).encode()
        out = json.loads(convert_packet(good, transform).decode())
        self.assertEqual((out["t"], out["x"], out["y"]), (5.0, 3.0, 4.0))
        self.assertAlmostEqual(out["yaw"], math.pi / 2)
        bad = [b'{"t": 5, "ok": false}', b"junk", b"[1]", b'{"t": 5, "p": [1, 2], "f": [0, 1, 0]}',
               b'{"p": [1, 2, 3], "f": [0, 1, 0]}',
               b'{"t": 5, "p": [NaN, 2, 3], "f": [0, 1, 0]}',
               b'{"t": 5, "p": [1, 2, 3], "f": [Infinity, 1, 0]}']
        for packet in bad:
            self.assertIsNone(convert_packet(packet, transform), packet)

    def test_relay_delivers_to_the_navigation_pose_source(self):
        cfg = load_config(CONFIG)
        cfg.hardware.pose_udp_port = 0
        source = UdpPoseSource(cfg.hardware)
        bound = []
        stop = threading.Event()
        thread = threading.Thread(target=run_relay, args=(
            SlamToMap(IDENTITY), 0, "127.0.0.1", source.address[1]),
            kwargs={"should_stop": stop.is_set, "on_bound": bound.append})
        thread.start()
        try:
            while not bound:
                time.sleep(0.01)
            sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            message = json.dumps({"t": 5.0, "p": [1.0, 2.0, 0.0], "f": [1.0, 0.0, 0.0]}).encode()
            fix = None
            deadline = time.monotonic() + 3.0
            while fix is None and time.monotonic() < deadline:
                sender.sendto(message, bound[0])
                time.sleep(0.02)
                fix = source.read()
            sender.close()
        finally:
            stop.set()
            thread.join()
            source.close()
        self.assertEqual(fix.pose, (3.0, 4.0, 0.0))
        self.assertEqual(fix.stamp, 5.0)

    def test_udp_pose_source_rejects_non_finite_values(self):
        cfg = load_config(CONFIG)
        cfg.hardware.pose_udp_port = 0
        source = UdpPoseSource(cfg.hardware)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for packet in (b'{"x": NaN, "y": 1, "yaw": 0}', b'{"x": 1, "y": Infinity, "yaw": 0}',
                       b'{"x": 1, "y": 1, "yaw": -Infinity}', b'{"x": 1, "y": 1, "yaw": 0, "t": NaN}'):
            sender.sendto(packet, source.address)
        sender.close()
        time.sleep(0.05)
        self.assertIsNone(source.read())
        source.close()


def fixes(rate_hz=5.0, seconds=20.0, gap=None):
    entries = []
    for i in range(int(rate_hz * seconds)):
        t = i / rate_hz
        if gap is None or not gap[0] <= t < gap[1]:
            entries.append({"k": "p", "t": t, "x": 1.0, "y": 2.0, "yaw": 0.0})
    return entries


class EvaluationTest(unittest.TestCase):
    POINTS = {"M1": {"x": 1.0, "y": 2.0, "yaw_deg": 0.0}}
    MARK = [{"k": "m", "t": 5.0, "name": "M1"}]

    def test_good_run_passes(self):
        self.assertTrue(evaluate(fixes() + self.MARK, self.POINTS)["passed"])

    def test_large_position_error_fails(self):
        result = evaluate(fixes() + self.MARK, {"M1": {"x": 1.2, "y": 2.0}})
        self.assertFalse(result["checks"]["position"])
        self.assertFalse(result["passed"])

    def test_large_yaw_error_fails(self):
        result = evaluate(fixes() + self.MARK, {"M1": {"x": 1.0, "y": 2.0, "yaw_deg": 20.0}})
        self.assertFalse(result["checks"]["yaw"])

    def test_low_rate_fails(self):
        self.assertFalse(evaluate(fixes(rate_hz=1.0) + self.MARK, self.POINTS)["checks"]["rate_hz"])

    def test_gap_in_tracking_fails_coverage(self):
        result = evaluate(fixes(gap=(8.0, 15.0)) + self.MARK, self.POINTS)
        self.assertFalse(result["checks"]["coverage"])

    def test_no_marks_cannot_pass(self):
        self.assertFalse(evaluate(fixes(), self.POINTS)["checks"]["position"])

    def test_mark_with_no_nearby_pose_or_unknown_name_fails(self):
        lost = evaluate(fixes(gap=(3.0, 7.0)) + self.MARK, self.POINTS)
        self.assertEqual(lost["marks_failed"], 1)
        self.assertFalse(lost["checks"]["position"])
        unknown = evaluate(fixes() + self.MARK + [{"k": "m", "t": 6.0, "name": "X"}], self.POINTS)
        self.assertFalse(unknown["checks"]["position"])

    def test_empty_log_is_an_error(self):
        with self.assertRaises(ValueError):
            evaluate([], self.POINTS)


class CalibrationTest(unittest.TestCase):
    def test_formulas_invert_the_motor_model(self):
        self.assertAlmostEqual(compute_max_speed(0.6, 4.0, 0.6, 0.2), 0.3)
        self.assertAlmostEqual(compute_track(math.degrees(4.0), 2.0, 0.6, 0.2, 0.3), 0.15)

    def test_procedure_recovers_the_simulated_robot(self):
        cfg = load_config(CONFIG)
        world = SimWorld(open_room(), cfg, (1.0, 2.5, 0.0), seed=2)
        robot = create_sim_robot(world)
        unwrapped = [0.0]
        last_yaw = [world.pose.yaw]
        inner_sleep = robot.clock.sleep

        def tracking_sleep(seconds):
            inner_sleep(seconds)
            delta = world.pose.yaw - last_yaw[0]
            unwrapped[0] += math.atan2(math.sin(delta), math.cos(delta))
            last_yaw[0] = world.pose.yaw

        robot.clock.sleep = tracking_sleep
        mark = [(world.pose.x, world.pose.y)]

        def ask(prompt):
            if "did the robot move" in prompt:
                moved = math.hypot(world.pose.x - mark[0][0], world.pose.y - mark[0][1]) > 0.005
                mark[0] = (world.pose.x, world.pose.y)
                return "y" if moved else "n"
            if "clear about" in prompt:
                mark[0] = (world.pose.x, world.pose.y)
                return ""
            if "distance" in prompt:
                return str(math.hypot(world.pose.x - mark[0][0], world.pose.y - mark[0][1]))
            if "press Enter" in prompt:
                unwrapped[0] = 0.0
                return ""
            return str(abs(math.degrees(unwrapped[0])))

        result = run_calibration(robot, ask, show=lambda _text: None)
        self.assertAlmostEqual(result["min_duty"], cfg.sim.min_duty, delta=0.03)
        self.assertAlmostEqual(result["max_speed_mps"], cfg.sim.max_speed_mps, delta=0.03)
        self.assertAlmostEqual(result["effective_track_m"], cfg.sim.track_m, delta=0.02)
        self.assertEqual(world.command, (0.0, 0.0))


class TeleopTest(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(CONFIG)
        self.folder = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.folder.name, "scan.jsonl")
        self.log = ScanLog(self.path)

    def tearDown(self):
        self.log.close()
        self.folder.cleanup()

    def drive(self, start, keys):
        world = SimWorld(open_room(), self.cfg, start, seed=1)
        robot = with_logging(create_sim_robot(world), self.log)
        queue = list(keys)
        marks = teleop(robot, self.log, lambda: queue.pop(0) if queue else "q", 0.5,
                       self.cfg.nav.stop_distance_m, show=lambda _text: None)
        return world, marks

    def test_keys_drive_forward_and_motors_stop_on_quit(self):
        world, _ = self.drive((1.0, 2.5, 0.0), ["w"] * 20)
        self.assertGreater(world.pose.x, 1.1)
        self.assertEqual(world.command, (0.0, 0.0))

    def test_motion_stops_when_keys_stop_arriving(self):
        world, _ = self.drive((1.0, 2.5, 0.0), ["w"] + [None] * 40)
        moved_while_held = world.pose.x
        self.assertGreater(moved_while_held, 1.0)
        self.assertLess(moved_while_held, 1.25)

    def test_forward_is_refused_close_to_a_wall(self):
        world, _ = self.drive((4.4, 2.5, 0.0), ["w"] * 60)
        self.assertEqual(world.collisions, 0)
        self.assertLess(world.pose.x, 4.75)

    def test_marks_are_numbered_and_logged(self):
        _, marks = self.drive((1.0, 2.5, 0.0), ["m", None, "m"])
        self.log.close()
        self.assertEqual(marks, 2)
        names = [e["name"] for e in read_log(self.path) if e["k"] == "m"]
        self.assertEqual(names, ["M1", "M2"])


class FakeImage(object):
    shape = (480, 640, 3)


class CameraRecorderTest(unittest.TestCase):
    def test_writes_video_frames_with_timestamps(self):
        from jetank.real.camera import CameraRecorder

        written = []

        class Capture(object):
            def __init__(self, *_):
                self.count = 0

            def read(self):
                self.count += 1
                time.sleep(0.005)
                return self.count <= 10, FakeImage()

            def release(self):
                pass

        class Writer(object):
            def __init__(self, *_):
                pass

            def write(self, frame):
                written.append(frame)

            def release(self):
                pass

        fake = types.ModuleType("cv2")
        fake.CAP_GSTREAMER = 1800
        fake.VideoCapture = Capture
        fake.VideoWriter = Writer
        fake.VideoWriter_fourcc = lambda *_: 0
        saved = sys.modules.get("cv2")
        sys.modules["cv2"] = fake
        try:
            with tempfile.TemporaryDirectory() as folder:
                recorder = CameraRecorder(load_config(CONFIG).hardware, folder)
                recorder.start()
                recorder._thread.join()
                recorder.stop()
                with open(os.path.join(folder, "frames.csv"), encoding="utf-8") as handle:
                    lines = handle.read().splitlines()
        finally:
            if saved is None:
                del sys.modules["cv2"]
            else:
                sys.modules["cv2"] = saved
        self.assertEqual(len(lines), 10)
        self.assertEqual(len(written), 10)
        stamps = [float(line.split(",")[1]) for line in lines]
        self.assertEqual(stamps, sorted(stamps))
        self.assertEqual(recorder.error, "camera stopped delivering frames")

    def test_camera_without_frames_is_reported_at_start(self):
        from jetank.real.camera import CameraRecorder

        class Capture(object):
            def __init__(self, *_):
                pass

            def read(self):
                return False, None

            def release(self):
                pass

        fake = types.ModuleType("cv2")
        fake.CAP_GSTREAMER = 1800
        fake.VideoCapture = Capture
        saved = sys.modules.get("cv2")
        sys.modules["cv2"] = fake
        try:
            with tempfile.TemporaryDirectory() as folder:
                with self.assertRaisesRegex(RuntimeError, "hwcheck"):
                    CameraRecorder(load_config(CONFIG).hardware, folder).start()
        finally:
            if saved is None:
                del sys.modules["cv2"]
            else:
                sys.modules["cv2"] = saved


@unittest.skipIf(cv2 is None or numpy is None, "OpenCV is not installed")
class CameraCalibrationTest(unittest.TestCase):
    def render_views(self, fx, fy, cx, cy, width, height, cols, rows, square_px=40):
        board = numpy.full(((rows + 3) * square_px, (cols + 3) * square_px), 255, numpy.uint8)
        for r in range(rows + 1):
            for c in range(cols + 1):
                if (r + c) % 2 == 0:
                    board[(r + 1) * square_px:(r + 2) * square_px,
                          (c + 1) * square_px:(c + 2) * square_px] = 0
        camera = numpy.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=numpy.float64)
        square_m = 0.025
        scale = square_m / square_px
        h, w = board.shape
        corners = numpy.array([[0, 0, 0], [w * scale, 0, 0], [w * scale, h * scale, 0], [0, h * scale, 0]],
                              dtype=numpy.float64)
        images = []
        for rx, ry, rz, tz in ((0.3, 0.2, 0.0, 0.28), (-0.3, 0.25, 0.2, 0.3), (0.25, -0.3, -0.2, 0.27),
                               (-0.25, -0.2, 0.1, 0.32), (0.4, 0.0, 0.3, 0.3), (0.0, 0.4, -0.3, 0.29),
                               (-0.4, 0.1, 0.0, 0.31), (0.1, -0.4, 0.2, 0.28)):
            centre = [-w * scale / 2, -h * scale / 2, tz]
            projected, _ = cv2.projectPoints(corners, numpy.array([rx, ry, rz], dtype=numpy.float64),
                                             numpy.array(centre, dtype=numpy.float64), camera, None)
            matrix = cv2.getPerspectiveTransform(
                numpy.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=numpy.float32),
                projected.reshape(4, 2).astype(numpy.float32))
            images.append(cv2.warpPerspective(board, matrix, (width, height), borderValue=255))
        return images, square_m

    def test_recovers_focal_length_and_writes_settings(self):
        tool = load_tool("calibrate_camera")
        images, square = self.render_views(600.0, 600.0, 320.0, 240.0, 640, 480, 9, 6)
        settings, rms, used = tool.calibrate(images, 9, 6, square)
        self.assertGreaterEqual(used, 5)
        self.assertLess(rms, 1.0)
        self.assertAlmostEqual(settings["fx"], 600.0, delta=30.0)
        self.assertAlmostEqual(settings["cx"], 320.0, delta=20.0)
        text = tool._TEMPLATE.format(**settings)
        self.assertIn("Camera1.fx: ", text)
        self.assertIn("Camera.width: 640", text)

    def test_blank_images_are_refused(self):
        tool = load_tool("calibrate_camera")
        blank = numpy.full((480, 640), 255, numpy.uint8)
        with self.assertRaisesRegex(ValueError, "found the board"):
            tool.calibrate([blank] * 6, 9, 6, 0.025)


if __name__ == "__main__":
    unittest.main()
