"""Runs the real drivers against fake Jetson modules.

This proves the driver logic and that the navigator works through them. It does
not prove the real pins, wiring or library versions; `run.py hwcheck` does that.
"""
import json
import os
import socket
import sys
import time
import types
import unittest

from jetank.config import ConfigError, load_config
from jetank.gridmap import GridMap
from jetank.navigator import Navigator, PLANNING, ROTATE

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "config", "robot.json")
TRIG, ECHO = 11, 13


class FakeGPIO(types.ModuleType):
    BOARD, OUT, IN, LOW, HIGH = "BOARD", "OUT", "IN", 0, 1

    def __init__(self):
        super().__init__("Jetson.GPIO")
        self.echo_pulse_s = 0.002
        self.cleaned = None
        self._triggered = None

    def setmode(self, _mode):
        pass

    def setup(self, _pin, _direction, initial=None):
        pass

    def output(self, _pin, level):
        if level == self.LOW:
            self._triggered = time.perf_counter()

    def input(self, _pin):
        if self.echo_pulse_s is None or self._triggered is None:
            return self.LOW
        elapsed = time.perf_counter() - self._triggered
        return self.HIGH if 0.0001 <= elapsed < 0.0001 + self.echo_pulse_s else self.LOW

    def cleanup(self, pins):
        self.cleaned = pins


class FakeJetbotRobot(object):
    instances = []

    def __init__(self):
        self.calls = []
        FakeJetbotRobot.instances.append(self)

    def set_motors(self, left, right):
        self.calls.append((left, right))

    def stop(self):
        self.calls.append("stop")


class RealBackendTest(unittest.TestCase):
    def setUp(self):
        self.gpio = FakeGPIO()
        package = types.ModuleType("Jetson")
        package.GPIO = self.gpio
        jetbot = types.ModuleType("jetbot")
        jetbot.Robot = FakeJetbotRobot
        self.saved = {k: sys.modules.get(k) for k in ("Jetson", "Jetson.GPIO", "jetbot")}
        sys.modules.update({"Jetson": package, "Jetson.GPIO": self.gpio, "jetbot": jetbot})
        self.cfg = load_config(CONFIG)
        hardware = self.cfg.hardware
        hardware.ultrasonic_trig_board_pin = TRIG
        hardware.ultrasonic_echo_board_pin = ECHO
        hardware.pose_udp_port = 0  # Let the OS pick a free port.

    def tearDown(self):
        for name, module in self.saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module

    def test_sonar_converts_echo_time_to_distance(self):
        from jetank.real.backend import HCSR04

        sensor = HCSR04(self.cfg.hardware)
        self.assertAlmostEqual(sensor.read(), 0.343, delta=0.05)
        sensor.close()
        self.assertEqual(self.gpio.cleaned, [TRIG, ECHO])

    def test_sonar_returns_none_without_echo(self):
        from jetank.real.backend import HCSR04

        self.gpio.echo_pulse_s = None
        self.assertIsNone(HCSR04(self.cfg.hardware).read())

    def test_sonar_refuses_to_guess_pins(self):
        from jetank.real.backend import HCSR04

        self.cfg.hardware.ultrasonic_echo_board_pin = None
        with self.assertRaisesRegex(ConfigError, "ultrasonic_trig_board_pin"):
            HCSR04(self.cfg.hardware)

    def test_drive_applies_signs_and_clamps(self):
        from jetank.real.backend import JetbotDrive

        self.cfg.hardware.motor_right_sign = -1
        drive = JetbotDrive(self.cfg.hardware)
        drive.set_wheels(0.5, 2.0)
        self.assertEqual(FakeJetbotRobot.instances[-1].calls[0], (0.5, -1.0))
        drive.close()

    def test_watchdog_stops_motors_when_commands_stop(self):
        from jetank.real.backend import JetbotDrive

        self.cfg.hardware.motor_watchdog_s = 0.1
        drive = JetbotDrive(self.cfg.hardware)
        drive.set_wheels(0.5, 0.5)
        calls = FakeJetbotRobot.instances[-1].calls
        deadline = time.monotonic() + 2.0
        while "stop" not in calls and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertIn("stop", calls)
        drive.close()

    def test_udp_pose_returns_latest_and_ignores_bad_packets(self):
        from jetank.real.backend import UdpPoseSource

        source = UdpPoseSource(self.cfg.hardware)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        packets = [b"not json", b"[1, 2]", b'{"x": 1}',
                   json.dumps({"x": 1.0, "y": 2.0, "yaw": 0.5, "t": 7.0}).encode(),
                   json.dumps({"x": 9.0, "y": 9.0, "yaw": 0.0, "ok": False}).encode()]
        for packet in packets:
            sender.sendto(packet, source.address)
        sender.close()
        time.sleep(0.05)
        fix = source.read()
        self.assertEqual(fix.pose, (1.0, 2.0, 0.5))
        self.assertIsNone(source.read())
        source.close()

    def test_navigator_runs_unchanged_on_the_real_backend(self):
        from jetank.real import create_real_robot

        grid = GridMap(100, 100, 0.05)
        robot = create_real_robot(self.cfg)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            address = robot.pose_source.address
            navigator = Navigator(self.cfg, grid, robot)
            navigator.set_goal(4.0, 2.5)
            self.assertEqual(navigator.state, PLANNING)
            message = json.dumps({"x": 0.5, "y": 2.5, "yaw": 1.57}).encode()
            for _ in range(10):
                sender.sendto(message, address)
                time.sleep(0.01)
                navigator.tick()
            self.assertEqual(navigator.state, ROTATE)
            calls = FakeJetbotRobot.instances[-1].calls
            moving = [c for c in calls if c != "stop"]
            # Facing +y with the goal to the +x side: a right turn in place.
            self.assertTrue(moving)
            self.assertGreater(moving[-1][0], 0.0)
            self.assertLess(moving[-1][1], 0.0)
        finally:
            sender.close()
            robot.close()
        self.assertEqual(FakeJetbotRobot.instances[-1].calls[-1], "stop")


if __name__ == "__main__":
    unittest.main()
