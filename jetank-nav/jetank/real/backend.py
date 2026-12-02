"""Real JETANK drivers behind the jetank.hal interfaces.

Jetson-only packages are imported inside the constructors so that the rest of
the project still imports on a PC.
"""
import json
import math
import socket
import threading
import time

from ..config import ConfigError
from ..geometry import Pose, clamp
from ..hal import Clock, Drive, PoseFix, PoseSource, RangeSensor, Robot

_SPEED_OF_SOUND_MPS = 343.0
_WATCHDOG_POLL_S = 0.05


class RealClock(Clock):
    def now(self):
        return time.monotonic()

    def sleep(self, seconds):
        time.sleep(seconds)


class JetbotDrive(Drive):
    """Drives the tracks through the jetbot library installed on the JETANK.

    A watchdog stops the motors if commands stop arriving, for example when the
    control loop hangs.
    """

    def __init__(self, hardware):
        from jetbot import Robot as JetbotRobot
        self._robot = JetbotRobot()
        self._left_sign = hardware.motor_left_sign
        self._right_sign = hardware.motor_right_sign
        self._limit_s = hardware.motor_watchdog_s
        self._lock = threading.Lock()
        self._last_command = None
        self._closing = threading.Event()
        self._watchdog = threading.Thread(target=self._watch)
        self._watchdog.daemon = True
        self._watchdog.start()

    def set_wheels(self, left, right):
        with self._lock:
            self._robot.set_motors(clamp(left, -1.0, 1.0) * self._left_sign,
                                   clamp(right, -1.0, 1.0) * self._right_sign)
            self._last_command = time.monotonic()

    def stop(self):
        with self._lock:
            self._robot.stop()
            self._last_command = None

    def _watch(self):
        while not self._closing.wait(_WATCHDOG_POLL_S):
            with self._lock:
                last = self._last_command
                if last is not None and time.monotonic() - last > self._limit_s:
                    self._robot.stop()
                    self._last_command = None

    def close(self):
        self.stop()
        self._closing.set()
        self._watchdog.join()


class HCSR04(RangeSensor):
    """HC-SR04 on Jetson.GPIO. Echo must go through a level shifter (5 V -> 3.3 V)."""

    def __init__(self, hardware):
        trig = hardware.ultrasonic_trig_board_pin
        echo = hardware.ultrasonic_echo_board_pin
        if trig is None or echo is None:
            raise ConfigError(
                "set hardware.ultrasonic_trig_board_pin and "
                "hardware.ultrasonic_echo_board_pin in config/robot.json "
                "to the BOARD pins you actually wired")
        import Jetson.GPIO as GPIO
        self._gpio = GPIO
        self._trig = trig
        self._echo = echo
        self._timeout_s = hardware.ultrasonic_timeout_s
        self._min_m = hardware.ultrasonic_min_m
        self._max_m = hardware.ultrasonic_max_m
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(trig, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(echo, GPIO.IN)

    def _wait_while(self, level, began):
        """Spin while echo equals level. Return the edge time, or None on timeout."""
        while self._gpio.input(self._echo) == level:
            now = time.perf_counter()
            if now - began > self._timeout_s:
                return None
        return time.perf_counter()

    def read(self):
        GPIO = self._gpio
        GPIO.output(self._trig, GPIO.HIGH)
        time.sleep(10e-6)
        GPIO.output(self._trig, GPIO.LOW)
        rise = self._wait_while(GPIO.LOW, time.perf_counter())
        if rise is None:
            return None
        fall = self._wait_while(GPIO.HIGH, rise)
        if fall is None:
            return None
        metres = (fall - rise) * _SPEED_OF_SOUND_MPS / 2.0
        return metres if self._min_m <= metres <= self._max_m else None

    def close(self):
        self._gpio.cleanup([self._trig, self._echo])


class UdpPoseSource(PoseSource):
    """Receives map-frame poses as JSON: {"x": m, "y": m, "yaw": rad, "t": s}.

    The localization process (ORB-SLAM3) sends these. It should send nothing
    while tracking is lost, or include "ok": false.
    """

    def __init__(self, hardware):
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind((hardware.pose_udp_host, hardware.pose_udp_port))
        self._socket.setblocking(False)

    @property
    def address(self):
        return self._socket.getsockname()

    def read(self):
        latest = None
        while True:
            try:
                packet = self._socket.recv(2048)
            except (BlockingIOError, InterruptedError):
                return latest
            parsed = self._parse(packet)
            if parsed is not None:
                latest = parsed

    @staticmethod
    def _parse(packet):
        try:
            message = json.loads(packet.decode("utf-8"))
            if message.get("ok", True) is False:
                return None
            pose = Pose(float(message["x"]), float(message["y"]), float(message["yaw"]))
            stamp = float(message.get("t", 0.0))
            # json.loads accepts NaN, and one NaN would poison the pose estimate for good.
            if not all(math.isfinite(value) for value in (pose.x, pose.y, pose.yaw, stamp)):
                return None
            return PoseFix(pose, stamp)
        except (ValueError, KeyError, TypeError, AttributeError):
            return None

    def close(self):
        self._socket.close()


def create_real_robot(cfg):
    hardware = cfg.hardware
    # Check the sonar first: it raises on missing pins before the motors start.
    sonar = HCSR04(hardware)
    drive = JetbotDrive(hardware)
    pose = UdpPoseSource(hardware)

    def close():
        drive.close()
        sonar.close()
        pose.close()

    return Robot(drive, sonar, pose, RealClock(), on_close=close)
