"""Hardware abstraction layer.

The navigator only talks to these interfaces. jetank.sim and jetank.real each
provide an implementation, so nothing above this layer changes between them.
"""
from typing import NamedTuple

from .geometry import Pose


class PoseFix(NamedTuple):
    pose: Pose
    stamp: float


class Drive(object):
    def set_wheels(self, left, right):
        """Set track duty cycles, each in [-1, 1]."""
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError


class RangeSensor(object):
    def read(self):
        """Return metres from the sensor face, or None when there is no echo."""
        raise NotImplementedError


class PoseSource(object):
    def read(self):
        """Return the newest unread PoseFix in the map frame, or None."""
        raise NotImplementedError


class Clock(object):
    def now(self):
        raise NotImplementedError

    def sleep(self, seconds):
        raise NotImplementedError


SONAR_NAMES = ("front", "back", "left", "right")


class Robot(object):
    """range_sensor is the front sonar, which the navigator uses for safety stops.

    range_sensors maps a mount name (see SONAR_NAMES and "sonars" in the config)
    to a sensor. Scanning reads all of them. A robot with only a front sonar has
    {"front": range_sensor}.
    """

    def __init__(self, drive, range_sensor, pose_source, clock, on_close=None,
                 range_sensors=None):
        self.drive = drive
        self.range_sensor = range_sensor
        self.range_sensors = dict(range_sensors) if range_sensors else {"front": range_sensor}
        self.pose_source = pose_source
        self.clock = clock
        self._on_close = on_close

    def close(self):
        self.drive.stop()
        if self._on_close is not None:
            self._on_close()
