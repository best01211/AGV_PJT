"""Records what a robot senses and commands, for map building and evaluation.

The log is JSON lines. Logging wraps the hal interfaces, so it works the same for
the simulator and the real robot, and for autonomous or manual driving.

  {"k": "r", "t": 1.2, "d": 0.84, "s": "front"}        sonar reading (d may be null;
                                                       s names the mount, front if absent)
  {"k": "p", "t": 1.1, "x": 0.5, "y": 0.6, "yaw": 0.0}  pose fix
  {"k": "c", "t": 1.2, "l": 0.4, "r": 0.4}              track command
  {"k": "m", "t": 5.0, "name": "A"}                     operator mark at a measured spot
"""
import json

from .hal import Drive, PoseSource, RangeSensor, Robot


class ScanLog(object):
    def __init__(self, path):
        self._handle = open(path, "w", encoding="utf-8")

    def write(self, entry):
        self._handle.write(json.dumps(entry) + "\n")

    def close(self):
        self._handle.close()


def read_log(path):
    """Read a log. A truncated last line, from a crash or power loss, is ignored."""
    entries = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            try:
                entries.append(json.loads(line))
            except ValueError:
                break
    return entries


class _LoggedRange(RangeSensor):
    def __init__(self, inner, log, clock, name="front"):
        self._inner, self._log, self._clock, self._name = inner, log, clock, name

    def read(self):
        reading = self._inner.read()
        self._log.write({"k": "r", "t": self._clock.now(), "d": reading, "s": self._name})
        return reading


class _LoggedPose(PoseSource):
    def __init__(self, inner, log, clock):
        self._inner, self._log, self._clock = inner, log, clock

    def read(self):
        fix = self._inner.read()
        if fix is not None:
            # Prefer capture time. Without one, reception time is the best available.
            stamp = fix.stamp if fix.stamp > 0 else self._clock.now()
            self._log.write({"k": "p", "t": stamp, "x": fix.pose.x, "y": fix.pose.y,
                             "yaw": fix.pose.yaw})
        return fix


class _LoggedDrive(Drive):
    def __init__(self, inner, log, clock):
        self._inner, self._log, self._clock = inner, log, clock

    def set_wheels(self, left, right):
        self._log.write({"k": "c", "t": self._clock.now(), "l": left, "r": right})
        self._inner.set_wheels(left, right)

    def stop(self):
        self._log.write({"k": "c", "t": self._clock.now(), "l": 0.0, "r": 0.0})
        self._inner.stop()


def with_logging(robot, log):
    """Return a robot whose sensors and motors also write to the log."""
    clock = robot.clock
    sensors = {name: (_LoggedRange(sensor, log, clock, name)
                      if sensor is not robot.range_sensor else None)
               for name, sensor in robot.range_sensors.items()}
    front = _LoggedRange(robot.range_sensor, log, clock, "front")
    for name in sensors:
        if sensors[name] is None:
            sensors[name] = front
    return Robot(_LoggedDrive(robot.drive, log, clock), front,
                 _LoggedPose(robot.pose_source, log, clock),
                 clock, range_sensors=sensors)
