"""Manual driving for the pre-scan. Keys: w a s d move, m mark a spot, q quit.

Motion stops when no key has arrived for a moment, so a dropped SSH session or a
released key cannot leave the robot driving. Driving forward into something the
sonar can see is refused.
"""
import select
import sys

_MOTION = {"w": (1.0, 1.0), "s": (-1.0, -1.0), "a": (-0.7, 0.7), "d": (0.7, -0.7)}
_KEY_HOLD_S = 0.6  # Keyboard auto-repeat starts after about 0.5 s.


def teleop(robot, log, read_key, duty, stop_distance_m, period_s=0.1, show=print):
    """Run until q. read_key() returns one character or None without blocking."""
    clock = robot.clock
    command = (0.0, 0.0)
    held_until = 0.0
    marks = 0
    try:
        while True:
            now = clock.now()
            key = read_key()
            if key == "q":
                return marks
            if key == "m":
                marks += 1
                name = "M{}".format(marks)
                log.write({"k": "m", "t": now, "name": name})
                show("mark {} at t={:.2f}".format(name, now))
            elif key == " ":
                command, held_until = (0.0, 0.0), 0.0
            elif key in _MOTION:
                command, held_until = _MOTION[key], now + _KEY_HOLD_S
            robot.pose_source.read()
            reading = robot.range_sensor.read()
            moving = command if now < held_until else (0.0, 0.0)
            forward = moving[0] > 0 and moving[1] > 0
            if forward and reading is not None and reading < stop_distance_m:
                moving = (0.0, 0.0)
            if moving == (0.0, 0.0):
                robot.drive.stop()
            else:
                robot.drive.set_wheels(moving[0] * duty, moving[1] * duty)
            clock.sleep(period_s)
    finally:
        robot.drive.stop()


class TerminalKeys(object):
    """Reads single key presses without Enter. Linux only, as on the Jetson."""

    def __enter__(self):
        import termios
        import tty

        self._termios = termios
        self._saved = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, *_):
        self._termios.tcsetattr(sys.stdin, self._termios.TCSADRAIN, self._saved)

    def __call__(self):
        ready, _, _ = select.select([sys.stdin], [], [], 0)
        return sys.stdin.read(1).lower() if ready else None
