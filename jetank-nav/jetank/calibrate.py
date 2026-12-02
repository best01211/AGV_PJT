"""Measures the motor calibration with a person and a tape measure.

Works through the hal, so the procedure itself can be tested against the simulator.
"""
import math

_START_DUTY = 0.1
_DUTY_STEP = 0.05
_PULSE_S = 1.0
_TEST_DUTY = 0.6
_STRAIGHT_S = 3.0
_SPIN_S = 4.0


def compute_max_speed(distance_m, seconds, duty, min_duty):
    """Speed at full duty, given the linear model used by the navigator."""
    fraction = (duty - min_duty) / (1.0 - min_duty)
    return distance_m / seconds / fraction


def compute_track(turn_deg, seconds, duty, min_duty, max_speed):
    """Effective track width. Larger than the real one, because tracks skid in turns."""
    fraction = (duty - min_duty) / (1.0 - min_duty)
    track_speed = fraction * max_speed
    return 2.0 * track_speed / (math.radians(turn_deg) / seconds)


def _pulse(robot, left, right, seconds):
    clock = robot.clock
    end = clock.now() + seconds
    try:
        while clock.now() < end:
            robot.drive.set_wheels(left, right)
            clock.sleep(0.05)
    finally:
        robot.drive.stop()
    clock.sleep(0.5)


def run_calibration(robot, ask, show=print):
    """ask(prompt) returns the person's answer as a string."""
    show("1/3 dead band: the duty is raised in steps until the tracks move.")
    duty = _START_DUTY
    while True:
        _pulse(robot, duty, duty, _PULSE_S)
        if ask("duty {:.2f}: did the robot move? [y/n] ".format(duty)).strip().lower().startswith("y"):
            break
        duty = round(duty + _DUTY_STEP, 3)
        if duty > 1.0:
            raise RuntimeError("the robot never moved; check the motors and the battery")
    min_duty = max(duty - _DUTY_STEP / 2.0, 0.0)

    show("2/3 speed: mark the start. The robot drives straight for {:.0f} s.".format(_STRAIGHT_S))
    ask("clear about 1 m ahead, then press Enter ")
    _pulse(robot, _TEST_DUTY, _TEST_DUTY, _STRAIGHT_S)
    distance = float(ask("distance travelled in metres: "))
    max_speed = compute_max_speed(distance, _STRAIGHT_S, _TEST_DUTY, min_duty)

    show("3/3 turning: mark the heading. The robot spins for {:.0f} s.".format(_SPIN_S))
    ask("press Enter ")
    _pulse(robot, -_TEST_DUTY, _TEST_DUTY, _SPIN_S)
    turned = float(ask("total degrees turned (more than 360 is fine): "))
    track = compute_track(turned, _SPIN_S, _TEST_DUTY, min_duty, max_speed)
    return {"min_duty": min_duty, "max_speed_mps": max_speed, "effective_track_m": track}
