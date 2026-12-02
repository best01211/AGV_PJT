"""Scripted coverage scan, for the simulator. On the real robot a person drives."""
import math

from .navigator import ARRIVED
from .planner import astar
from .runner import run_goal

_STATION_SPACING_M = 0.9


def scan_stations(cfg, grid, start):
    """Evenly spaced, reachable stops over the free space."""
    inflation = cfg.nav.robot_radius_m + cfg.nav.safety_margin_m
    mask = grid.inflate(inflation)
    origin = grid.world_to_cell(start[0], start[1])
    spacing = int(_STATION_SPACING_M / grid.resolution)
    stations = []
    for row, cy in enumerate(range(spacing // 2, grid.height, spacing)):
        columns = list(range(spacing // 2, grid.width, spacing))
        # A boustrophedon order keeps the drives between stations short.
        for cx in (columns if row % 2 == 0 else reversed(columns)):
            if mask[grid.index(cx, cy)]:
                continue
            if astar(mask, grid.width, grid.height, origin, (cx, cy)) is not None:
                stations.append(grid.cell_to_world(cx, cy))
    return stations


def _also_read_sides(robot, on_tick):
    """While driving, the navigator reads the front sonar; read the others too."""
    others = [s for s in robot.range_sensors.values() if s is not robot.range_sensor]

    def tick(navigator):
        for sensor in others:
            sensor.read()
        if on_tick is not None:
            on_tick(navigator)
    return tick


def spin_in_place(robot, cfg, turns=None, on_tick=None):
    """Turn on the spot while reading the sensors, sweeping the sonars around.

    With n sonars spread around the body, 1/n of a turn already covers every
    direction, so that is the default.
    """
    if turns is None:
        turns = 1.0 / max(1, len(robot.range_sensors))
    speed = cfg.nav.relocalize_speed_rps
    half = speed * cfg.calibration.effective_track_m / 2.0
    fraction = half / cfg.calibration.max_speed_mps
    duty = cfg.calibration.min_duty + (1.0 - cfg.calibration.min_duty) * fraction
    period = 1.0 / cfg.nav.control_hz
    clock = robot.clock
    end = clock.now() + turns * 2.0 * math.pi / speed
    try:
        while clock.now() < end:
            robot.drive.set_wheels(-duty, duty)
            robot.pose_source.read()
            for sensor in robot.range_sensors.values():
                sensor.read()
            if on_tick is not None:
                on_tick(None)
            clock.sleep(period)
    finally:
        robot.drive.stop()


def autopilot_scan(robot, navigator, cfg, stations, on_station=None, on_tick=None):
    """Visit each station and spin. Return how many stations were reached."""
    reached = 0
    period = 1.0 / cfg.nav.control_hz
    for number, station in enumerate(stations, 1):
        result = run_goal(robot, navigator, station, period, cfg.nav.goal_timeout_s,
                          on_tick=_also_read_sides(robot, on_tick))
        if result["state"] == ARRIVED:
            reached += 1
            spin_in_place(robot, cfg, on_tick=on_tick)
        if on_station is not None:
            on_station(number, len(stations), result["state"])
    return reached
