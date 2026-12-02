"""Live scan then navigate, for watching in the browser (viewer/scan.html).

Phase 1, scan: the simulated JETANK visits stations and turns in place while its
four sonars (front, back, left, right) read. Each reading is put into an
occupancy grid as soon as a pose fix brackets it, the same way build-map does
offline, and the grid is streamed to the viewer as it grows.

Phase 2, navigate: the finished grid (unknown counts as blocked) becomes the
robot's only map. Clicking a cell sets a goal; A* plans on that grid and the
robot drives it.

Only the simulator is wired here. Real sonar pins come later (see README).
"""
import math
import os
import time

from .geometry import Pose
from .mapbuild import OccupancyBuilder, PoseTrack
from .navigator import Navigator
from .runner import run_service
from .scan import autopilot_scan, scan_stations
from .scanlog import with_logging

_PUBLISH_WALL_S = 0.15


class _LiveTrack(PoseTrack):
    def __init__(self):
        PoseTrack.__init__(self, [])

    def append(self, t, pose):
        if self.times and t < self.times[-1]:
            return
        self.times.append(t)
        self.poses.append(pose)


class LiveFeed(object):
    """Takes the ScanLog entries and turns them into a growing map.

    with_logging() only needs an object with write(), so this sits where the log
    file would and sees exactly what a recorded scan would contain.
    """

    def __init__(self, builder, mounts, mapping, trail_every_s=0.3):
        self.builder = builder
        self.mounts = mounts
        self.mapping = mapping
        self.track = _LiveTrack()
        self.pending = []
        self.last = {name: None for name in mounts}
        self.readings = 0
        self.trail = []
        self._trail_every = trail_every_s
        self.recording = True

    def write(self, entry):
        kind = entry.get("k")
        if kind == "r":
            name = entry.get("s", "front")
            self.last[name] = entry["d"]
            if self.recording and entry["d"] is not None and name in self.mounts:
                self.pending.append((entry["t"], entry["d"], name))
        elif kind == "p":
            pose = Pose(entry["x"], entry["y"], entry["yaw"])
            self.track.append(entry["t"], pose)
            if not self.trail or entry["t"] - self.trail[-1][2] >= self._trail_every:
                self.trail.append((pose.x, pose.y, entry["t"]))
            if self.recording:
                self.builder.add_body(pose)
                self._flush()

    def _flush(self):
        if not self.track.times:
            return
        newest = self.track.times[-1]
        keep = []
        for t, distance, name in self.pending:
            if t > newest:
                keep.append((t, distance, name))
                continue
            pose = self.track.at(t, self.mapping.max_pose_gap_s)
            if pose is None:
                continue
            angle, offset = self.mounts[name]
            self.builder.add_reading(pose, distance, angle, offset)
            self.readings += 1
        self.pending = keep


def _cells_text(states):
    return states.decode("ascii") if isinstance(states, bytes) else \
        bytes(48 + s for s in states).decode("ascii")


class LiveSession(object):
    def __init__(self, cfg, truth_grid, world, robot, bridge, mounts, out_map=None):
        self.cfg = cfg
        self.truth = truth_grid
        self.world = world
        self.bridge = bridge
        self.mounts = mounts
        self.out_map = out_map
        builder = OccupancyBuilder(truth_grid.origin[0], truth_grid.origin[1],
                                   truth_grid.width, truth_grid.height, cfg.mapping)
        self.feed = LiveFeed(builder, mounts, cfg.mapping)
        self.robot = with_logging(robot, self.feed)
        self.phase = "wait"
        self.station = (0, 0)
        self.stations = []
        self.nav_grid = None
        self._cells = None
        self._next_publish = 0.0
        self._navigator = None

    # --- status -------------------------------------------------------------

    def _sonar_status(self):
        return [{"name": name, "angle": angle, "offset": offset, "d": self.feed.last.get(name)}
                for name, (angle, offset) in self.mounts.items()]

    def _extra(self):
        pose = self.world.pose
        if self.phase == "scan" or self._cells is None:
            self._cells = _cells_text(self.feed.builder.states())
        return {
            "phase": self.phase,
            "sonars": self._sonar_status(),
            "scan": {"cells": self._cells, "readings": self.feed.readings,
                     "station": self.station[0], "stations": self.station[1]},
            "stations": [list(s) for s in self.stations],
            "trail": [[x, y] for x, y, _ in self.feed.trail[-600:]],
            "truth": {"pose": {"x": pose.x, "y": pose.y, "yaw": pose.yaw},
                      "obstacles": [{"x": o["x"], "y": o["y"], "r": o["r"]}
                                    for o in self.world.active_obstacles()],
                      "collisions": self.world.collisions},
        }

    def _publish(self, navigator, force=False):
        wall = time.monotonic()
        if not force and wall < self._next_publish:
            return
        self._next_publish = wall + _PUBLISH_WALL_S
        status = navigator.status() if navigator is not None else {
            "t": self.world.t, "state": "IDLE", "reason": None, "pose": None, "goal": None,
            "path": [], "obstacles": [], "replans": 0}
        if status["pose"] is None and navigator is None:
            p = self.world.pose
            status["pose"] = {"x": p.x, "y": p.y, "yaw": p.yaw}
        status["type"] = "status"
        status["source"] = "sim"
        status.update(self._extra())
        self.bridge.publish_status(status)

    def _on_command(self, command):
        if command["type"] == "speed" and hasattr(self.robot.clock, "set_speed"):
            self.robot.clock.set_speed(command["value"])

    def _drain_commands(self):
        """During the scan only speed changes are honoured."""
        for command in self.bridge.poll_commands():
            if command["type"] in ("speed",):
                self._on_command(command)

    # --- phases -------------------------------------------------------------

    def wait_for_viewer(self, should_stop):
        while self.bridge.client_count() == 0 and not should_stop():
            time.sleep(0.1)
        time.sleep(0.5)  # Let the page draw the empty map first.

    def run_scan(self):
        cfg = self.cfg
        start = (self.world.pose.x, self.world.pose.y)
        # Getting between stations uses the true map, as sim-scan does; the map
        # being built comes only from what the sonars read.
        navigator = Navigator(cfg, self.truth, self.robot)
        self._navigator = navigator
        self.stations = scan_stations(cfg, self.truth, start)
        self.phase = "scan"
        self.station = (0, len(self.stations))

        def on_tick(nav):
            self._drain_commands()
            self._publish(navigator)

        def on_station(number, total, state):
            self.station = (number, total)

        # Spin once at the start so the map is not blank while it drives off.
        from .scan import spin_in_place

        spin_in_place(self.robot, cfg, on_tick=on_tick)
        reached = autopilot_scan(self.robot, navigator, cfg, self.stations,
                                 on_station=on_station, on_tick=on_tick)
        self.feed.recording = False
        built = self.feed.builder.built()
        self.nav_grid = built.to_grid()
        if self.out_map:
            built.save(self.out_map)
        self._cells = _cells_text(built.states)
        return reached

    def run_navigation(self, should_stop):
        cfg = self.cfg
        self.phase = "nav"
        self.bridge.poll_commands()  # Clicks made during the scan are dropped.
        navigator = Navigator(cfg, self.nav_grid, self.robot, on_event=None)
        self._navigator = navigator
        others = [s for s in self.robot.range_sensors.values()
                  if s is not self.robot.range_sensor]

        def extra():
            for sensor in others:
                sensor.read()  # For the beams on screen only.
            return self._extra()

        run_service(self.robot, navigator, self.bridge, "sim", 1.0 / cfg.nav.control_hz,
                    cfg.nav.goal_timeout_s, publish_period_s=0.2, extra_status=extra,
                    should_stop=should_stop, on_command=self._on_command)


def start_session(cfg, truth_grid, scenario, args, viewer_path):
    """Entry for run.py scan-live."""
    from .bridge import Bridge, map_message
    from .sim import SimWorld, create_sim_robot
    from .mapbuild import mounts_from_config

    sx, sy, syaw = scenario["start"]
    world = SimWorld(truth_grid, cfg, (sx, sy, math.radians(syaw)), seed=args.seed,
                     obstacles=scenario.get("obstacles", ()))
    robot = create_sim_robot(world, speed=args.speed)
    bridge = Bridge(args.host, args.port, map_message(truth_grid), viewer_path)
    bridge.start()
    out_map = os.path.abspath(args.out) if args.out else None
    session = LiveSession(cfg, truth_grid, world, robot, bridge, mounts_from_config(cfg),
                          out_map)
    print("viewer: http://{0}:{1}/   (Ctrl+C to stop)".format(args.host, args.port))
    stopped = []
    should_stop = lambda: bool(stopped)  # noqa: E731
    try:
        print("waiting for a viewer to connect...")
        session.wait_for_viewer(should_stop)
        print("scanning with sonars:", ", ".join(session.mounts))
        reached = session.run_scan()
        print("scan done: {}/{} stations, {} readings, {:.0f} s simulated, {} collisions".format(
            reached, len(session.stations), session.feed.readings, world.t, world.collisions))
        if out_map:
            print("wrote", out_map)
        print("navigation: click the map in the viewer to set a goal")
        session.run_navigation(should_stop)
    except KeyboardInterrupt:
        stopped.append(True)
    finally:
        robot.drive.stop()
        bridge.stop()
    return 0
