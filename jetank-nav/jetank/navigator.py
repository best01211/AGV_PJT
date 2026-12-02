"""Goal-seeking state machine. Hardware access goes only through jetank.hal.

Normal flow: IDLE -> PLANNING -> ROTATE <-> DRIVE -> ARRIVED
Exceptions:  RELOCALIZE (pose lost), OBSTACLE_STOP (ultrasonic hit),
             BACKUP (pushing against something the sonar missed),
             OBSTACLE_SWEEP (turning to measure how wide an obstacle is), FAILED
"""
import math
from collections import deque

from .geometry import Pose, clamp, distance, wrap_angle
from .planner import astar, simplify

IDLE = "IDLE"
PLANNING = "PLANNING"
ROTATE = "ROTATE"
DRIVE = "DRIVE"
RELOCALIZE = "RELOCALIZE"
OBSTACLE_STOP = "OBSTACLE_STOP"
BACKUP = "BACKUP"
OBSTACLE_SWEEP = "OBSTACLE_SWEEP"
ARRIVED = "ARRIVED"
FAILED = "FAILED"

_NEEDS_POSE = (PLANNING, ROTATE, DRIVE)
_DONE = (IDLE, ARRIVED, FAILED)
_PLAN_RETRY_S = 1.0
_START_SEARCH_M = 0.5


class PoseEstimator(object):
    """Dead-reckons from commanded motion and corrects with low-rate pose fixes.

    Pose error grows with motion, not with time: a robot at rest keeps its pose
    however long the camera is blind. So the limit is on motion since the last fix.
    """

    def __init__(self, nav):
        self._nav = nav
        self.pose = None
        self.last_fix_t = None
        self.last_fix_pose = None
        self._outliers = 0
        self._blind_distance = 0.0
        self._blind_turn = 0.0

    def predict(self, v, w, dt):
        if self.pose is None or dt <= 0:
            return
        yaw = self.pose.yaw + w * dt
        self.pose = Pose(self.pose.x + v * dt * math.cos(yaw),
                         self.pose.y + v * dt * math.sin(yaw),
                         wrap_angle(yaw))
        self._blind_distance += abs(v) * dt
        self._blind_turn += abs(w) * dt

    def is_lost(self):
        return (self.pose is None
                or self._blind_distance > self._nav.max_blind_distance_m
                or self._blind_turn > math.radians(self._nav.max_blind_turn_deg))

    def is_fresh(self, now):
        return (self.last_fix_t is not None
                and now - self.last_fix_t <= self._nav.pose_timeout_s)

    def correct(self, fix, now):
        """Fuse a fix. A far-off fix counts only once it has been repeated."""
        if self.pose is None or not self.is_fresh(now):
            self.pose = fix
        else:
            jump = distance(self.pose.x, self.pose.y, fix.x, fix.y)
            if jump > self._nav.outlier_distance_m:
                self._outliers += 1
                if self._outliers < self._nav.outlier_confirm_count:
                    return False
                self.pose = fix
            else:
                blend = self._nav.pose_blend
                self.pose = Pose(
                    self.pose.x + blend * (fix.x - self.pose.x),
                    self.pose.y + blend * (fix.y - self.pose.y),
                    wrap_angle(self.pose.yaw
                               + blend * wrap_angle(fix.yaw - self.pose.yaw)))
        self._outliers = 0
        self._blind_distance = 0.0
        self._blind_turn = 0.0
        self.last_fix_t = now
        self.last_fix_pose = fix
        return True


class Navigator(object):
    def __init__(self, cfg, grid, robot, on_event=None):
        self.nav = cfg.nav
        self.calibration = cfg.calibration
        self.grid = grid
        self.robot = robot
        self.clock = robot.clock
        self.estimator = PoseEstimator(cfg.nav)
        self.state = IDLE
        self.reason = None
        self.goal = None
        self.path = []
        self.obstacles = []
        self.replans = 0
        self._on_event = on_event
        self._inflation = cfg.nav.robot_radius_m + cfg.nav.safety_margin_m
        self._static_mask = grid.inflate(self._inflation)
        self._waypoint = 0
        self._ranges = deque(maxlen=3)
        self._cmd_v = 0.0
        self._cmd_w = 0.0
        self._last_tick = None
        self._settle_start = None
        self._state_start = 0.0
        self._no_path_since = None
        self._next_plan_t = 0.0
        self._relocalizations = 0
        self._progress_t = 0.0
        self._progress_pose = None
        self._sweep_targets = []

    # --- public API ---------------------------------------------------------

    def set_goal(self, x, y):
        self.goal = (x, y)
        self.path = []
        self.replans = 0
        self.reason = None
        self._no_path_since = None
        self._next_plan_t = 0.0
        self._relocalizations = 0
        cx, cy = self.grid.world_to_cell(x, y)
        inside = self.grid.in_bounds(cx, cy)
        if not inside or self._static_mask[self.grid.index(cx, cy)]:
            self._fail("goal_blocked")
            return
        self._set_state(PLANNING)

    def cancel(self):
        self._stop()
        self.path = []
        self.goal = None
        self.reason = None
        self._set_state(IDLE)

    def is_done(self):
        return self.state in _DONE

    def status(self):
        """Snapshot in the shape the UE bridge will send to the viewer."""
        pose = self.estimator.pose
        return {
            "t": self.clock.now(),
            "state": self.state,
            "reason": self.reason,
            "pose": None if pose is None else {"x": pose.x, "y": pose.y, "yaw": pose.yaw},
            "goal": self.goal,
            "path": self._remaining_path(pose),
            "obstacles": [{"x": o[0], "y": o[1], "r": self.nav.obstacle_radius_m}
                          for o in self.obstacles],
            "replans": self.replans,
        }

    def _remaining_path(self, pose):
        """The plan still ahead, starting from the robot."""
        if not self.path or pose is None or self.state in _DONE:
            return []
        return [(pose.x, pose.y)] + list(self.path[self._waypoint:])

    def tick(self):
        now = self.clock.now()
        dt = 0.0 if self._last_tick is None else now - self._last_tick
        self._last_tick = now
        self.estimator.predict(self._cmd_v, self._cmd_w, dt)
        fix = self.robot.pose_source.read()
        if fix is not None:
            self.estimator.correct(fix.pose, now)
        self._ranges.append(self.robot.range_sensor.read())
        self.obstacles = [o for o in self.obstacles if o[2] > now]
        if self.state in _NEEDS_POSE and self.estimator.is_lost():
            self._stop()
            self._relocalizations += 1
            if self._relocalizations > self.nav.max_relocalizations:
                self._fail("localization_lost")
                return
            self._set_state(RELOCALIZE)
        handler = {PLANNING: self._tick_planning, ROTATE: self._tick_rotate,
                   DRIVE: self._tick_drive, RELOCALIZE: self._tick_relocalize,
                   OBSTACLE_STOP: self._tick_obstacle_stop,
                   OBSTACLE_SWEEP: self._tick_obstacle_sweep,
                   BACKUP: self._tick_backup}.get(self.state)
        if handler is None:
            self._stop()
        else:
            handler(now)

    # --- state handlers -----------------------------------------------------

    def _tick_planning(self, now):
        self._stop()
        if now < self._next_plan_t:
            return
        path = self._plan()
        if path is None:
            if self._no_path_since is None:
                self._no_path_since = now
            if now - self._no_path_since > self.nav.no_path_timeout_s:
                self._fail("no_path")
            self._next_plan_t = now + _PLAN_RETRY_S
            return
        self._no_path_since = None
        self.path = path
        self._waypoint = 1
        self._enter_rotate()

    def _tick_rotate(self, now):
        if self._arrived():
            return
        if self._advance_waypoint():
            self._settle_start = None
        target = self._target()
        pose = self.estimator.pose
        error = wrap_angle(math.atan2(target[1] - pose.y, target[0] - pose.x) - pose.yaw)
        tolerance = math.radians(self.nav.rotate_tolerance_deg)
        if self._settle_start is not None:
            self._stop()
            settled = self._settle_start + self.nav.settle_s
            if now < settled:
                return
            # Prefer a fix taken after coming to rest. If this view gives none,
            # go on dead reckoning: the blind-motion limit bounds the risk.
            fix_ok = self.estimator.last_fix_t > self._settle_start + self.nav.settle_s / 2
            if not fix_ok and now < settled + self.nav.settle_patience_s:
                return
            self._settle_start = None
            if abs(error) <= tolerance:
                self._enter_drive(now)
                return
        if abs(error) <= tolerance:
            self._stop()
            self._settle_start = now
            return
        speed = clamp(abs(error) * self.nav.rotate_kp,
                      self.nav.rotate_speed_min_rps, self.nav.rotate_speed_max_rps)
        self._command(0.0, math.copysign(speed, error))

    def _tick_drive(self, now):
        if self._arrived():
            return
        if self._advance_waypoint():
            self._stop()
            self._enter_rotate()
            return
        target = self._target()
        pose = self.estimator.pose
        remaining = distance(pose.x, pose.y, target[0], target[1])
        error = wrap_angle(math.atan2(target[1] - pose.y, target[0] - pose.x) - pose.yaw)
        if abs(error) > math.radians(self.nav.drive_heading_limit_deg):
            self._stop()
            self._enter_rotate()
            return
        if self._obstacle_ahead(remaining):
            self._stop()
            self._set_state(OBSTACLE_STOP)
            return
        if self._is_stuck(now):
            self._stop()
            self._event("stuck: no progress while driving")
            # Contact was probably near the front corner, which the sonar cannot see.
            self._add_obstacle(self.nav.robot_radius_m, now)
            if self._count_replan():
                self._set_state(BACKUP)
            return
        near = remaining < self.nav.approach_distance_m
        speed = self.nav.approach_speed_mps if near else self.nav.cruise_speed_mps
        turn = clamp(error * self.nav.drive_kp, -self.nav.drive_turn_max_rps,
                     self.nav.drive_turn_max_rps)
        self._command(speed, turn)

    def _tick_obstacle_stop(self, now):
        self._stop()
        if now - self._state_start < self.nav.obstacle_settle_s:
            return
        reading = self._median_range()
        if reading is not None and reading < self.nav.stop_distance_m:
            self._add_obstacle(reading + self.nav.sensor_offset_m, now)
            if not self._count_replan():
                return
            self._enter_sweep()
            return
        self._set_state(PLANNING)

    def _tick_backup(self, now):
        # Open loop and short: the only sonar faces forward, so reversing is blind.
        if now - self._state_start < self.nav.backup_distance_m / self.nav.backup_speed_mps:
            self._command(-self.nav.backup_speed_mps, 0.0)
        else:
            self._stop()
            self._enter_sweep()

    def _enter_sweep(self):
        """A single echo gives one point on an obstacle, not its width. Turn to find it."""
        yaw = self.estimator.pose.yaw
        sweep = math.radians(self.nav.obstacle_sweep_deg)
        self._sweep_targets = [yaw + sweep, yaw - sweep, yaw]
        self._set_state(OBSTACLE_SWEEP)

    def _tick_obstacle_sweep(self, now):
        reading = self._ranges[-1] if self._ranges else None
        if reading is not None and reading < self.nav.obstacle_sweep_range_m:
            self._add_sweep_hit(reading + self.nav.sensor_offset_m, now)
        timed_out = now - self._state_start > self.nav.obstacle_sweep_timeout_s
        error = wrap_angle(self._sweep_targets[0] - self.estimator.pose.yaw)
        if abs(error) <= math.radians(self.nav.rotate_tolerance_deg):
            self._sweep_targets.pop(0)
            self._stop()
        if timed_out or not self._sweep_targets:
            self._stop()
            self._set_state(PLANNING)
        elif abs(error) > math.radians(self.nav.rotate_tolerance_deg):
            self._command(0.0, math.copysign(self.nav.relocalize_speed_rps, error))

    def _tick_relocalize(self, now):
        fix_t = self.estimator.last_fix_t
        if fix_t is not None and fix_t > self._state_start:
            self._stop()
            self._set_state(PLANNING)
            return
        elapsed = now - self._state_start
        if elapsed > self.nav.relocalize_timeout_s:
            self._fail("localization_lost")
        elif elapsed < self.nav.relocalize_wait_s or self.estimator.pose is None:
            # With no pose ever received (SLAM not running), never move the robot.
            self._stop()
        else:
            # Turning shows the camera a different, hopefully richer, view.
            self._command(0.0, self.nav.relocalize_speed_rps)

    # --- helpers ------------------------------------------------------------

    def _target(self):
        return self.path[min(self._waypoint, len(self.path) - 1)]

    def _advance_waypoint(self):
        """Move on once the robot has come level with the corner along its segment.

        Being merely near a corner is not enough. Turning early cuts inside it, and
        that is exactly where the path runs closest to the wall.
        """
        pose = self.estimator.pose
        advanced = False
        while self._waypoint < len(self.path) - 1:
            ax, ay = self.path[self._waypoint - 1]
            bx, by = self.path[self._waypoint]
            length = distance(ax, ay, bx, by)
            if length > 1e-6:
                along = ((pose.x - bx) * (bx - ax) + (pose.y - by) * (by - ay)) / length
                if along < -self.nav.waypoint_tolerance_m:
                    break
            self._waypoint += 1
            advanced = True
        return advanced

    def _arrived(self):
        pose = self.estimator.pose
        gap = distance(pose.x, pose.y, self.goal[0], self.goal[1])
        if gap >= self.nav.goal_tolerance_m:
            return False
        self._stop()
        self._set_state(ARRIVED)
        return True

    def _enter_rotate(self):
        self._settle_start = None
        self._set_state(ROTATE)

    def _enter_drive(self, now):
        self._ranges.clear()
        self._progress_t = now
        self._progress_pose = self.estimator.last_fix_pose
        self._set_state(DRIVE)

    def _is_stuck(self, now):
        """Compare real fixes, since dead reckoning advances even against a wall."""
        if now - self._progress_t < self.nav.stuck_window_s:
            return False
        fix = self.estimator.last_fix_pose
        have_new_fix = self.estimator.last_fix_t > self._progress_t
        anchor = self._progress_pose
        self._progress_t = now
        self._progress_pose = fix
        if not have_new_fix:
            return False
        return distance(anchor.x, anchor.y, fix.x, fix.y) < self.nav.stuck_min_progress_m

    def _count_replan(self):
        self.replans += 1
        if self.replans > self.nav.max_replans:
            self._fail("too_many_replans")
            return False
        return True

    def _median_range(self):
        values = sorted(r for r in self._ranges if r is not None)
        return values[len(values) // 2] if values else None

    def _obstacle_ahead(self, remaining):
        """Stop for echoes before the waypoint; a wall behind it is not a block."""
        if sum(1 for r in self._ranges if r is not None) < 2:
            return False
        reading = self._median_range()
        if reading < self.nav.hard_stop_m:
            return True
        if reading >= self.nav.stop_distance_m:
            return False
        hit = reading + self.nav.sensor_offset_m
        return hit < remaining + self.nav.obstacle_ignore_margin_m

    def _add_obstacle(self, surface_distance, now):
        """Remember a disk whose near edge is surface_distance ahead of the robot."""
        pose = self.estimator.pose
        reach = surface_distance + self.nav.obstacle_radius_m
        x = pose.x + reach * math.cos(pose.yaw)
        y = pose.y + reach * math.sin(pose.yaw)
        expiry = now + self.nav.obstacle_ttl_s
        self.obstacles.append((x, y, expiry))
        self._event("obstacle at ({:.2f}, {:.2f})".format(x, y))

    def _add_sweep_hit(self, surface_distance, now):
        """Keep an echo unless the map or an earlier echo already explains it."""
        pose = self.estimator.pose
        x = pose.x + surface_distance * math.cos(pose.yaw)
        y = pose.y + surface_distance * math.sin(pose.yaw)
        cx, cy = self.grid.world_to_cell(x, y)
        if not self.grid.in_bounds(cx, cy) or self._static_mask[self.grid.index(cx, cy)]:
            return
        radius = self.nav.obstacle_radius_m
        if any(distance(x + radius * math.cos(pose.yaw), y + radius * math.sin(pose.yaw), o[0], o[1])
               < self.nav.obstacle_merge_m for o in self.obstacles):
            return
        self._add_obstacle(surface_distance, now)

    def _plan(self):
        mask = bytearray(self._static_mask)
        radius = self.nav.obstacle_radius_m + self._inflation
        for x, y, _ in self.obstacles:
            self.grid.stamp_disk(mask, x, y, radius)
        pose = self.estimator.pose
        start = self.grid.world_to_cell(pose.x, pose.y)
        goal = self.grid.world_to_cell(self.goal[0], self.goal[1])
        if not self.grid.in_bounds(start[0], start[1]):
            return None
        # Pose noise can place the robot just inside the inflated border.
        reach = int(_START_SEARCH_M / self.grid.resolution)
        start = self.grid.nearest_free(mask, start, reach)
        if start is None:
            return None
        cells = astar(mask, self.grid.width, self.grid.height, start, goal)
        if cells is None:
            return None
        points = [self.grid.cell_to_world(c[0], c[1])
                  for c in simplify(mask, self.grid.width, cells)]
        return [(pose.x, pose.y)] + points[1:-1] + [self.goal]

    def _command(self, v, w):
        half = w * self.calibration.effective_track_m / 2.0
        top = self.calibration.max_speed_mps
        left, right = (v - half) / top, (v + half) / top
        scale = max(1.0, abs(left), abs(right))
        self._cmd_v, self._cmd_w = v / scale, w / scale
        self.robot.drive.set_wheels(self._to_duty(left / scale), self._to_duty(right / scale))

    def _to_duty(self, fraction):
        """Map a fraction of top speed past the motors' dead band."""
        if abs(fraction) < 1e-3:
            return 0.0
        floor = self.calibration.min_duty
        return math.copysign(floor + (1.0 - floor) * abs(fraction), fraction)

    def _stop(self):
        self._cmd_v, self._cmd_w = 0.0, 0.0
        self.robot.drive.stop()

    def _fail(self, reason):
        self._stop()
        self.reason = reason
        self._set_state(FAILED)

    def _set_state(self, state):
        if state != self.state:
            detail = " ({})".format(self.reason) if state == FAILED else ""
            self._event("{} -> {}{}".format(self.state, state, detail))
        self.state = state
        self._state_start = self.clock.now()

    def _event(self, message):
        if self._on_event is not None:
            self._on_event(self.clock.now(), message)
