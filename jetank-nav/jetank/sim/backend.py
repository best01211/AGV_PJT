"""Simulated JETANK. Replaces the hardware behind the jetank.hal interfaces.

It imitates what makes the real robot hard: motors that differ from their
calibration, track slip, a wide single-beam sonar with dropped echoes, and
camera localization that is slow, late, noisy and fails on featureless views.

It does NOT render camera images, so it cannot predict how well ORB-SLAM3 will
localize. That has to be measured on the real space.
"""
import math
import random
import time

from ..geometry import Pose, clamp, wrap_angle
from ..config import ConfigError
from ..hal import Clock, Drive, PoseFix, PoseSource, RangeSensor, Robot

_PHYSICS_STEP_S = 0.02
_RAY_STEP_M = 0.02
_RAYS = 5
_CONTACT_GAP_S = 1.0


class SimWorld(object):
    def __init__(self, grid, cfg, start, seed=0, obstacles=(), lost_zones=()):
        self.grid = grid
        self.sim = cfg.sim
        self.sensor_offset = cfg.nav.sensor_offset_m
        self.sonar_mounts = sonar_mounts(cfg)
        self.pose = Pose(start[0], start[1], start[2])
        self.t = 0.0
        self.rng = random.Random(seed)
        self.obstacles = list(obstacles)
        self.lost_zones = list(lost_zones)
        self.collisions = 0
        self.command = (0.0, 0.0)
        self._left = 0.0
        self._right = 0.0
        self._turn_rate = 0.0
        self._last_contact = None
        self._next_fix = 0.0
        self._pending_fixes = []

    def active_obstacles(self):
        return [o for o in self.obstacles
                if o.get("t_on", 0.0) <= self.t < o.get("t_off", float("inf"))]

    def occupied(self, x, y):
        if self.grid.occupied_at(x, y):
            return True
        return any(math.hypot(x - o["x"], y - o["y"]) <= o["r"]
                   for o in self.active_obstacles())

    def _hits_footprint(self, x, y):
        radius = self.sim.footprint_radius_m
        if self.occupied(x, y):
            return True
        return any(self.occupied(x + radius * math.cos(a * math.pi / 4),
                                 y + radius * math.sin(a * math.pi / 4))
                   for a in range(8))

    def _track_speed(self, duty, gain):
        floor = self.sim.min_duty
        if abs(duty) <= floor:
            return 0.0
        fraction = (abs(duty) - floor) / (1.0 - floor)
        slip = 1.0 + self.rng.gauss(0.0, self.sim.slip_sigma)
        return math.copysign(fraction * self.sim.max_speed_mps * gain * slip, duty)

    def step(self, seconds):
        remaining = seconds
        while remaining > 1e-9:
            dt = min(_PHYSICS_STEP_S, remaining)
            self._physics(dt)
            self._capture_fix()
            self.t += dt
            remaining -= dt

    def _physics(self, dt):
        blend = min(1.0, dt / self.sim.motor_lag_s)
        left = self._track_speed(self.command[0], self.sim.left_gain)
        right = self._track_speed(self.command[1], self.sim.right_gain)
        self._left += (left - self._left) * blend
        self._right += (right - self._right) * blend
        speed = (self._left + self._right) / 2.0
        self._turn_rate = (self._right - self._left) / self.sim.track_m
        yaw = wrap_angle(self.pose.yaw + self._turn_rate * dt)
        x = self.pose.x + speed * dt * math.cos(yaw)
        y = self.pose.y + speed * dt * math.sin(yaw)
        if self._hits_footprint(x, y):
            # One lasting contact counts once, however often it flickers.
            if self._last_contact is None or self.t - self._last_contact > _CONTACT_GAP_S:
                self.collisions += 1
            self._last_contact = self.t
            x, y = self.pose.x, self.pose.y
            self._left, self._right = 0.0, 0.0
        self.pose = Pose(x, y, yaw)

    def _camera_blind(self):
        if abs(self._turn_rate) > self.sim.fix_blur_limit_rps:
            return True
        for zone in self.lost_zones:
            inside = (zone["x0"] <= self.pose.x <= zone["x1"]
                      and zone["y0"] <= self.pose.y <= zone["y1"])
            if not inside:
                continue
            if "yaw_deg" not in zone:
                return True
            off = wrap_angle(self.pose.yaw - math.radians(zone["yaw_deg"]))
            if abs(off) <= math.radians(zone["half_width_deg"]):
                return True
        return False

    def _capture_fix(self):
        if self.t < self._next_fix:
            return
        self._next_fix = self.t + 1.0 / self.sim.fix_rate_hz
        if self._camera_blind():
            return
        fix = Pose(self.pose.x + self.rng.gauss(0.0, self.sim.fix_sigma_m),
                   self.pose.y + self.rng.gauss(0.0, self.sim.fix_sigma_m),
                   wrap_angle(self.pose.yaw
                              + math.radians(self.rng.gauss(0.0, self.sim.fix_sigma_deg))))
        self._pending_fixes.append((self.t + self.sim.fix_latency_s, PoseFix(fix, self.t)))

    def pop_fix(self):
        latest = None
        while self._pending_fixes and self._pending_fixes[0][0] <= self.t:
            latest = self._pending_fixes.pop(0)[1]
        return latest

    def sonar(self, mount_angle=0.0, offset=None):
        """Range from a sonar mounted at mount_angle (radians, CCW from forward)."""
        if self.rng.random() < self.sim.range_miss_prob:
            return None
        offset = self.sensor_offset if offset is None else offset
        facing = self.pose.yaw + mount_angle
        origin_x = self.pose.x + offset * math.cos(facing)
        origin_y = self.pose.y + offset * math.sin(facing)
        half = math.radians(self.sim.range_half_fov_deg)
        nearest = None
        for ray in range(_RAYS):
            angle = facing - half + 2.0 * half * ray / (_RAYS - 1)
            reach = self.sim.range_min_m
            limit = self.sim.range_max_m if nearest is None else nearest
            while reach < limit:
                if self.occupied(origin_x + reach * math.cos(angle),
                                 origin_y + reach * math.sin(angle)):
                    nearest = reach
                    break
                reach += _RAY_STEP_M
        if nearest is None:
            return None
        noisy = nearest + self.rng.gauss(0.0, self.sim.range_sigma_m)
        return clamp(noisy, self.sim.range_min_m, self.sim.range_max_m)


class _SimDrive(Drive):
    def __init__(self, world):
        self._world = world

    def set_wheels(self, left, right):
        self._world.command = (clamp(left, -1.0, 1.0), clamp(right, -1.0, 1.0))

    def stop(self):
        self._world.command = (0.0, 0.0)


class _SimRange(RangeSensor):
    def __init__(self, world, mount_angle=0.0, offset=None):
        self._world = world
        self._angle = mount_angle
        self._offset = offset

    def read(self):
        return self._world.sonar(self._angle, self._offset)


class _SimPose(PoseSource):
    def __init__(self, world):
        self._world = world

    def read(self):
        return self._world.pop_fix()


class _SimClock(Clock):
    """Simulated time: sleeping advances the physics, so runs finish quickly.

    With a speed set, wall-clock pacing is added so a viewer can watch at that rate.
    """

    def __init__(self, world, speed=None):
        self._world = world
        self._speed = speed
        self._wall_start = time.monotonic()
        self._sim_start = world.t

    def now(self):
        return self._world.t

    def set_speed(self, speed):
        """Change the pacing without a jump: re-anchor wall and sim time here."""
        self._speed = speed
        self._wall_start = time.monotonic()
        self._sim_start = self._world.t

    def sleep(self, seconds):
        self._world.step(seconds)
        if self._speed:
            target = self._wall_start + (self._world.t - self._sim_start) / self._speed
            time.sleep(max(0.0, target - time.monotonic()))


def sonar_mounts(cfg):
    """[(name, angle_rad, offset_m)] from config "sonars"; front only if absent."""
    try:
        entries = cfg.sonars
    except ConfigError:
        return [("front", 0.0, cfg.nav.sensor_offset_m)]
    return [(e["name"], math.radians(e["angle_deg"]), e["offset_m"]) for e in entries]


def create_sim_robot(world, speed=None):
    sensors = {name: _SimRange(world, angle, offset)
               for name, angle, offset in world.sonar_mounts}
    front = sensors.get("front") or _SimRange(world)
    return Robot(_SimDrive(world), front, _SimPose(world),
                 _SimClock(world, speed), range_sensors=sensors)
