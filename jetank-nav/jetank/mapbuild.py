"""Builds an occupancy map from a scan log: poses plus sonar readings.

Each reading says the beam's cone is empty up to the measured range, and that
something lies on the arc at that range. A wide beam cannot say where on the arc,
so readings from other angles erase the wrong part. Cells the robot itself drove
through are free. Anything never observed stays unknown, which the loader treats
as occupied, so the robot will not plan through unscanned space.
"""
import bisect
import json
import math
import os

from .geometry import Pose, wrap_angle
from .gridmap import GridMap
from .pngio import write_png

FREE, OCCUPIED, UNKNOWN = 0, 1, 2
_GRAY = {FREE: 255, OCCUPIED: 0, UNKNOWN: 205}


class PoseTrack(object):
    """Time-ordered poses, interpolated, refusing to bridge long gaps."""

    def __init__(self, samples):
        ordered = sorted(samples, key=lambda sample: sample[0])
        self.times = [sample[0] for sample in ordered]
        self.poses = [sample[1] for sample in ordered]

    def at(self, t, max_gap_s):
        index = bisect.bisect_left(self.times, t)
        if index == 0 or index == len(self.times):
            if self.times and abs(t - self.times[min(index, len(self.times) - 1)]) < 1e-6:
                return self.poses[min(index, len(self.times) - 1)]
            return None
        t0, t1 = self.times[index - 1], self.times[index]
        if t1 - t0 > max_gap_s:
            return None
        a, b = self.poses[index - 1], self.poses[index]
        w = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return Pose(a.x + (b.x - a.x) * w, a.y + (b.y - a.y) * w,
                    wrap_angle(a.yaw + wrap_angle(b.yaw - a.yaw) * w))


def track_from_log(entries):
    return PoseTrack([(e["t"], Pose(e["x"], e["y"], e["yaw"]))
                      for e in entries if e.get("k") == "p"])


def readings_from_log(entries, mounts=None):
    """Sonar readings as (t, distance, mount_angle_rad, offset_m).

    mounts maps a sonar name to (angle_rad, offset_m). Without it, or for a name
    it lacks, a reading is (t, distance) and uses the front sonar's offset.
    """
    readings = []
    for e in entries:
        if e.get("k") != "r":
            continue
        mount = (mounts or {}).get(e.get("s", "front"))
        readings.append((e["t"], e["d"]) if mount is None else (e["t"], e["d"]) + tuple(mount))
    return readings


def mounts_from_config(cfg):
    from .sim.backend import sonar_mounts

    return {name: (angle, offset) for name, angle, offset in sonar_mounts(cfg)}


class BuiltMap(object):
    def __init__(self, width, height, resolution, origin, states):
        self.width, self.height = width, height
        self.resolution, self.origin = resolution, origin
        self.states = states

    def to_grid(self):
        """Occupied or unknown both block the planner."""
        cells = bytearray(0 if s == FREE else 1 for s in self.states)
        return GridMap(self.width, self.height, self.resolution, self.origin, cells)

    def save(self, json_path, image_name="map.png"):
        pixels = bytearray(self.width * self.height)
        for cy in range(self.height):
            row = (self.height - 1 - cy) * self.width
            for cx in range(self.width):
                pixels[row + cx] = _GRAY[self.states[cy * self.width + cx]]
        folder = os.path.dirname(os.path.abspath(json_path))
        if not os.path.isdir(folder):
            os.makedirs(folder)
        write_png(os.path.join(folder, image_name), self.width, self.height, pixels, 1)
        with open(json_path, "w", encoding="utf-8") as handle:
            json.dump({"image": image_name, "resolution_m": self.resolution,
                       "origin_xy_m": list(self.origin)}, handle, indent=2)


class OccupancyBuilder(object):
    """Log-odds occupancy over a fixed area, fed one sonar reading at a time.

    build_map uses it offline; the live scan view feeds it as readings arrive.
    """

    def __init__(self, x0, y0, width, height, mapping):
        self.x0, self.y0, self.width, self.height = x0, y0, width, height
        self.mapping = mapping
        self.res = mapping.resolution_m
        self.odds = [0.0] * (width * height)
        self.visited = set()
        res = self.res
        reach = int(math.ceil(mapping.body_radius_m / res))
        limit_sq = (mapping.body_radius_m / res) ** 2
        self._disk = [(dx, dy) for dy in range(-reach, reach + 1)
                      for dx in range(-reach, reach + 1) if dx * dx + dy * dy <= limit_sq]

    def index_of(self, x, y):
        cx, cy = int(math.floor((x - self.x0) / self.res)), int(math.floor((y - self.y0) / self.res))
        if 0 <= cx < self.width and 0 <= cy < self.height:
            return cy * self.width + cx
        return None

    def add_reading(self, pose, distance, mount_angle, offset):
        """Mark the beam's cone free up to distance and its arc occupied."""
        mapping, res = self.mapping, self.res
        half = math.radians(mapping.beam_half_deg)
        facing = pose.yaw + mount_angle
        origin_x = pose.x + offset * math.cos(facing)
        origin_y = pose.y + offset * math.sin(facing)
        hit = distance <= mapping.max_range_m
        limit = min(distance, mapping.max_range_m)
        rays = max(3, int(2.0 * half * limit / res) + 1)
        empty, solid = set(), set()
        for ray in range(rays):
            angle = facing - half + 2.0 * half * ray / (rays - 1)
            cos_a, sin_a = math.cos(angle), math.sin(angle)
            step = 0.0
            free_until = limit - res if hit else limit
            while step < free_until:
                index = self.index_of(origin_x + step * cos_a, origin_y + step * sin_a)
                if index is not None:
                    empty.add(index)
                step += res / 2.0
            if hit:
                index = self.index_of(origin_x + limit * cos_a, origin_y + limit * sin_a)
                if index is not None:
                    solid.add(index)
        for index in empty:
            self.odds[index] += mapping.log_free
        for index in solid:
            self.odds[index] += mapping.log_occupied

    def add_body(self, pose):
        """Where the robot's body has been is free, whatever the beam reported."""
        cx = int(math.floor((pose.x - self.x0) / self.res))
        cy = int(math.floor((pose.y - self.y0) / self.res))
        self.visited.add((cx, cy))

    def states(self):
        mapping, width, height = self.mapping, self.width, self.height
        states = bytearray(width * height)
        for index, value in enumerate(self.odds):
            if value >= mapping.occupied_threshold:
                states[index] = OCCUPIED
            elif value <= mapping.free_threshold:
                states[index] = FREE
            else:
                states[index] = UNKNOWN
        for cx, cy in self.visited:
            for dx, dy in self._disk:
                if 0 <= cx + dx < width and 0 <= cy + dy < height:
                    states[(cy + dy) * width + cx + dx] = FREE
        return states

    def built(self):
        return BuiltMap(self.width, self.height, self.res, (self.x0, self.y0), self.states())


def build_map(readings, track, mapping, sensor_offset_m):
    """Return a BuiltMap, plus a dict counting the readings used and skipped.

    A reading is (t, distance) for the front sonar, or
    (t, distance, mount_angle_rad, offset_m) for any sonar.
    """
    if not track.poses:
        raise ValueError("the scan has no poses, so a map cannot be placed")
    res = mapping.resolution_m
    reach = mapping.max_range_m + mapping.margin_m
    x0 = math.floor((min(p.x for p in track.poses) - reach) / res) * res
    y0 = math.floor((min(p.y for p in track.poses) - reach) / res) * res
    width = int(math.ceil((max(p.x for p in track.poses) + reach - x0) / res))
    height = int(math.ceil((max(p.y for p in track.poses) + reach - y0) / res))
    builder = OccupancyBuilder(x0, y0, width, height, mapping)
    used = skipped = no_echo = 0
    for reading in readings:
        t, distance = reading[0], reading[1]
        angle, offset = (reading[2], reading[3]) if len(reading) >= 4 else (0.0, sensor_offset_m)
        if distance is None:
            no_echo += 1  # No echo may be open space or absorbing material: no evidence.
            continue
        pose = track.at(t, mapping.max_pose_gap_s)
        if pose is None:
            skipped += 1
            continue
        used += 1
        builder.add_reading(pose, distance, angle, offset)
    for pose in track.poses:
        builder.add_body(pose)
    return builder.built(), {"used": used, "skipped_no_pose": skipped, "no_echo": no_echo}


def compare_maps(built, truth, tolerance_m=0.15):
    """Score a built map against a known map, as a floor plan would in the real space."""
    near_truth = truth.inflate(tolerance_m)
    occupied = correct = unsafe = free = 0
    grid = GridMap(built.width, built.height, built.resolution, built.origin,
                   bytearray(1 if s == OCCUPIED else 0 for s in built.states))
    for cy in range(built.height):
        for cx in range(built.width):
            state = built.states[cy * built.width + cx]
            x, y = built.origin[0] + (cx + 0.5) * built.resolution, \
                built.origin[1] + (cy + 0.5) * built.resolution
            tx, ty = truth.world_to_cell(x, y)
            inside = truth.in_bounds(tx, ty)
            if state == OCCUPIED:
                occupied += 1
                if inside and near_truth[truth.index(tx, ty)]:
                    correct += 1
            elif state == FREE:
                free += 1
                if not inside or truth.cells[truth.index(tx, ty)]:
                    unsafe += 1
    near_built = grid.inflate(tolerance_m)
    boundary = found = 0
    for cy in range(1, truth.height - 1):
        for cx in range(1, truth.width - 1):
            if not truth.cells[truth.index(cx, cy)]:
                continue
            around = (truth.cells[truth.index(cx + 1, cy)], truth.cells[truth.index(cx - 1, cy)],
                      truth.cells[truth.index(cx, cy + 1)], truth.cells[truth.index(cx, cy - 1)])
            if all(around):
                continue
            boundary += 1
            x, y = truth.cell_to_world(cx, cy)
            bx, by = grid.world_to_cell(x, y)
            if grid.in_bounds(bx, by) and near_built[grid.index(bx, by)]:
                found += 1
    return {"occupied_cells": occupied, "free_cells": free,
            "occupied_within_tolerance": correct / float(occupied) if occupied else 0.0,
            "wall_coverage": found / float(boundary) if boundary else 0.0,
            "free_cells_on_real_walls": unsafe}
