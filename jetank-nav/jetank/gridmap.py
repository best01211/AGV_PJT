"""2D occupancy grid. Stored bottom-up: cell (0, 0) is at the map origin.

On disk a map is map.json plus an image. White pixels are free; anything darker
is treated as occupied, so unknown areas are never driven through.
"""
import json
import math
import os
from collections import deque

from .pngio import read_png_gray, write_png

FREE_THRESHOLD = 250


class GridMap(object):
    def __init__(self, width, height, resolution, origin=(0.0, 0.0), cells=None):
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin = origin
        self.cells = bytearray(width * height) if cells is None else cells

    @classmethod
    def load(cls, json_path):
        with open(json_path, encoding="utf-8") as handle:
            meta = json.load(handle)
        image = os.path.join(os.path.dirname(json_path), meta["image"])
        width, height, gray = read_png_gray(image)
        cells = bytearray(width * height)
        for cy in range(height):
            row = (height - 1 - cy) * width
            for cx in range(width):
                if gray[row + cx] < FREE_THRESHOLD:
                    cells[cy * width + cx] = 1
        origin = tuple(meta["origin_xy_m"])
        return cls(width, height, meta["resolution_m"], origin, cells)

    def save(self, json_path, image_name="map.png"):
        pixels = bytearray(self.width * self.height)
        for cy in range(self.height):
            row = (self.height - 1 - cy) * self.width
            for cx in range(self.width):
                occupied = self.cells[cy * self.width + cx]
                pixels[row + cx] = 0 if occupied else 255
        folder = os.path.dirname(json_path)
        write_png(os.path.join(folder, image_name), self.width, self.height,
                  pixels, 1)
        meta = {"image": image_name, "resolution_m": self.resolution,
                "origin_xy_m": list(self.origin)}
        with open(json_path, "w", encoding="utf-8") as handle:
            json.dump(meta, handle, indent=2)

    def index(self, cx, cy):
        return cy * self.width + cx

    def in_bounds(self, cx, cy):
        return 0 <= cx < self.width and 0 <= cy < self.height

    def world_to_cell(self, x, y):
        return (int(math.floor((x - self.origin[0]) / self.resolution)),
                int(math.floor((y - self.origin[1]) / self.resolution)))

    def cell_to_world(self, cx, cy):
        return (self.origin[0] + (cx + 0.5) * self.resolution,
                self.origin[1] + (cy + 0.5) * self.resolution)

    def occupied_at(self, x, y):
        cx, cy = self.world_to_cell(x, y)
        if not self.in_bounds(cx, cy):
            return True
        return bool(self.cells[self.index(cx, cy)])

    def fill_rect(self, x0, y0, x1, y1):
        c0x, c0y = self.world_to_cell(x0, y0)
        c1x, c1y = self.world_to_cell(x1, y1)
        for cy in range(max(c0y, 0), min(c1y, self.height - 1) + 1):
            for cx in range(max(c0x, 0), min(c1x, self.width - 1) + 1):
                self.cells[self.index(cx, cy)] = 1

    def _disk(self, radius):
        reach = int(math.ceil(radius / self.resolution))
        limit = (radius / self.resolution) ** 2
        return [(dx, dy)
                for dy in range(-reach, reach + 1)
                for dx in range(-reach, reach + 1)
                if dx * dx + dy * dy <= limit]

    def stamp_disk(self, mask, x, y, radius):
        cx, cy = self.world_to_cell(x, y)
        for dx, dy in self._disk(radius):
            if self.in_bounds(cx + dx, cy + dy):
                mask[self.index(cx + dx, cy + dy)] = 1

    def inflate(self, radius):
        """Return a mask of cells a robot of this radius cannot be centred on."""
        mask = bytearray(self.width * self.height)
        disk = self._disk(radius)
        for cy in range(self.height):
            for cx in range(self.width):
                if not self.cells[self.index(cx, cy)]:
                    continue
                for dx, dy in disk:
                    if self.in_bounds(cx + dx, cy + dy):
                        mask[self.index(cx + dx, cy + dy)] = 1
        return mask

    def nearest_free(self, mask, start, max_cells):
        """Breadth-first search for the closest free cell, or None."""
        seen = {start}
        queue = deque([start])
        while queue:
            cx, cy = queue.popleft()
            if not mask[self.index(cx, cy)]:
                return (cx, cy)
            for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                near = abs(nx - start[0]) <= max_cells and abs(ny - start[1]) <= max_cells
                if near and self.in_bounds(nx, ny) and (nx, ny) not in seen:
                    seen.add((nx, ny))
                    queue.append((nx, ny))
        return None
