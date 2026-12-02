"""Draws a finished run to a PNG so it can be checked without any GUI."""
from .pngio import write_png

_SCALE = 6
_TRUTH = (30, 90, 220)
_ESTIMATE = (240, 150, 30)
_PLAN = (40, 170, 90)
_DETECTED = (220, 40, 40)
_WORLD_OBSTACLE = (240, 170, 170)
_GOAL = (150, 40, 190)


class Canvas(object):
    def __init__(self, grid):
        self.grid = grid
        self.width = grid.width * _SCALE
        self.height = grid.height * _SCALE
        self.pixels = bytearray(b"\xff" * (self.width * self.height * 3))
        for cy in range(grid.height):
            for cx in range(grid.width):
                if grid.cells[grid.index(cx, cy)]:
                    self._fill_cell(cx, cy, (45, 45, 45))

    def _fill_cell(self, cx, cy, color):
        for py in range((self.grid.height - 1 - cy) * _SCALE,
                        (self.grid.height - cy) * _SCALE):
            for px in range(cx * _SCALE, (cx + 1) * _SCALE):
                self._dot(px, py, color)

    def _dot(self, px, py, color):
        if 0 <= px < self.width and 0 <= py < self.height:
            offset = (py * self.width + px) * 3
            self.pixels[offset:offset + 3] = bytes(color)

    def _to_pixel(self, x, y):
        scale = _SCALE / self.grid.resolution
        return (int((x - self.grid.origin[0]) * scale),
                self.height - 1 - int((y - self.grid.origin[1]) * scale))

    def polyline(self, points, color):
        for a, b in zip(points, points[1:]):
            ax, ay = self._to_pixel(a[0], a[1])
            bx, by = self._to_pixel(b[0], b[1])
            steps = max(abs(ax - bx), abs(ay - by), 1)
            for i in range(steps + 1):
                px = ax + (bx - ax) * i // steps
                py = ay + (by - ay) * i // steps
                self._dot(px, py, color)
                self._dot(px + 1, py, color)

    def circle(self, x, y, radius, color, filled=False):
        cx, cy = self._to_pixel(x, y)
        reach = int(radius * _SCALE / self.grid.resolution)
        for dy in range(-reach, reach + 1):
            for dx in range(-reach, reach + 1):
                ring = dx * dx + dy * dy
                if ring <= reach * reach and (filled or ring >= (reach - 1.5) ** 2):
                    self._dot(cx + dx, cy + dy, color)

    def save(self, path):
        write_png(path, self.width, self.height, self.pixels, 3)


def render_run(path, grid, truth, estimate, plans, detected, world_obstacles, goals):
    """Blue: true path. Orange: estimate. Green: plans. Red: detected obstacles."""
    canvas = Canvas(grid)
    for obstacle in world_obstacles:
        canvas.circle(obstacle["x"], obstacle["y"], obstacle["r"], _WORLD_OBSTACLE, True)
    for plan in plans:
        canvas.polyline(plan, _PLAN)
    canvas.polyline(estimate, _ESTIMATE)
    canvas.polyline(truth, _TRUTH)
    for x, y in detected:
        canvas.circle(x, y, 0.05, _DETECTED, True)
    for goal in goals:
        canvas.circle(goal[0], goal[1], 0.08, _GOAL)
    if truth:
        canvas.circle(truth[0][0], truth[0][1], 0.06, _TRUTH, True)
    canvas.save(path)
