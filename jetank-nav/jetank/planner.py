"""A* over an inflated occupancy mask, followed by line-of-sight simplification."""
import heapq
import math

_SQRT2 = math.sqrt(2.0)
_MOVES = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, _SQRT2), (1, -1, _SQRT2), (-1, 1, _SQRT2), (-1, -1, _SQRT2))


def _octile(ax, ay, bx, by):
    dx, dy = abs(ax - bx), abs(ay - by)
    return max(dx, dy) + (_SQRT2 - 1.0) * min(dx, dy)


def astar(mask, width, height, start, goal):
    """Return a list of (cx, cy) from start to goal, or None if unreachable."""
    start_i = start[1] * width + start[0]
    goal_i = goal[1] * width + goal[0]
    if mask[start_i] or mask[goal_i]:
        return None
    best = {start_i: 0.0}
    parent = {}
    frontier = [(_octile(start[0], start[1], goal[0], goal[1]), start_i)]
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal_i:
            path = [current]
            while path[-1] in parent:
                path.append(parent[path[-1]])
            path.reverse()
            return [(i % width, i // width) for i in path]
        cy, cx = divmod(current, width)
        cost = best[current]
        for dx, dy, step in _MOVES:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < width and 0 <= ny < height):
                continue
            neighbour = ny * width + nx
            if mask[neighbour]:
                continue
            # Diagonals may not cut across a blocked corner.
            if dx and dy and (mask[cy * width + nx] or mask[ny * width + cx]):
                continue
            total = cost + step
            if total < best.get(neighbour, float("inf")):
                best[neighbour] = total
                parent[neighbour] = current
                score = total + _octile(nx, ny, goal[0], goal[1])
                heapq.heappush(frontier, (score, neighbour))
    return None


def line_of_sight(mask, width, a, b):
    steps = max(2, int(2 * max(abs(a[0] - b[0]), abs(a[1] - b[1]))))
    for i in range(steps + 1):
        t = float(i) / steps
        cx = int(round(a[0] + (b[0] - a[0]) * t))
        cy = int(round(a[1] + (b[1] - a[1]) * t))
        if mask[cy * width + cx]:
            return False
    return True


def simplify(mask, width, cells):
    """Drop intermediate cells while a straight segment stays collision free."""
    if len(cells) <= 2:
        return list(cells)
    result = [cells[0]]
    anchor = 0
    while anchor < len(cells) - 1:
        reach = len(cells) - 1
        while reach > anchor + 1 and not line_of_sight(
                mask, width, cells[anchor], cells[reach]):
            reach -= 1
        result.append(cells[reach])
        anchor = reach
    return result
