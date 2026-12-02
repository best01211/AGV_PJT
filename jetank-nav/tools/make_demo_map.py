"""Generates the 5 m x 5 m demo map used by scenarios/demo.json and the tests."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from jetank.gridmap import GridMap  # noqa: E402


def build_demo_map():
    grid = GridMap(100, 100, 0.05)
    grid.fill_rect(0.0, 0.0, 4.99, 0.09)
    grid.fill_rect(0.0, 4.9, 4.99, 4.99)
    grid.fill_rect(0.0, 0.0, 0.09, 4.99)
    grid.fill_rect(4.9, 0.0, 4.99, 4.99)
    grid.fill_rect(2.45, 0.0, 2.54, 3.0)   # Dividing wall, open above y = 3.
    grid.fill_rect(3.6, 3.2, 4.99, 3.29)   # Partial wall in the right room.
    grid.fill_rect(0.9, 1.8, 1.6, 2.6)     # Box in the left room.
    grid.fill_rect(3.4, 1.0, 4.0, 1.6)     # Box in the right room.
    return grid


if __name__ == "__main__":
    folder = os.path.join(ROOT, "maps", "demo")
    os.makedirs(folder, exist_ok=True)
    build_demo_map().save(os.path.join(folder, "map.json"))
    print("wrote", folder)
