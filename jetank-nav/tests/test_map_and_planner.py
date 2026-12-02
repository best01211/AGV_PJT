import os
import tempfile
import unittest

from jetank.gridmap import GridMap
from jetank.planner import astar, line_of_sight, simplify
from jetank.pngio import read_png_gray

try:
    from PIL import Image
except ImportError:
    Image = None


class GridMapTest(unittest.TestCase):
    def test_save_and_load_keeps_cells_and_orientation(self):
        grid = GridMap(20, 10, 0.05, origin=(1.0, 2.0))
        grid.fill_rect(1.0, 2.0, 1.2, 2.1)  # Bottom-left corner of the map.
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "map.json")
            grid.save(path)
            loaded = GridMap.load(path)
        self.assertEqual(loaded.cells, grid.cells)
        self.assertEqual(loaded.origin, (1.0, 2.0))
        self.assertTrue(loaded.occupied_at(1.01, 2.01))
        self.assertFalse(loaded.occupied_at(1.9, 2.4))

    def test_outside_the_map_counts_as_occupied(self):
        self.assertTrue(GridMap(10, 10, 0.1).occupied_at(-0.1, 0.5))

    def test_inflation_grows_obstacles(self):
        grid = GridMap(21, 21, 0.1)
        grid.fill_rect(1.0, 1.0, 1.0, 1.0)
        mask = grid.inflate(0.2)
        self.assertTrue(mask[grid.index(12, 10)])
        self.assertFalse(mask[grid.index(13, 10)])

    @unittest.skipIf(Image is None, "Pillow is not installed")
    def test_reads_png_from_an_image_editor(self):
        # Maps get hand-corrected, so the decoder must handle real encoder output.
        width, height = 64, 48
        values = bytes((x * y) % 256 for y in range(height) for x in range(width))
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "edited.png")
            for mode in ("L", "RGB", "RGBA"):
                Image.frombytes("L", (width, height), values).convert(mode).save(path)
                self.assertEqual(read_png_gray(path), (width, height, values), mode)

    @unittest.skipIf(Image is None, "Pillow is not installed")
    def test_palette_png_gets_a_clear_error(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "palette.png")
            Image.new("P", (4, 4)).save(path)
            with self.assertRaisesRegex(ValueError, "no palette"):
                read_png_gray(path)


class PlannerTest(unittest.TestCase):
    def setUp(self):
        self.mask = bytearray(100)
        for y in range(8):
            self.mask[y * 10 + 5] = 1  # Wall at x = 5 with a gap at the top.

    def test_routes_around_a_wall(self):
        path = astar(self.mask, 10, 10, (0, 0), (9, 0))
        self.assertEqual((path[0], path[-1]), ((0, 0), (9, 0)))
        self.assertTrue(all(not self.mask[y * 10 + x] for x, y in path))
        self.assertGreaterEqual(max(y for _, y in path), 8)

    def test_unreachable_goal_returns_none(self):
        for y in range(10):
            self.mask[y * 10 + 5] = 1
        self.assertIsNone(astar(self.mask, 10, 10, (0, 0), (9, 0)))

    def test_no_diagonal_through_a_blocked_corner(self):
        mask = bytearray(4)
        mask[1] = 1
        path = astar(mask, 2, 2, (0, 0), (1, 1))
        self.assertEqual(path, [(0, 0), (0, 1), (1, 1)])

    def test_simplify_keeps_segments_collision_free(self):
        path = simplify(self.mask, 10, astar(self.mask, 10, 10, (0, 0), (9, 0)))
        self.assertLess(len(path), 8)
        for a, b in zip(path, path[1:]):
            self.assertTrue(line_of_sight(self.mask, 10, a, b))


if __name__ == "__main__":
    unittest.main()
