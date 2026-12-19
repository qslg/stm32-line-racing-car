"""Run with python -X utf8 ml_demo/test_grid_routes.py. No live source edits."""
import importlib.util
import itertools
from pathlib import Path
import re
import subprocess
import tempfile
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("grid", HERE / "04_final_track_sim.py")
grid = importlib.util.module_from_spec(spec)
spec.loader.exec_module(grid)
SOURCE = HERE.parent / "CODE8_FINAL/App/final_course.c"
# Independent photo reference: centres in units of half the diamond's diagonal.
CENTRES = [(1, 0), (2, 1), (3, 2), (2, -1), (3, 0), (4, 1), (3, -2), (4, -1), (5, 0)]


def boundary(cid, mirror):
    x, y = CENTRES[cid - 1]
    y *= mirror
    points = [(x-1, y), (x, y+1), (x+1, y), (x, y-1), (x-1, y)]
    return {frozenset(pair) for pair in zip(points, points[1:])}


class GridTest(unittest.TestCase):
    def verify_actions(self, snippet, result):
        items = re.findall(r"G_TURN\((-?\d+)|G_(STEP_SLOW|STEP_PASS)", snippet)
        self.assertEqual(len(items), result["steps"] + result["turns"] + 2)
        for i, (_, step) in enumerate(items):
            if step:
                self.assertEqual(step, "STEP_SLOW" if items[i+1][0] else "STEP_PASS")
        for mirror in (1, -1):
            coords = [(0, 0)]
            angle = 0
            for i, (turn, _) in enumerate(items):
                if turn:
                    self.assertEqual(abs(int(turn)), 450 if i in (0, len(items)-1) else 900)
                    angle = (angle + int(turn) * mirror) % 3600
                else:
                    dx, dy = {450:(1,-1), 1350:(-1,-1), 2250:(-1,1), 3150:(1,1)}[angle]
                    x, y = coords[-1]
                    coords.append((x+dx, y+dy))
            self.assertEqual(angle, 0)
            self.assertEqual(coords[-1], (6, 0))
            self.assertEqual(coords, [(r+c, (r-c)*mirror) for r,c in result["path_nodes"]])
            for x, y in coords:
                self.assertTrue(0 <= x+y <= 6 and 0 <= x-y <= 6)
            edges = [frozenset(pair) for pair in zip(coords, coords[1:])]
            pending = {cid:boundary(cid,mirror) for cid in result["target_cells"]}
            order = []
            while edges:
                if any(edges[0] in b for b in pending.values()):
                    match = [k for k,b in pending.items() if set(edges[:4]) == b]
                    self.assertEqual(len(match), 1)
                    order.append(match[0])
                    del pending[match[0]]
                    edges = edges[4:]
                else:
                    edges = edges[1:]
            self.assertFalse(pending)
            self.assertEqual(tuple(order), result["cell_order"])

    def test_all_84(self):
        counts = {18:0, 20:0}
        for cells in itertools.combinations(range(1, 10), 3):
            with self.subTest(cells=cells):
                res = grid.solve_grid_shortest_route(cells)
                self.assertAlmostEqual(res["length_m"], 0.325 * res["steps"])
                self.verify_actions(grid.export_grid_plan_c_snippet(res["path_nodes"]), res)
                counts[res["steps"]] += 1
        self.assertEqual(counts, {18:77, 20:7})

    def test_measured_grid(self):
        cfg = (SOURCE.parent / "control_config.h").read_text(encoding="utf8")
        for key, metres in [("GRID_PITCH_MM", grid.GRID_PITCH_M),
                            ("GRID_LINE_WIDTH_MM", grid.GRID_LINE_WIDTH_M)]:
            mm = int(re.search(r"#define\s+"+key+r"\s+(\d+)", cfg)[1])
            self.assertAlmostEqual(mm / 1000, metres)
        self.assertAlmostEqual(3 * grid.GRID_PITCH_M + grid.GRID_LINE_WIDTH_M, .995)
        geom = grid.build_final_track_geometry(grid.solve_grid_shortest_route()["path_nodes"])
        self.assertEqual(len(geom["grid_segments"]), 24)
        for seg in geom["grid_segments"]:
            self.assertAlmostEqual(grid.polyline_length(seg), .325)
        self.assertAlmostEqual(grid.polyline_length(geom["grid_path_xy"]), 5.85)
        self.assertEqual(geom["grid_path_xy"][0], geom["lead_to_grid"][-1])
        self.assertEqual(geom["grid_path_xy"][-1], geom["u_interference_main"][0])

    def test_presets(self):
        src = SOURCE.read_text(encoding="utf8")
        for i,(key,order,turns) in enumerate([("468","486",13), ("248","428",13),
                                             ("138","138",12), ("349","439",12)], 1):
            res = grid.solve_grid_shortest_route(grid.parse_cells(key))
            self.assertEqual(res["cell_order"], tuple(map(int, order)))
            self.assertEqual((res["steps"], res["turns"]), (18,turns))
            self.assertIn(f'"PLAN{i}({key})"', src)
            self.assertEqual(src, grid.render_plan(src, i, res))
            block = src.split(f"GRID_PLAN_{i}_BEGIN")[1].split(f"GRID_PLAN_{i}_END")[0]
            self.verify_actions(block, res)

    def test_input_and_guards(self):
        for val in ("449", "120", "1342", "4x68", "", "0123"):
            with self.assertRaises(ValueError):
                grid.parse_cells(val)
        self.assertEqual(grid.parse_cells("4，6，8"), (4,6,8))
        self.assertEqual(grid.solve_grid_shortest_route((4,6,8),fixed_order=True)["cell_order"], (4,6,8))
        with self.assertRaises(ValueError):
            grid.solve_grid_shortest_route((9,1,5),fixed_order=True)
        with self.assertRaises(ValueError):
            grid.export_grid_plan_c_snippet([(0,0),(1,0),(0,0),(1,0),(2,0),(3,0),(3,1),(3,2),(3,3)])
        # Previous solver after transposing only: visits 4 before closing 8.
        path = [(0,0)]
        for ch in "CCRRCrccrCRRRcrCCR":
            dr,dc = grid.DIRS["RCrc".index(ch)]
            path.append((path[-1][0]+dr, path[-1][1]+dc))
        with self.assertRaises(ValueError):
            grid._verify_sequential_route(path,(8,4,6))

    def test_custom_and_rollback(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"App").mkdir()
            (root/"Objects_SPD1218").mkdir()
            p = root/"App/final_course.c"
            p.write_bytes(SOURCE.read_bytes())
            res = grid.apply_grid_plan_to_firmware(3, (3,2,1), p)
            self.assertEqual(grid.ticket(res), "123")
            self.assertIn('"PLAN3(123)"',p.read_text(encoding="utf8"))
            saved = p.read_bytes()
            out = root/"Objects_SPD1218/LineCar_CODE8_FINAL.hex"
            out.write_bytes(b"previous")
            def fail(*args, **kwargs):
                out.write_bytes(b"partial")
                raise subprocess.CalledProcessError(1, "build.bat")
            with patch.object(grid.subprocess,"run",fail), self.assertRaises(subprocess.CalledProcessError):
                grid.update_plans(p, {1:res}, build=True)
            self.assertEqual(out.read_bytes(), b"previous")
            self.assertEqual(p.read_bytes(), saved)
            grid.update_plans(p, {i:grid.solve_grid_shortest_route(t)
                                  for i,t in enumerate(grid.PRESETS, 1)})
            self.assertEqual(p.read_bytes(), SOURCE.read_bytes())


if __name__ == "__main__":
    unittest.main(verbosity=2)
