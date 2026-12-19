"""Check the read-only planning path using a temporary source-free directory."""
from contextlib import redirect_stderr, redirect_stdout
import importlib.util
from io import StringIO
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location("planner", Path(__file__).with_name("04_final_track_sim.py"))
planner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(planner)


class PlanOnlyTests(unittest.TestCase):
    def test_plan_only(self):
        with tempfile.TemporaryDirectory() as temp, patch.object(planner, "OUT_DIR", temp), \
                patch.object(planner, "update_plans") as write, \
                patch.object(planner, "build_final_track_geometry") as simulator, \
                patch.object(sys, "argv", ["planner", "--cells", "468", "--plan-only"]), \
                redirect_stdout(StringIO()) as out:
            self.assertEqual(planner.main(), 0)
            self.assertIn("(4, 8, 6)", out.getvalue())
            self.assertIn("5.85", out.getvalue())
            self.assertFalse(list(Path(temp).iterdir()))
            write.assert_not_called()
            simulator.assert_not_called()

    def test_reject_mutating_options(self):
        options = [["--apply-plan", "1"], ["--restore-presets"], ["--interactive"], ["--build"]]
        for args in options:
            with self.subTest(args=args), patch.object(sys, "argv", ["planner", "--plan-only", *args]), \
                    redirect_stderr(StringIO()), self.assertRaises(SystemExit) as error:
                planner.main()
            self.assertEqual(error.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
