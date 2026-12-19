"""Simulated board only. No COM port, motors, Flash or on-disk trial logs."""
import contextlib
import io
import unittest
from unittest.mock import Mock, patch

import bt_auto_tuner as bt


class FixedRuns(unittest.TestCase):
    def setUp(self):
        self.car = Mock(spec=bt.BluetoothCarClient)
        self.cfg = dict(HEX="1217", GT="1", TRACK="A_NORMAL", MODE="FINAL_RACE",
                        GRID="PLAN1(468)", TURN="STOP_PIVOT", JUMP="ON(60cm)")
        self.fields = ""
        self.car.query_cfg.side_effect = lambda: (self.cfg.copy(), ["ML_PARAM " + self.fields])
        self.car.select_grid.side_effect = self.select
        self.car.set_params.side_effect = self.params
        self.car.grid_config.side_effect = self.mirror
        self.car.run_and_collect_trace.return_value = (True, "SUMMARY", {}, "finish_line", {})
        self.car.read_lines_until.return_value = ("SAVED!", [])

    def mirror(self, key):
        self.assertEqual(key, "m")
        self.cfg["TRACK"] = "B_MIRROR"
        return self.cfg.copy()

    def select(self, digits):
        if digits != "138":
            return None
        self.cfg["GRID"] = "PLAN3(138)"
        return self.cfg.copy()

    def params(self, values):
        self.fields = " ".join(f"{k.upper()}={v}" for k, v in values.items()) + " SPRINT=560 PIV=310"
        return True, "ML_SET " + self.fields

    def session(self, answers, mirror=False):
        with patch("builtins.input", side_effect=answers), patch.object(bt, "save_trial_log") as log, \
                contextlib.redirect_stdout(io.StringIO()):
            bt.hex_session(self.car, mirror)
        return log

    def test_a_repeat_no_save(self):
        log = self.session(["", "138", "", "", "q"])
        self.assertEqual(self.car.run_and_collect_trace.call_count, 2)
        self.assertEqual(log.call_count, 2)
        self.assertEqual(log.call_args.args[0], "hex1217_A")
        for call in self.car.set_params.call_args_list:
            self.assertEqual(call.args[0], dict(kp=147, kd=126, knl=97, kgz=12, base=400))
        self.car.send_cmd.assert_not_called()

    def test_b_lane_explicit_save(self):
        log = self.session(["138", "a", "", "a", "q"], True)
        self.assertEqual(log.call_args.args[0], "hex1217_B")
        self.car.run_and_collect_trace.assert_called_once_with()
        self.car.set_params.assert_called_once_with(dict(kp=210, kd=80, knl=27, kgz=56, base=386))
        self.car.send_cmd.assert_called_once_with("a")

    def test_stale_or_bad_selection(self):
        self.session(["138", "111", "", "q"])
        self.car.run_and_collect_trace.assert_not_called()
        self.cfg["HEX"] = "1216"
        self.session([])
        self.car.set_params.assert_not_called()
        self.car.send_cmd.assert_not_called()

    def test_bad_parameters(self):
        self.car.set_params.side_effect = lambda _: (True, "ML_SET KP=147")
        self.session(["138", "", "q"])
        self.car.run_and_collect_trace.assert_not_called()

    def test_lane_changed_after_selection(self):
        self.car.select_grid.side_effect = lambda _: dict(self.cfg, GRID="PLAN3(138)")
        self.session(["138", "", "q"])
        self.car.run_and_collect_trace.assert_not_called()

    def test_no_stale_save(self):
        self.car.query_cfg.side_effect = lambda: (self.cfg.copy(), ["ML_PARAM KP=147"])
        self.session(["138", "", "a", "q"])
        self.car.send_cmd.assert_not_called()


if __name__ == "__main__":
    unittest.main()
