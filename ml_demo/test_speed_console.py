"""Mode 5 uses a simulated board. Never opens a serial port or writes a race log."""
import contextlib
import io
import unittest
from unittest.mock import Mock, patch

import bt_auto_tuner as bt


class FinishConsole(unittest.TestCase):
    def setUp(self):
        self.car = Mock(spec=bt.BluetoothCarClient)
        self.cfg = dict(HEX="1217", GT="1", TRACK="A_NORMAL", MODE="FINAL_RACE",
                        GRID="PLAN1(468)", TURN="STOP_PIVOT", JUMP="ON(60cm)",
                        FAST="OFF", SPD="1218", VEL="1", RST_FAST="OFF")
        self.fields = ""
        self.log = []
        self.reason = "finish_line"
        self.car.query_cfg.side_effect = lambda: (self.cfg.copy(), ["ML_PARAM " + self.fields])
        self.car.select_grid.side_effect = self.select
        self.car.set_params.side_effect = self.params
        self.car.grid_config.side_effect = self.configure
        self.car.run_and_collect_trace.side_effect = self.run_car
        self.car.read_lines_until.return_value = ("SAVED!", [])

    def select(self, digits):
        key = "".join(sorted(digits))
        if key not in ("468", "138", "248", "349"):
            return None
        self.cfg["GRID"] = f"PLAN{('468','248','138','349').index(key)+1}({key})"
        return self.cfg.copy()

    def params(self, values):
        self.fields = " ".join(f"{k.upper()}={v}" for k, v in values.items()) + " SPRINT=560 PIV=310"
        return True, "ML_SET " + self.fields

    def configure(self, key):
        if key == "m":
            self.cfg["TRACK"] = "B_MIRROR"
        else:
            self.cfg["FAST"] = {"!F0\n": "OFF", "!F1\n": "END", "!F2\n": "FULL"}[key]
        return self.cfg.copy()

    def run_car(self):
        self.log.append(self.cfg.get("FAST", "OFF"))
        return True, "SUMMARY", {}, self.reason, {"go_ack": "GO FAST=" + self.log[-1]}

    def session(self, answers, mirror=False):
        with patch("builtins.input", side_effect=answers), patch.object(bt, "save_trial_log"), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            bt.hex_session(self.car, mirror, finish=True)
        return out.getvalue()

    def test_no_implicit_start_or_save(self):
        self.session(["end", "138", "a", "fast", "a", "q"])
        self.assertFalse(self.log)
        self.car.send_cmd.assert_not_called()
        self.assertEqual(self.cfg["FAST"], "OFF")

    def test_end_full_rollback_and_invalidated_test(self):
        self.session(["138", "", "end", "a", "", "fast", "a", "", "off", "a", "", "a", "q"])
        self.assertEqual(self.log, ["OFF", "END", "FULL", "OFF"])
        self.car.send_cmd.assert_called_once_with("a")
        for call in self.car.set_params.call_args_list:
            self.assertEqual(call.args[0], dict(kp=147, kd=126, knl=97, kgz=12, base=400))

    def test_b_logged_params_and_save(self):
        self.session(["138", "end", "", "248", "a", "", "934", "fast", "", "a", "q"], True)
        self.assertEqual(self.log, ["END", "END", "FULL"])
        self.assertEqual([x.args[0] for x in self.car.set_params.call_args_list], [
            dict(kp=232, kd=42, knl=56, kgz=11, base=371),
            dict(kp=240, kd=33, knl=66, kgz=6, base=360),
            dict(kp=240, kd=22, knl=46, kgz=10, base=360)])
        self.car.send_cmd.assert_called_once_with("a")

    def test_unverified_ticket_warns(self):
        self.assertIn("暂无本组合", self.session(["468", "q"], True))
        self.assertEqual(bt.finish_params(True, "468"), (bt.FINISH_B["138"], False))
        self.assertFalse(bt.finish_params(False, "248")[1])

    def test_old_board(self):
        for k in ("SPD", "FAST", "VEL"):
            self.cfg.pop(k)
        self.assertIn("旧固件", self.session(["138", "fast", "", "q"]))
        self.car.grid_config.assert_not_called()
        self.assertEqual(self.log, ["OFF"])

    def test_unconfirmed_change_stops_start(self):
        self.car.grid_config.side_effect = lambda key: None
        self.session(["138", "fast", "", "a", "q"])
        self.car.run_and_collect_trace.assert_not_called()
        self.car.send_cmd.assert_not_called()

    def test_speed_changed_outside_console(self):
        self.car.run_and_collect_trace.side_effect = lambda: (True, "SUMMARY", {}, "finish_line", {"go_ack": "GO FAST=OFF"})
        self.session(["138", "end", "", "a", "q"])
        self.car.send_cmd.assert_not_called()

    def test_unfinished_fast_run_not_saved(self):
        self.reason = "no_line"
        self.session(["138", "fast", "", "a", "q"])
        self.car.send_cmd.assert_not_called()

    def test_stale_fast_or_disabled_velocity(self):
        self.cfg.update(FAST="FULL", VEL="0")
        self.session(["138", "", "a", "q"])
        self.assertEqual(self.cfg["FAST"], "OFF")
        self.car.run_and_collect_trace.assert_not_called()
        self.car.send_cmd.assert_not_called()

    def test_training_cannot_inherit_fast(self):
        self.cfg.update(FAST="END", raw="CFG")
        with contextlib.redirect_stdout(io.StringIO()):
            bt.BluetoothCarClient.sync_scene_config(self.car, "final_A")
            self.assertEqual(self.cfg["FAST"], "OFF")
            self.cfg.update(FAST="FULL")
            self.car.grid_config.side_effect = lambda _: None
            self.assertIs(bt.BluetoothCarClient.sync_scene_config(self.car, "final_A"), False)

    def test_wrong_sprint_refuses_start(self):
        self.car.set_params.side_effect = lambda p: (True, self.params(p)[1].replace("560", "600"))
        self.session(["138", "fast", "", "q"])
        self.car.run_and_collect_trace.assert_not_called()


if __name__ == "__main__":
    unittest.main()
