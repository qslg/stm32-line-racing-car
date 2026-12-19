"""Black-box grid console tests. No Bluetooth hardware required."""
import contextlib
import io
import sys
import types
import unittest
from unittest.mock import patch
import bt_auto_tuner as bt


class FakeSerial:
    def __init__(self):
        self.commands = []
        self.lines = []
        self.capable = True
        self.lane = 0
        self.plan = 1
        self.wrong_ack = False
        self.drop_selection = False

    def reset_input_buffer(self):
        self.lines.clear()

    def flush(self):
        pass

    def read(self, size):
        return (self.lines.pop(0) + "\r\n").encode()

    def write(self, data):
        cmd = data.decode()
        self.commands.append(cmd)
        if cmd.startswith("!X"):
            entry = "START_EXIT_BOX" if self.wrong_ack else "GRID_APPROACH"
            self.lines = ["GO PWM=400 NEXT=" + entry, ">> STOP grid_done [DONE]"]
            return
        if cmd == "!R\n":
            self.lines = ["#SUM,30000,1500,700,0,0,0,0,0,0,7680,53,53,grid_done"]
            return
        if cmd == "s":
            return
        if cmd == "m":
            self.lane ^= 1
        elif cmd == "!N138\n":
            self.plan = 3
        elif cmd == "!Q\n":
            if self.drop_selection:
                self.plan = 1
        else:
            raise AssertionError(cmd)
        lane = ("A_NORMAL", "B_MIRROR")[self.lane]
        grid = "PLAN3(138)" if self.plan == 3 else "PLAN1(468)"
        self.lines = [f"CFG TRACK={lane} GRID={grid} MODE=FINAL_RACE TURN=STOP_PIVOT GT={int(self.capable)} "
                      "GRID_MM=325 PASS_MM=45"]


class GridConsoleTest(unittest.TestCase):
    def setUp(self):
        self.car = bt.BluetoothCarClient.__new__(bt.BluetoothCarClient)
        self.car.ser = self.ser = FakeSerial()

    def session(self, answers, mirror=False):
        keyboard = types.SimpleNamespace(kbhit=lambda: False)
        with patch.dict(sys.modules, msvcrt=keyboard), patch("builtins.input",side_effect=answers), \
                patch.object(bt.time, "sleep"), patch.object(bt, "save_trial_log") as log, \
                contextlib.redirect_stdout(io.StringIO()):
            bt.grid_session(self.car, mirror)
        self.assertNotIn("g", self.ser.commands)
        self.assertNotIn("a", self.ser.commands)
        return log

    def test_repeat_and_change_distance(self):
        log = self.session(["", "138", "", "d110", "", "q"], True)
        self.assertEqual([c for c in self.ser.commands if c.startswith("!X")],
                         ["!X1381100\n", "!X1381110\n"])
        self.assertEqual(log.call_count, 2)
        self.assertEqual(log.call_args.args[2]["grid_mm"], "325")
        self.assertEqual(log.call_args.args[2]["pass_mm"], "45")
        self.assertEqual(log.call_args.args[2]["push_mm"], 110)
        self.assertEqual(log.call_args.args[4], "grid_done")

    def test_selection_without_launch(self):
        self.session(["138", "q"])
        self.assertEqual(self.ser.commands, ["!Q\n", "!N138\n"])

    def test_bad_input_and_stale_plan(self):
        self.ser.drop_selection = True
        self.session(["138", "111", "", "138", "", "q"])
        self.assertFalse(any(c.startswith("!X") for c in self.ser.commands))

    def test_old_firmware(self):
        self.ser.capable = False
        self.session([])
        self.assertEqual(self.ser.commands, ["!Q\n"])

    def test_wrong_ack(self):
        self.ser.wrong_ack = True
        log = self.session(["138", "d090", "", "q"])
        self.assertEqual(self.ser.commands[-2:], ["!X1380090\n", "s"])
        log.assert_not_called()


if __name__ == "__main__":
    unittest.main(verbosity=2)
