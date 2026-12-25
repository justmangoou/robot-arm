"""Which board reads the master's pots: ESP32-C3 + 2 ADS1115, or the 30-pin ESP32's own ADC."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as P

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from armapp import master_board as mb  # noqa: E402
from armapp import master_filter as mf  # noqa: E402
from armapp import pot_test as pt  # noqa: E402
from armapp.joint_watch import END, OK, JointWatch  # noqa: E402

AMT = P(device="COM3", vid=None)
C3 = P(device="COM4", vid=0x303A)
CP = P(device="COM7", vid=0x10C4)


def watch_state(volt):
    w = JointWatch()
    for i in range(60):
        w.feed(round(volt / 3.3 * 26400), i * 0.02)
    w.update(1.2, True)
    return w.state


class BoardTest(unittest.TestCase):
    def tearDown(self):
        mb.use_port("COM4", [C3])

    def test_find_port(self):
        self.assertEqual(mb.find_port([AMT, C3]), "COM4")
        self.assertEqual(mb.find_port([AMT, C3, CP]), "COM7")   # only plugged in for pot tests
        self.assertEqual(mb.find_port([AMT]), "")               # COM3 is Intel AMT, never a board

    def test_labels_follow_board(self):
        mb.use_port("COM7", [C3, CP])
        self.assertEqual(mf.ADS_INPUTS[:6], ["G36", "G39", "G34", "G35", "G32", "G33"])
        mb.use_port("COM4", [C3, CP])
        self.assertEqual(mf.ADS_INPUTS[0], "0x48 A3")

    def test_esp32_adc_floor_is_end_of_travel(self):
        # the ESP32 ADC cannot read below ~0.14 V: a wiper on GND shows that, not 0
        self.assertEqual(watch_state(0.142), OK)
        mb.use_port("COM7", [CP])
        self.assertEqual(watch_state(0.142), END)
        self.assertEqual(watch_state(3.15), END)
        self.assertEqual(watch_state(1.6), OK)
        self.assertTrue(pt.still_report([1136] * 100, "x")[0])


if __name__ == "__main__":
    unittest.main()
