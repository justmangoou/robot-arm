"""Gamepad sources: Xbox (XInput) first, PS4 (DualShock 4, HID) when no Xbox pad is there.
Run:  python -m unittest discover -s tools/tests"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from armapp import gamepad as gp  # noqa: E402


def usb(lx=0x80, ly=0x80, rx=0x80, ry=0x80, b5=0x08, b6=0, l2=0, r2=0):
    return bytes([1, lx, ly, rx, ry, b5, b6, 0xC4, l2, r2]) + bytes(54)


class FakePad:
    def __init__(self, name):
        self.name, self.raw = name, None

    def poll(self):
        return self.raw


class DecodeDs4(unittest.TestCase):
    def names(self, **kw):
        bits = gp.decode_ds4(usb(**kw)).buttons
        return {n for n, b in gp.BUTTONS.items() if bits & b}

    def test_rest_report_is_centred(self):
        r = gp.decode_ds4(usb())
        self.assertEqual((r.buttons, r.lx, r.ly, r.rx, r.ry, r.lt, r.rt), (0, 0, 0, 0, 0, 0, 0))

    def test_stick_up_is_positive_and_full(self):
        self.assertEqual(gp.decode_ds4(usb(ly=0)).ly, 1.0)
        self.assertEqual(gp.decode_ds4(usb(ly=255)).ly, -1.0)
        self.assertEqual(gp.decode_ds4(usb(rx=255)).rx, 1.0)

    def test_buttons_by_position(self):
        for b5, want in ((0x28, "a"), (0x48, "b"), (0x18, "x"), (0x88, "y")):
            self.assertEqual(self.names(b5=b5), {want})
        for b6, want in ((1, "lb"), (2, "rb"), (0x10, "back"), (0x20, "start"), (0x40, "ls"), (0x80, "rs")):
            self.assertEqual(self.names(b6=b6), {want})

    def test_dpad_hat(self):
        want = [{"up"}, {"up", "right"}, {"right"}, {"right", "down"}, {"down"}, {"down", "left"}, {"left"},
                {"left", "up"}, set()]
        self.assertEqual([self.names(b5=h) for h in range(9)], want)

    def test_triggers(self):
        r = gp.decode_ds4(usb(l2=255, r2=128))
        self.assertEqual((r.lt, r.rt), (255, 128))

    def test_bluetooth_full_report(self):
        r = gp.decode_ds4(bytes([0x11, 0xC0, 0]) + usb(ly=0, b5=0x28)[1:] + bytes(14))
        self.assertEqual((r.ly, r.buttons), (1.0, gp.BUTTONS["a"]))

    def test_other_reports_ignored(self):
        self.assertIsNone(gp.decode_ds4(bytes([0x05]) + bytes(63)))
        self.assertIsNone(gp.decode_ds4(bytes([0x01, 0x80])))


class Choose(unittest.TestCase):
    def setUp(self):
        self.t = 100.0
        self.xbox, self.ps4 = FakePad("Xbox"), FakePad("PS4")
        self.pad = gp.Gamepad([self.xbox, self.ps4], clock=lambda: self.t)

    def read(self, dt=0.02):
        self.t += dt
        return self.pad.read()

    def test_ps4_used_when_no_xbox(self):
        self.ps4.raw = gp.Raw()
        st = self.read()
        self.assertEqual((st.connected, st.name), (True, "PS4"))

    def test_xbox_wins_when_both(self):
        self.ps4.raw = self.xbox.raw = gp.Raw()
        self.assertEqual(self.read().name, "Xbox")

    def test_xbox_plugged_later_takes_over(self):
        self.ps4.raw = gp.Raw()
        self.read()
        self.xbox.raw = gp.Raw()
        self.assertEqual(self.read(1.1).name, "Xbox")

    def test_unplug_reports_disconnected_before_other_pad(self):
        self.ps4.raw = self.xbox.raw = gp.Raw()
        self.read()
        self.xbox.raw = None
        self.assertFalse(self.read(1.1).connected)  # so the app stops the arm / suction
        self.assertEqual(self.read(1.1).name, "PS4")

    def test_button_held_while_plugging_in_does_not_fire(self):
        self.ps4.raw = gp.Raw(buttons=gp.BUTTONS["a"])
        self.assertEqual(self.read().pressed, set())

    def test_button_fires_once(self):
        self.ps4.raw = gp.Raw()
        self.read()
        self.ps4.raw = gp.Raw(buttons=gp.BUTTONS["a"])
        self.assertEqual(self.read().pressed, {"a"})
        self.assertEqual(self.read().pressed, set())


class Stale(unittest.TestCase):
    def test_silent_ps4_pad_counts_as_gone(self):
        t = [10.0]
        p = gp.Ds4Pad(clock=lambda: t[0], start=False)
        p.on_report(usb(ly=0))
        self.assertEqual(p.poll().ly, 1.0)
        t[0] += 1.0
        self.assertIsNone(p.poll())


if __name__ == "__main__":
    unittest.main()
