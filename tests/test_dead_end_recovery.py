"""Recovery checks with ideal differential-drive kinematics (not Webots)."""
import importlib.util
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

path = Path(__file__).resolve().parents[1] / "controllers/ello_starter/ello_starter.py"
spec = importlib.util.spec_from_file_location("ello_under_test", path)
ello = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {"controller": types.SimpleNamespace(Robot=object, Camera=object)}):
    spec.loader.exec_module(ello)


class Wheel:
    def __init__(self):
        self.speed = self.angle = 0.0

    def setVelocity(self, speed):
        self.speed = speed

    def getValue(self):
        return self.angle


class Rig:
    def __init__(self, track=True, stalled=False, x=-.12):
        self.left, self.right = Wheel(), Wheel()
        self.x, self.y, self.yaw = x, 0.0, 0.0
        self.track, self.stalled, self.steps = track, stalled, 0
        self.ir = [types.SimpleNamespace(getValue=lambda i=i: self.sensor(i)) for i in range(7)]

    def sensor(self, i):
        side = .075 - .025 * i
        x = self.x + .13 * math.cos(self.yaw) - side * math.sin(self.yaw)
        y = self.y + .13 * math.sin(self.yaw) + side * math.cos(self.yaw)
        return 100.0 if self.track and x <= 0 and abs(y) <= .02 else 285.0

    def step(self, ms):
        self.steps += 1
        if self.steps > 1000:
            raise AssertionError("Recovery did not terminate")
        dt = ms / 1000
        if not self.stalled:
            self.left.angle += self.left.speed * dt
            self.right.angle += self.right.speed * dt
            dyaw = (self.right.speed-self.left.speed) * .10 / .34 * dt
            distance = (self.left.speed+self.right.speed) * .10 / 2 * dt
            self.x += distance * math.cos(self.yaw + dyaw / 2)
            self.y += distance * math.sin(self.yaw + dyaw / 2)
            self.yaw += dyaw
        return 0

    def recover(self, nav):
        return ello.recover_from_dead_end(self, 16, self.left, self.right,
                                          self.left, self.right, self.ir, nav)


class RecoveryTests(unittest.TestCase):
    def nav(self):
        nav = ello.MazeNavigator()
        nav.adj[(0, 0)] = {0: "VISITED", 90: None}
        nav.last_move = ((0, 0), 0)
        return nav

    def test_bare_line_end_returns_without_a_rock(self):
        nav, rig = self.nav(), Rig()
        self.assertTrue(rig.recover(nav))
        self.assertEqual(nav.heading_deg, 180)
        self.assertLess(rig.sensor(3), ello.BLACK_THRESH)
        self.assertEqual(nav.adj[(0, 0)][0], "DEAD_END")
        self.assertIsNone(nav.last_move)
        self.assertFalse(nav.blocked_spots)
        self.assertEqual((rig.left.speed, rig.right.speed), (0, 0))

    def test_transient_loss_does_not_turn_or_mark_branch(self):
        nav, rig = self.nav(), Rig(x=-.3)
        self.assertTrue(rig.recover(nav))
        self.assertEqual(nav.heading_deg, 0)
        self.assertEqual(nav.adj[(0, 0)][0], "VISITED")
        self.assertEqual(rig.steps, 1)

    def test_stalled_reverse_times_out_with_motors_stopped(self):
        nav, rig = self.nav(), Rig(stalled=True)
        self.assertFalse(rig.recover(nav))
        self.assertLess(rig.steps, 140)
        self.assertEqual((rig.left.speed, rig.right.speed), (0, 0))
        self.assertEqual(nav.adj[(0, 0)][0], "VISITED")

    def test_missing_return_track_reports_failure(self):
        nav, rig = self.nav(), Rig(track=False)
        self.assertFalse(rig.recover(nav))
        self.assertEqual((rig.left.speed, rig.right.speed), (0, 0))

    def test_angled_and_offset_dead_end_finds_return_line(self):
        for yaw in (-35, -20, 20, 35):
            for offset in (-.04, .04):
                with self.subTest(yaw=yaw, offset=offset):
                    nav, rig = self.nav(), Rig(x=.04)
                    rig.yaw = math.radians(yaw)
                    rig.y = offset
                    self.assertTrue(rig.recover(nav))
                    self.assertLess(rig.sensor(3), ello.BLACK_THRESH)
                    self.assertEqual(nav.heading_deg, 180)
                    self.assertLess(math.cos(rig.yaw), 0)

    def test_turn_stall_is_bounded(self):
        nav, rig = self.nav(), Rig()
        original_step = rig.step

        def step(ms):
            if rig.left.speed * rig.right.speed < 0:
                rig.stalled = True
            return original_step(ms)

        rig.step = step
        self.assertFalse(rig.recover(nav))
        self.assertEqual((rig.left.speed, rig.right.speed), (0, 0))

    def test_other_branch_preferred_and_no_junction_self_link(self):
        nav = self.nav()
        nav.mark_last_branch_dead_end()
        nav.heading_deg = 180
        nav.register_junction([0, 90])
        self.assertEqual(nav.adj[(0, 0)][0], "DEAD_END")
        nav.heading_deg = 0
        self.assertEqual(nav.choose_turn(True, True, False), (90, "LEFT"))


if __name__ == "__main__":
    unittest.main()
