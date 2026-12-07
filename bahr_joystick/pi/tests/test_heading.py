import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from heading import HeadingController, wrap180  # noqa: E402

DT = 0.02  # boat_control dongusu 50 Hz


class Boat:
    """Basit yon dinamigi: donus komutu u (-1..1) -> donus hizi, birinci derece gecikmeli."""

    def __init__(self, gain=60.0, tau=0.8, sign=1.0):
        self.gain, self.tau, self.sign = gain, tau, sign  # sign=-1: IMU ters monte
        self.yaw = self.rate = 0.0

    def step(self, u, disturbance=0.0):
        self.rate += (self.gain * u + disturbance - self.rate) / self.tau * DT
        self.yaw = wrap180(self.yaw + self.rate * DT)

    def measured(self):
        return self.sign * self.yaw, self.sign * self.rate


def run(ctl, boat, seconds, turn_in=0.0, disturbance=0.0):
    for _ in range(int(seconds / DT)):
        yaw, rate = boat.measured()
        u, _ = ctl.step(turn_in, yaw, rate, DT)
        boat.step(u, disturbance)


class HeadingTest(unittest.TestCase):
    def test_wrap(self):
        self.assertEqual(wrap180(190), -170)
        self.assertEqual(wrap180(-190), 170)

    def test_holds_heading_against_constant_disturbance(self):
        ctl, boat = HeadingController(), Boat()
        run(ctl, boat, 1.0)
        self.assertAlmostEqual(ctl.target, 0.0)
        run(ctl, boat, 20.0, disturbance=15.0)  # akinti/ruzgar teknenin yonunu 15 deg/s itiyor
        self.assertLess(abs(wrap180(boat.yaw - ctl.target)), 2.0)
        self.assertEqual(ctl.fault, "")

    def test_stick_gives_rate_and_release_locks_new_heading(self):
        ctl, boat = HeadingController(), Boat()
        run(ctl, boat, 3.0, turn_in=1.0)  # tam saga: ~30 deg/s
        self.assertAlmostEqual(boat.rate, 30.0, delta=4.0)
        run(ctl, boat, 4.0)  # birak
        locked = ctl.target
        self.assertIsNotNone(locked)
        self.assertGreater(locked, 60.0)
        run(ctl, boat, 6.0)
        self.assertLess(abs(wrap180(boat.yaw - locked)), 2.0)
        self.assertLess(abs(boat.rate), 1.0)

    def test_wrong_sign_imu_faults_and_stops(self):
        ctl, boat = HeadingController(), Boat(sign=-1.0)
        run(ctl, boat, 1.0)
        run(ctl, boat, 15.0, disturbance=10.0)
        self.assertNotEqual(ctl.fault, "")
        u, _ = ctl.step(0.0, *boat.measured(), DT)
        self.assertEqual(u, 0.0)

    def test_reset_clears_fault(self):
        ctl = HeadingController()
        ctl.fault = "x"
        ctl.reset()
        self.assertEqual((ctl.fault, ctl.target, ctl.integ), ("", None, 0.0))


if __name__ == "__main__":
    unittest.main()
