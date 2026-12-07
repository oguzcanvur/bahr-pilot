import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from heading import HeadingController, wrap180  # noqa: E402
from mixer import Ramp  # noqa: E402
from navigator import EARTH_R, Navigator, bearing_distance  # noqa: E402

DT = 0.02
LAT0, LON0 = 39.0, 32.0  # benzetim icin rastgele bir nokta


def offset(lat, lon, north_m, east_m):
    return (lat + math.degrees(north_m / EARTH_R),
            lon + math.degrees(east_m / (EARTH_R * math.cos(math.radians(lat)))))


class Boat:
    """Yon dinamigi + ileri hiz; istenirse sabit akinti (m/s) ve yanlis yon duzeltmesi."""

    def __init__(self, heading=0.0, max_speed=1.5, current=(0.0, 0.0), heading_error=0.0):
        self.lat, self.lon = LAT0, LON0
        self.heading, self.rate, self.speed = heading, 0.0, 0.0
        self.max_speed, self.current, self.heading_error = max_speed, current, heading_error

    def step(self, thr, turn):
        self.rate += (60.0 * turn - self.rate) / 0.8 * DT
        self.heading = (self.heading + self.rate * DT) % 360.0
        self.speed += (self.max_speed * thr - self.speed) / 2.0 * DT
        h = math.radians(self.heading)
        n = (self.speed * math.cos(h) + self.current[0]) * DT
        e = (self.speed * math.sin(h) + self.current[1]) * DT
        self.lat, self.lon = offset(self.lat, self.lon, n, e)

    def sensors(self):
        return (self.lat, self.lon), (self.heading + self.heading_error) % 360.0, self.rate


def go(boat, target, seconds, cruise=0.5, nav=None):
    nav = nav or Navigator()
    hc, rl, rr = HeadingController(), Ramp(1.5, 0.3), Ramp(1.5, 0.3)
    err = nav.start("t1", *target, (boat.lat, boat.lon), cruise)
    t = 0.0
    while t < seconds and nav.active:
        pos, hdg, rate = boat.sensors()
        thr, turn = nav.step(pos, hdg, rate, DT, hc)
        # boat_control'deki gibi: karistir + rampa, sonra tekneye geri ortalama/farki ver
        left, right = rl.step(max(-1, min(1, thr + turn)), DT, t), rr.step(max(-1, min(1, thr - turn)), DT, t)
        boat.step((left + right) / 2, (left - right) / 2)
        t += DT
    return nav, err, t


class NavigatorTest(unittest.TestCase):
    def test_bearing_distance(self):
        lat, lon = offset(LAT0, LON0, 100, 0)
        b, d = bearing_distance(LAT0, LON0, lat, lon)
        self.assertAlmostEqual(b, 0.0, delta=0.1)
        self.assertAlmostEqual(d, 100.0, delta=0.5)
        lat, lon = offset(LAT0, LON0, 0, -50)
        b, d = bearing_distance(LAT0, LON0, lat, lon)
        self.assertAlmostEqual(b, 270.0, delta=0.1)
        self.assertAlmostEqual(d, 50.0, delta=0.5)

    def test_reaches_target_behind_and_stops(self):
        boat = Boat(heading=0.0)
        target = offset(LAT0, LON0, -60, 30)  # arkada-sagda, 67 m
        nav, err, t = go(boat, target, 180)
        self.assertEqual(err, "")
        self.assertEqual(nav.state, "vardı")
        _, d = bearing_distance(boat.lat, boat.lon, *target)
        self.assertLess(d, 3.0)

    def test_reaches_target_with_cross_current(self):
        boat = Boat(current=(0.0, 0.3))  # 0.3 m/s yan akinti
        target = offset(LAT0, LON0, 80, 0)
        nav, _, _ = go(boat, target, 240)
        self.assertEqual(nav.state, "vardı")

    def test_rejects_far_target(self):
        nav, err, _ = go(Boat(), offset(LAT0, LON0, 500, 0), 1)
        self.assertTrue(err.startswith("reddedildi"))
        self.assertFalse(nav.active)

    def test_wrong_heading_offset_is_caught(self):
        boat = Boat(heading_error=180.0)  # anten duzeltmesi ters
        nav, _, t = go(boat, offset(LAT0, LON0, 80, 0), 120)
        self.assertTrue(nav.state.startswith("iptal: hedeften uzaklaşıyor"), nav.state)
        self.assertLess(t, 60)

    def test_missing_gnss_pauses_without_thrust(self):
        nav, hc = Navigator(), HeadingController()
        nav.start("t", *offset(LAT0, LON0, 50, 0), (LAT0, LON0), 0.5)
        thr, turn = nav.step(None, 0.0, 0.0, DT, hc)
        self.assertEqual((thr, turn), (0.0, 0.0))
        self.assertTrue(nav.active)
        self.assertIn("GNSS", nav.state)


if __name__ == "__main__":
    unittest.main()
