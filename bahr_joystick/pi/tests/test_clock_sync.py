import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from clock_sync import ClockSync  # noqa: E402

T = 1793878307.4  # 2026-11-05 (sahadan okunan GNSS zamani)


def fix(t=T, age=0.1, typ="SINGLE", link=True):
    return {"link": link, "pos": {"type": typ, "gps_unix": t, "age": age}}


class ClockSyncTest(unittest.TestCase):
    def make(self, pi_now):
        self.calls = []
        cs = ClockSync(setter=self.calls.append, clock=lambda: pi_now, log=lambda m: None)
        return cs

    def wait(self, cs):
        for _ in range(100):
            if not cs._busy:
                return
            time.sleep(0.01)

    def test_sets_when_days_behind(self):
        cs = self.make(T - 6 * 86400)
        cs.maybe_sync(fix(), 0.0)
        self.wait(cs)
        self.assertEqual(len(self.calls), 1)
        self.assertAlmostEqual(self.calls[0], T + 0.1, places=3)  # paket yasi eklenir
        self.assertEqual(cs.state, "ayarlandi")

    def test_leaves_correct_clock(self):
        cs = self.make(T + 0.5)
        cs.maybe_sync(fix(), 0.0)
        self.assertEqual(self.calls, [])
        self.assertEqual(cs.state, "dogru")

    def test_ignores_bad_inputs(self):
        cs = self.make(T - 86400)
        for g in (None, fix(link=False), fix(typ="NONE"), fix(t=None), fix(t=315964800.0)):
            cs.maybe_sync(g, 0.0)
        self.assertEqual(self.calls, [])

    def test_rechecks_only_after_interval(self):
        cs = self.make(T + 0.2)
        cs.maybe_sync(fix(), 0.0)
        cs.clock = lambda: T - 100
        cs.maybe_sync(fix(), 10.0)  # 10 dk dolmadi
        self.assertEqual(self.calls, [])
        cs.maybe_sync(fix(), 601.0)
        self.wait(cs)
        self.assertEqual(len(self.calls), 1)

    def test_setter_failure_is_reported_not_raised(self):
        def boom(t):
            raise RuntimeError("sudo: a password is required")
        cs = ClockSync(setter=boom, clock=lambda: T - 86400, log=lambda m: None)
        cs.maybe_sync(fix(), 0.0)
        self.wait(cs)
        self.assertEqual(cs.state, "hata")


if __name__ == "__main__":
    unittest.main()
