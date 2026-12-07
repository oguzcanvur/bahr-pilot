import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from obstacles import Obstacles  # noqa: E402

LAT0, LON0, R = 39.8906, 32.7388, 6371000.0


def off(n, e):
    return (LAT0 + math.degrees(n / R), LON0 + math.degrees(e / (R * math.cos(math.radians(LAT0)))))


class ObstaclesTest(unittest.TestCase):
    def test_hit_inner_ring_only(self):
        ob = Obstacles()
        self.assertTrue(ob.load({"type": "obstacles_def", "id": "a1", "obs": [[*off(0, 0), 2.0, 2.0]]}))
        self.assertEqual(ob.hit(off(0, 1.5))[0], 1)       # ic halka (2 m) icinde
        self.assertIsNone(ob.hit(off(0, 3.0)))            # pay halkasinda: plan buraya girmez ama durma yok
        self.assertIsNone(ob.hit(None))
        self.assertEqual(ob.info(), {"id": "a1", "n": 1})

    def test_rejects_bad_definitions(self):
        ob = Obstacles()
        ob.load({"id": "ok", "obs": [[*off(0, 0), 1.0, 0.5]]})
        for bad in ({"id": "x"}, {"id": "x", "obs": [[1, 2]]}, {"id": "x", "obs": [[*off(0, 0), -1, 0]]},
                    {"id": "x", "obs": [["a", 2, 1, 1]]}):
            self.assertFalse(ob.load(bad), bad)
        self.assertEqual(ob.id, "ok")                     # eski liste korunur

    def test_empty_list_clears(self):
        ob = Obstacles()
        ob.load({"id": "a", "obs": [[*off(0, 0), 1.0, 0.5]]})
        self.assertTrue(ob.load({"id": "b", "obs": []}))
        self.assertIsNone(ob.hit(off(0, 0)))


if __name__ == "__main__":
    unittest.main()
