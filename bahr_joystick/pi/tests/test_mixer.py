import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from mixer import Ramp, mix, to_us  # noqa: E402


class MixTest(unittest.TestCase):
    def test_forward_backward(self):
        self.assertEqual(mix(1, 0), (1, 1))
        self.assertEqual(mix(-0.5, 0), (-0.5, -0.5))

    def test_turn_right_left(self):
        left, right = mix(0.5, 0.5)
        self.assertGreater(left, right)       # saga donus: sol motor daha guclu
        left, right = mix(0.5, -0.5)
        self.assertLess(left, right)

    def test_pivot(self):
        self.assertEqual(mix(0, 1), (1, -1))

    def test_saturation_keeps_turn(self):
        left, right = mix(1, 0.5)
        self.assertEqual(left, 1.0)
        self.assertAlmostEqual(right, 0.5 / 1.5)

    def test_clamped_inputs(self):
        self.assertEqual(mix(5, 0), (1, 1))


class ToUsTest(unittest.TestCase):
    def test_basic(self):
        self.assertEqual(to_us(0), 1500)
        self.assertEqual(to_us(1), 2000)
        self.assertEqual(to_us(-1), 1000)
        self.assertEqual(to_us(0.5), 1750)

    def test_reverse_and_deadband(self):
        self.assertEqual(to_us(1, reverse=True), 1000)
        self.assertEqual(to_us(0.1, deadband=40), 1586)
        self.assertEqual(to_us(-1, deadband=40), 1000)
        self.assertEqual(to_us(0, deadband=40), 1500)


class RampTest(unittest.TestCase):
    def test_rate_limit(self):
        r = Ramp(rate=1.0, reverse_hold=0.0)
        self.assertAlmostEqual(r.step(1.0, 0.1, 0.0), 0.1)
        for i in range(20):
            r.step(1.0, 0.1, 0.1 * i)
        self.assertEqual(r.value, 1.0)

    def test_reverse_passes_neutral_and_holds(self):
        r = Ramp(rate=10.0, reverse_hold=0.3)
        r.step(0.5, 0.1, 0.0)
        self.assertEqual(r.value, 0.5)
        self.assertEqual(r.step(-0.5, 0.1, 1.0), 0.0)   # once notr
        self.assertEqual(r.step(-0.5, 0.1, 1.1), 0.0)   # bekleme suruyor
        self.assertEqual(r.step(-0.5, 0.1, 1.4), -0.5)  # bekleme bitti


if __name__ == "__main__":
    unittest.main()
