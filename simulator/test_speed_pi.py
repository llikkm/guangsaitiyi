import unittest

from experiments.pi_response import metrics, run
from sil_core import SpeedLoop


class SpeedPITests(unittest.TestCase):
    def setUp(self):
        self.c = dict(speed=500., speed_kp=0., speed_ki=.001, speed_kd=0.)

    def test_output_saturation_freezes_and_reverse_error_unwinds(self):
        loop = SpeedLoop()
        loop.integral = 200.
        self.assertEqual(loop.update(500, 0, .01, self.c), 1.)
        self.assertEqual(loop.integral, 200.)
        self.assertEqual(loop.update(500, 600, .01, self.c), 1.)
        self.assertEqual(loop.integral, 199.)
        loop.integral = -200.
        self.assertEqual(loop.update(-500, 0, .01, self.c), -1.)
        self.assertEqual(loop.integral, -200.)
        self.assertEqual(loop.update(-500, -600, .01, self.c), -1.)
        self.assertEqual(loop.integral, -199.)

    def test_independent_bound_on_stored_error(self):
        for sign in (-1, 1):
            loop = SpeedLoop()
            for _ in range(20):
                loop.update(sign * 50, 0., .1, self.c | {"speed_integral_limit": 8})
            self.assertEqual(loop.integral, sign * 8)
            loop.update(0, 0, .1, self.c | {"speed_integral_limit": 0})
            self.assertEqual(loop.integral, 0)
        for bad in (-1., float("nan")):
            with self.assertRaises(ValueError):
                SpeedLoop().update(0, 0, .1, self.c | {"speed_integral_limit": bad})

    def test_default_retains_existing_accumulation(self):
        loop = SpeedLoop()
        for _ in range(10):
            loop.update(50, 0., .1, self.c)
        self.assertAlmostEqual(loop.integral, 50.)

    def test_step_and_delay(self):
        reference = metrics(run(seconds=3), 300)
        delayed = metrics(run(seconds=3, delay_ms=40), 300)
        self.assertLess(reference["settle_s"], .2)
        self.assertLess(abs(reference["wheel_mm_s"] - 300), 5)
        self.assertGreater(delayed["overshoot_pct"], reference["overshoot_pct"] + 4)
