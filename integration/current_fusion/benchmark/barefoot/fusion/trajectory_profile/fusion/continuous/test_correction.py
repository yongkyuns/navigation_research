import math
import unittest

from correction import Correction, MAX_SPEED_MPS, ProfileStream


class CorrectionTests(unittest.TestCase):
    def test_convergence_and_velocity_limit(self):
        c = Correction()
        last = c.offset
        for _ in range(4000):
            c.advance(0.01, (8.0, -6.0))
            self.assertLessEqual(math.dist(c.offset, last), MAX_SPEED_MPS * 0.01 + 1e-10)
            self.assertLessEqual(math.hypot(*c.velocity), MAX_SPEED_MPS + 1e-10)
            last = c.offset
        self.assertLess(math.dist(c.offset, (8.0, -6.0)), 1e-5)

    def test_gap_braking_and_reentry(self):
        c = Correction()
        for _ in range(100):
            c.advance(0.01, (10.0, 0.0))
        before = c.offset
        for _ in range(1000):
            c.advance(0.01, None)
        self.assertLess(math.hypot(*c.velocity), 1e-10)
        self.assertLess(math.dist(before, c.offset), 0.35)
        held = c.offset
        c.advance(0.01, None)
        self.assertAlmostEqual(math.dist(c.offset, held), 0.0)
        c.advance(0.01, (-10.0, 0.0))
        self.assertLess(math.dist(c.offset, held), 0.001)

    def test_publication_and_explicit_gap(self):
        stream = ProfileStream([
            {"epoch_s": 0., "published_s": 0.1, "profile_translation": (1., 2.)},
            {"epoch_s": 0.1, "published_s": 0.2, "profile_translation": None},
            {"epoch_s": 0.2, "published_s": 0.3, "profile_translation": (3., 4.)},
        ])
        self.assertIsNone(stream.observe(0., 0.119))
        self.assertEqual(stream.observe(0.1, 0.121), (1., 2.))
        self.assertIsNone(stream.observe(0.2, 0.221))
        self.assertEqual(stream.observe(0.3, 0.321), (3., 4.))
        self.assertIsNone(stream.observe(0.6, 0.571))
        self.assertEqual(stream.accepted, 2)


if __name__ == "__main__":
    unittest.main()
