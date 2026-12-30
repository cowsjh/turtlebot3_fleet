import math
import unittest

from dashboard import Link, compose, gaps, ping_stats, verdict


class Test(unittest.TestCase):
    def test_running_silence_counts(self):
        link = Link()
        for i in range(50):
            link.hit(i * 0.02)
        rate, silence, age = link.stats(3.0)
        self.assertAlmostEqual(rate, 10)
        self.assertAlmostEqual(silence, 2.02)
        self.assertAlmostEqual(age, 2.02)
        self.assertEqual(verdict(age, silence, None, None), 'LOST')

    def test_verdict(self):
        self.assertEqual(verdict(None, None, None, None), 'NONE')
        self.assertEqual(verdict(0.02, 0.05, 20, 0), 'OK')
        self.assertEqual(verdict(0.02, 0.05, 20, 10), 'SLOW')
        self.assertEqual(verdict(0.02, 0.6, None, None), 'SLOW')

    def test_ping(self):
        self.assertEqual(ping_stats([]), (None, None))
        self.assertEqual(ping_stats([None, None]), (None, 100.0))
        self.assertEqual(ping_stats([10.0, None]), (10.0, 50.0))

    def test_compose_and_gap(self):
        x, y, yaw = compose((1, 2, math.pi / 2), (1, 0, 0))
        self.assertAlmostEqual(x, 1)
        self.assertAlmostEqual(y, 3)
        states = gaps([{'pose': (0, 0, 0)}, {'pose': (0.3, 0.4, 0)}, {'pose': None}])
        self.assertEqual([s['gap'] for s in states], [None, 0.5, None])


if __name__ == '__main__':
    unittest.main()
