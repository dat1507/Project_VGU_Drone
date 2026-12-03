"""Bootstrap confidence intervals and paired Wilcoxon wrapper."""
import math
import unittest

import numpy as np

from pso_flight_demo.study_stats import bootstrap_ci, paired_wilcoxon


class BootstrapTests(unittest.TestCase):
    def test_constant(self):
        self.assertEqual(bootstrap_ci([3.5] * 12), (3.5, 3.5))

    def test_median_of_range_is_inside_reasonable_ci(self):
        low, high = bootstrap_ci(np.arange(1, 100))
        self.assertLess(low, 50)
        self.assertGreater(high, 50)
        self.assertGreater(low, 35)
        self.assertLess(high, 65)

    def test_same_seed_same_result(self):
        values = np.random.default_rng(5).normal(size=40)
        self.assertEqual(bootstrap_ci(values, rng_seed=7), bootstrap_ci(values, rng_seed=7))

    def test_nan_dropped_and_empty(self):
        self.assertEqual(bootstrap_ci([2.0, math.nan, 2.0]), (2.0, 2.0))
        low, high = bootstrap_ci([math.nan])
        self.assertTrue(math.isnan(low) and math.isnan(high))
        low, high = bootstrap_ci([])
        self.assertTrue(math.isnan(low) and math.isnan(high))


class WilcoxonTests(unittest.TestCase):
    def test_ten_positive_differences(self):
        a = np.arange(10, dtype=float) + 1.0
        out = paired_wilcoxon(a + np.linspace(0.5, 1.5, 10), a)
        self.assertEqual(out['n'], 10)
        self.assertLess(out['p_value'], 0.01)

    def test_identical(self):
        out = paired_wilcoxon([1, 2, 3, 4, 5, 6, 7], [1, 2, 3, 4, 5, 6, 7])
        self.assertIsNone(out['p_value'])
        self.assertIsNone(out['statistic'])

    def test_too_few_pairs(self):
        out = paired_wilcoxon([1, 2, 3, 4, 5], [2, 3, 4, 5, 6])
        self.assertEqual(out['n'], 5)
        self.assertIsNone(out['p_value'])


if __name__ == '__main__':
    unittest.main()
