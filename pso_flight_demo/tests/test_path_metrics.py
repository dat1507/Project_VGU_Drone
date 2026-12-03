"""Clearance geometry (distance to true, un-inflated AABBs) and path shape metrics."""
import math
import unittest

import numpy as np

from pso_flight_demo.geometry import AABB, FlightEnvironment, path_clearance, points_box_distance
from pso_flight_demo.path_metrics import path_length, summarize, turn_stats

BOX = AABB('b', (-1, -1, -1), (1, 1, 1))


def env(margin=0.25):
    return FlightEnvironment([BOX], (-10, -10, -10), (10, 10, 10), radius=0.6, margin=margin)


class PointsBoxDistanceTests(unittest.TestCase):
    def test_face_distance(self):
        np.testing.assert_allclose(points_box_distance([[3, 0, 0]], [BOX]), [2.0])

    def test_inside_is_zero(self):
        np.testing.assert_allclose(points_box_distance([[0.5, 0, 0]], [BOX]), [0.0])

    def test_corner_distance(self):
        np.testing.assert_allclose(points_box_distance([[2, 2, 2]], [BOX]), [math.sqrt(3)])

    def test_min_over_boxes_and_shape(self):
        other = AABB('c', (4, -1, -1), (6, 1, 1))
        out = points_box_distance(np.zeros((2, 4, 3)) + [3, 0, 0], [BOX, other])
        self.assertEqual(out.shape, (2, 4))
        np.testing.assert_allclose(out, 1.0)

    def test_no_boxes_is_inf(self):
        self.assertTrue(np.isinf(points_box_distance([[0, 0, 0]], [])).all())


class PathClearanceTests(unittest.TestCase):
    def test_segment_one_metre_from_face(self):
        # Closest approach (1.0 m from the +x face) is reached at the last sample.
        out = path_clearance(env(), [[[2, -5, 0], [2, 0, 0]]])
        self.assertEqual(out.shape, (1,))
        self.assertAlmostEqual(float(out[0]), 1.0 - 0.85, delta=1e-9)

    def test_segment_through_box_is_negative(self):
        self.assertLess(float(path_clearance(env(), [[[-3, 0, 0], [3, 0, 0]]])[0]), 0.0)

    def test_batch_and_single_path(self):
        out = path_clearance(env(), np.array([[[2, -5, 0], [2, 0, 0]], [[-3, 0, 0], [3, 0, 0]]]))
        self.assertEqual(out.shape, (2,))
        single = path_clearance(env(), np.array([[2, -5, 0], [2, 0, 0]]))
        self.assertEqual(single.shape, (1,))


class TurnStatsTests(unittest.TestCase):
    def test_straight(self):
        self.assertEqual(turn_stats([[0, 0, 0], [1, 0, 0], [2, 0, 0]]),
                         dict(turn_count=0, max_turn_deg=0.0, total_turn_deg=0.0))

    def test_right_angle(self):
        out = turn_stats([[0, 0, 0], [1, 0, 0], [1, 1, 0]])
        self.assertEqual(out['turn_count'], 1)
        self.assertAlmostEqual(out['max_turn_deg'], 90.0)
        self.assertAlmostEqual(out['total_turn_deg'], 90.0)

    def test_repeated_points_do_not_turn(self):
        out = turn_stats([[0, 0, 0], [1, 0, 0], [1, 0, 0], [2, 0, 0]])
        self.assertEqual(out['turn_count'], 0)
        self.assertEqual(out['total_turn_deg'], 0.0)

    def test_small_turn_counted_in_total_only(self):
        out = turn_stats([[0, 0, 0], [1, 0, 0], [2, math.tan(math.radians(4)), 0]])
        self.assertEqual(out['turn_count'], 0)
        self.assertAlmostEqual(out['total_turn_deg'], 4.0, places=9)

    def test_fewer_than_three_distinct_points(self):
        self.assertEqual(turn_stats([[0, 0, 0], [1, 0, 0], [1, 0, 0]]),
                         dict(turn_count=0, max_turn_deg=0.0, total_turn_deg=0.0))


class SummaryTests(unittest.TestCase):
    def test_length_and_summary(self):
        path = [[2, -5, 0], [2, 0, 0], [5, 0, 0]]
        self.assertAlmostEqual(path_length(path), 8.0)
        out = summarize(env(), path)
        self.assertEqual(set(out), {'length_m', 'waypoints', 'turn_count', 'max_turn_deg',
                                    'total_turn_deg', 'min_slack_m'})
        self.assertAlmostEqual(out['length_m'], 8.0)
        self.assertEqual(out['waypoints'], 3)
        self.assertEqual(out['turn_count'], 1)
        self.assertAlmostEqual(out['min_slack_m'], 0.15, delta=1e-9)


if __name__ == '__main__':
    unittest.main()
