import unittest

from pso_flight_demo.ardupilot_safety import AnchorMonitor, ESTIMATOR_REQUIRED_FLAGS, ekf_ok, readiness


class ArduPilotSafetyTests(unittest.TestCase):
    def test_ekf_ok(self):
        self.assertTrue(ekf_ok(0b111111)); self.assertFalse(ekf_ok(0b011111))
        self.assertFalse(ekf_ok(0b111111 | 1024))   # GPS glitch
        self.assertFalse(ekf_ok(0b111111 | 128))    # constant position mode
        self.assertFalse(ekf_ok(0b111111 | 2048))   # accel error
        self.assertFalse(ekf_ok(None))
        self.assertEqual(ESTIMATOR_REQUIRED_FLAGS, 63)

    def test_anchor(self):
        m = AnchorMonitor((1, 2, 0), 0.5)           # truth_enu (2,1,3) -> NED (1,2,-3) -> expected EKF (2,4,-3)
        self.assertAlmostEqual(m.check((2.1, 4.0, -3.0), (2, 1, 3)), 0.1)
        with self.assertRaisesRegex(ValueError, "ANCHOR_DRIFT"): m.check((3.0, 4.0, -3.0), (2, 1, 3))

    def test_readiness(self):  # s = dict(heartbeat_age, system_status, armed, ekf_flags, gps_fix, position_age, truth_age)
        good = dict(heartbeat_age=.2, system_status=3, armed=False, ekf_flags=63, gps_fix=3, prearm_ok=True,
                    position_age=.1, truth_age=.1)
        self.assertEqual(readiness(good), [])
        self.assertEqual(readiness({**good, "prearm_ok": False}), ["PREARM"])
        self.assertEqual(readiness({**good, "prearm_ok": None}), ["PREARM"])
        self.assertEqual(readiness({**good, "armed": True}), ["ARMED"])
        self.assertEqual(readiness({**good, "ekf_flags": 31, "gps_fix": 2}), ["EKF_FLAGS", "GPS_FIX"])
        self.assertEqual(readiness({**good, "heartbeat_age": 2.0}), ["HEARTBEAT_STALE"])

    def test_readiness_order_and_missing_values(self):
        missing = dict(heartbeat_age=None, system_status=None, armed=None, ekf_flags=None, gps_fix=None,
                       prearm_ok=None, position_age=None, truth_age=None)
        self.assertEqual(readiness(missing), ["HEARTBEAT_STALE", "NOT_STANDBY", "ARMED", "EKF_FLAGS", "GPS_FIX",
                                              "PREARM", "POSITION_STALE", "TRUTH_STALE"])
        good = dict(heartbeat_age=.2, system_status=3, armed=False, ekf_flags=63, gps_fix=3, prearm_ok=True,
                    position_age=.1, truth_age=.1)
        self.assertEqual(readiness({**good, "system_status": 4, "position_age": .31, "truth_age": .4}),
                         ["NOT_STANDBY", "POSITION_STALE", "TRUTH_STALE"])


if __name__ == "__main__":
    unittest.main()
