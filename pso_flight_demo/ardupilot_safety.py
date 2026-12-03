"""Pure ArduPilot readiness/estimator/anchor checks (no MAVLink I/O).

Flag values follow MAVLink ESTIMATOR_STATUS_FLAGS as carried by ArduPilot's
EKF_STATUS_REPORT.flags. They are to be confirmed against measured SITL values
(docs/ardupilot_sitl_findings.md, plan Task 5).
"""
import math

import numpy as np

from .frames import enu_to_ned

# ATTITUDE|VELOCITY_HORIZ|VELOCITY_VERT|POS_HORIZ_REL|POS_HORIZ_ABS|POS_VERT_ABS
ESTIMATOR_REQUIRED_FLAGS = 63
ESTIMATOR_CONST_POS_MODE = 128
ESTIMATOR_GPS_GLITCH = 1024
ESTIMATOR_ACCEL_ERROR = 2048
ESTIMATOR_FORBIDDEN_FLAGS = ESTIMATOR_CONST_POS_MODE | ESTIMATOR_GPS_GLITCH | ESTIMATOR_ACCEL_ERROR

MAV_STATE_STANDBY = 3
HEARTBEAT_STALE_S = 1.5
POSITION_STALE_S = 0.3
TRUTH_STALE_S = 0.3
GPS_FIX_3D = 3


def ekf_ok(flags):
    if flags is None:
        return False
    flags = int(flags)
    return (flags & ESTIMATOR_REQUIRED_FLAGS) == ESTIMATOR_REQUIRED_FLAGS and not flags & ESTIMATOR_FORBIDDEN_FLAGS


class AnchorMonitor:
    """EKF NED must stay at ``offset_ned + enu_to_ned(ground truth)`` within tolerance."""

    def __init__(self, offset_ned, tolerance_m=0.5):
        self.offset_ned = np.asarray(offset_ned, dtype=float)
        if self.offset_ned.shape != (3,) or not np.isfinite(self.offset_ned).all():
            raise ValueError("Anchor offset must be a finite NED vector")
        self.tolerance_m = float(tolerance_m)

    def expected_ned(self, truth_enu):
        return self.offset_ned + enu_to_ned(truth_enu)

    def check(self, ekf_ned, truth_enu):
        error = float(np.linalg.norm(np.asarray(ekf_ned, dtype=float) - self.expected_ned(truth_enu)))
        if not math.isfinite(error) or error > self.tolerance_m:
            raise ValueError(f"ANCHOR_DRIFT: EKF differs from Gazebo ground truth by {error:.3f} m "
                             f"(limit {self.tolerance_m:.3f} m)")
        return error


def _stale(age, limit):
    return age is None or not math.isfinite(age) or age > limit


def readiness(s):
    """Return blocking codes in fixed order; [] means ready to request GUIDED."""
    codes = []
    if _stale(s.get("heartbeat_age"), HEARTBEAT_STALE_S):
        codes.append("HEARTBEAT_STALE")
    if s.get("system_status") != MAV_STATE_STANDBY:
        codes.append("NOT_STANDBY")
    if s.get("armed") is not False:
        codes.append("ARMED")
    if not ekf_ok(s.get("ekf_flags")):
        codes.append("EKF_FLAGS")
    if s.get("gps_fix") is None or s["gps_fix"] < GPS_FIX_3D:
        codes.append("GPS_FIX")
    if s.get("prearm_ok") is not True:
        # ArduPilot's own pre-arm result (SYS_STATUS PREARM_CHECK health bit), e.g. the 10 s
        # IMU-consistency requirement measured on 2026-12-03 ("Arm: Accels inconsistent").
        codes.append("PREARM")
    if _stale(s.get("position_age"), POSITION_STALE_S):
        codes.append("POSITION_STALE")
    if _stale(s.get("truth_age"), TRUTH_STALE_S):
        codes.append("TRUTH_STALE")
    return codes
