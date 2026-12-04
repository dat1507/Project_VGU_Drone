"""ArduPilot worker against a FakeConnection plus a tiny kinematic vehicle.

The fake vehicle is not ArduPilot: it only answers the commands the worker sends
(GUIDED/LAND mode, arm, takeoff, position targets) so state-machine and fault
paths can be exercised without SITL. Real behaviour is measured in plan Task 5.
"""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from pso_flight_demo import ardupilot_worker as worker
from pso_flight_demo.frames import enu_to_ned, ned_to_enu
from pso_flight_demo.mavlink_link import MavlinkLink
from pso_flight_demo.tests.mavlink_fakes import FakeConnection, FakeMsg, heartbeat

GROUND_ENU = np.array([0.0, 0.0, 0.24])
EKF_BIAS_NED = np.array([0.5, -0.3, 0.24])   # EKF NED = enu_to_ned(truth) + bias (EKF z = 0 on the ground)
ROUTE = [[0.0, 0.0, 1.5], [2.0, 0.0, 1.5], [2.0, 2.0, 1.5]]


class FakeVehicle:
    def __init__(self, conn, *, mode_accept=True, arm_result=0, takeoff_ignored=False,
                 fault=None, speed=1.0, ekf_bias=EKF_BIAS_NED, boot_s=0.0, prearm_s=0.0):
        self.conn = conn
        # boot_s > 0: like measured SITL, nothing but HEARTBEAT streams until a
        # SET_MESSAGE_INTERVAL arrives after boot (system_status STANDBY).
        self.boot_until = 1000.0 + boot_s
        self.streaming = boot_s == 0.0
        self.stream_requests_during_boot = 0
        self.prearm_at = self.boot_until + prearm_s  # ArduPilot pre-arm checks pass from here (e.g. 10 s IMU consistency)
        self.ekf_bias = np.asarray(ekf_bias, float)
        self.t = 1000.0
        self.pos = GROUND_ENU.copy()
        self.mode = 0
        self.armed = False
        self.target = None
        self.mode_accept = mode_accept
        self.arm_result = arm_result
        self.takeoff_ignored = takeoff_ignored
        self.fault = fault
        self.speed = speed
        self.seen = 0
        self.position_targets = 0
        self.heartbeat_at = None
        self.slow_at = None
        self.boot_ms = 1
        self.fault_active = False
        self.emit(force=True)

    def clock(self):
        return self.t

    def truth(self):
        return dict(wall=self.t, sim=self.t, point=self.pos.copy())

    def ekf_ned(self):
        ned = enu_to_ned(self.pos) + self.ekf_bias
        if self.fault == "anchor_drift" and self.fault_active:
            ned = ned + np.array([1.0, 0.0, 0.0])
        return ned

    def handle_commands(self):
        for kind, data in self.conn.sent[self.seen:]:
            if kind == "command_long_send":
                self.command(data)
            elif kind == "set_position_target_local_ned_send":
                self.position_targets += 1
                if self.fault and self.position_targets == 5:
                    self.fault_active = True
                    if self.fault == "disarm":
                        self.armed = False
                if self.mode == 4 and self.armed:
                    self.target = ned_to_enu(np.array([data["x"], data["y"], data["z"]]) - self.ekf_bias)
        self.seen = len(self.conn.sent)

    def booted(self):
        return self.t >= self.boot_until

    def command(self, data):
        number = data["command"]
        if number == 511:
            self.ack(511, 0)
            if self.booted():
                self.streaming = True
            else:
                self.stream_requests_during_boot += 1
        elif number == 176:
            if self.mode_accept:
                self.mode = int(data["param2"])
            self.ack(176, 0)
            if self.mode == 9:
                self.target = np.array([self.pos[0], self.pos[1], GROUND_ENU[2]])
        elif number == 400:
            if self.arm_result == 0:
                self.armed = True
            else:
                self.conn.push(FakeMsg("STATUSTEXT", severity=3, text="PreArm: GPS 1: Bad fix"))
            self.ack(400, self.arm_result)
        elif number == 22:
            self.ack(22, 0)
            if not self.takeoff_ignored:
                self.target = np.array([self.pos[0], self.pos[1], GROUND_ENU[2] + data["param7"]])

    def ack(self, command, result):
        self.conn.push(FakeMsg("COMMAND_ACK", command=command, result=result))

    def step(self, dt):
        self.handle_commands()
        self.t += dt
        self.boot_ms += int(dt * 1000)
        if self.armed and self.target is not None:
            delta = self.target - self.pos
            distance = np.linalg.norm(delta)
            move = min(distance, self.speed * dt)
            if distance > 0:
                self.pos = self.pos + delta / distance * move
        if self.mode == 9 and self.armed and abs(self.pos[2] - GROUND_ENU[2]) < 1e-6:
            self.armed = False
        self.emit()

    def emit(self, force=False):
        hb_lost = self.fault == "heartbeat_lost" and self.fault_active
        if not hb_lost and (force or self.heartbeat_at is None or self.t - self.heartbeat_at >= 1.0):
            status = 0 if not self.booted() else (4 if self.armed else 3)
            self.conn.push(heartbeat(custom_mode=self.mode, armed=self.armed, system_status=status))
            self.heartbeat_at = self.t
        if not hb_lost and self.streaming:
            x, y, z = self.ekf_ned()
            self.conn.push(FakeMsg("LOCAL_POSITION_NED", x=x, y=y, z=z, vx=0, vy=0, vz=0, time_boot_ms=self.boot_ms),
                           FakeMsg("EKF_STATUS_REPORT", flags=831),
                           FakeMsg("GPS_RAW_INT", fix_type=6))
            bit = 0x10000000
            healthy = self.armed or self.t >= self.prearm_at
            self.conn.push(FakeMsg("SYS_STATUS", onboard_control_sensors_present=bit,
                                   onboard_control_sensors_enabled=bit,
                                   onboard_control_sensors_health=bit if healthy else 0))


def config(output, obstacles=()):
    return dict(algorithm="enhanced", route=ROUTE, world="test_world", model="pso_iris", link="tcp:127.0.0.1:5760",
                timeout=120, output=str(output), floor_z=0.0, bounds=[[-5, -5, 0.5], [5, 5, 4]],
                obstacles=list(obstacles), radius=0.3, margin=0.1)


class ArduPilotWorkerTests(unittest.TestCase):
    def fly(self, obstacles=(), **vehicle):
        self.sim = None
        conn = FakeConnection()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        out = Path(tmp.name)
        sim = self.sim = FakeVehicle(conn, **vehicle)
        link = MavlinkLink(conn, clock=sim.clock)
        result = worker.execute(config(out, obstacles), link, sim.truth, clock=sim.clock, sleep=sim.step)
        self.out = out
        return result, conn, link

    def command_list(self, link):
        return [(c["command"], c["params"][1] if c["command"] == 176 else None) for c in link.commands]

    def test_nominal_flight_succeeds(self):
        result, conn, link = self.fly()
        self.assertTrue(result["success"], result["error"])
        self.assertEqual(result["mode"], "ardupilot")
        self.assertEqual(result["firmware"], "ArduPilot SITL")
        self.assertNotIn("px4_flight", result)
        self.assertEqual(self.command_list(link), [(176, 4), (400, None), (22, None), (176, 9)])
        self.assertEqual([a["index"] for a in result["waypoint_arrivals"]], [0, 1, 2])
        self.assertAlmostEqual(link.commands[2]["params"][6], 1.26, places=6)
        saved = json.loads((self.out / "execution.json").read_text())
        self.assertTrue(saved["success"])
        header = (self.out / "telemetry.csv").read_text().splitlines()[0].split(",")
        self.assertIn("target_error_m", header)
        self.assertTrue((self.out / "measured_track.jsonl").read_text())
        self.assertIn("route_cross_track_rms_m", result)
        first = conn.sent_named("command_long_send")[:4]
        self.assertEqual([m["command"] for m in first], [511] * 4)
        self.assertEqual([r["message_id"] for r in result["stream_requests"]], [32, 193, 24, 1])

    def test_takeoff_altitude_is_relative_to_ground_not_ekf_origin(self):
        # Measured in SITL: on the ground LOCAL_POSITION_NED.z = -0.19 m (HOME z) and NAV_TAKEOFF
        # altitude is above home. The commanded altitude must be route[0] height above the ground.
        bias = EKF_BIAS_NED - np.array([0, 0, 0.19])
        result, conn, link = self.fly(ekf_bias=bias)
        self.assertTrue(result["success"], result["error"])
        self.assertAlmostEqual(link.commands[2]["params"][6], 1.26, places=6)

    def test_streams_requested_once_after_boot(self):
        # Measured 2026-12-03: requests sent before boot completed were ACKed 0 but no stream followed.
        result, conn, link = self.fly(boot_s=3.0)
        self.assertTrue(result["success"], result["error"])
        self.assertEqual(self.sim.stream_requests_during_boot, 0)
        self.assertEqual(len([m for m in conn.sent_named("command_long_send") if m["command"] == 511]), 4)
        self.assertGreaterEqual(result["stream_requests"][0]["sent"], self.sim.boot_until)

    def test_waits_for_ardupilot_prearm_before_guided(self):
        # Measured 2026-12-03: ARM sent seconds after boot was rejected "Arm: Accels inconsistent".
        result, conn, link = self.fly(boot_s=1.0, prearm_s=12.0)
        self.assertTrue(result["success"], result["error"])
        self.assertGreaterEqual(link.commands[0]["sent"], self.sim.prearm_at)
        self.assertEqual([c["command"] for c in link.commands], [176, 400, 22, 176])

    def test_prearm_never_passes_fails_without_commands(self):
        result, conn, link = self.fly(prearm_s=1000.0)
        self.assertFalse(result["success"])
        self.assertIn("PREARM", result["error"])
        self.assertEqual(link.commands, [])

    def test_heartbeat_lost_mid_flight_lands_once(self):
        result, conn, link = self.fly(fault="heartbeat_lost")
        self.assertFalse(result["success"])
        self.assertIn("STALE", result["error"])
        self.assertEqual(self.command_list(link).count((176, 9)), 1)
        land_index = next(i for i, (kind, data) in enumerate(conn.sent)
                          if kind == "command_long_send" and data["command"] == 176 and data["param2"] == 9)
        self.assertFalse([k for k, _ in conn.sent[land_index:] if k == "set_position_target_local_ned_send"])

    def test_mode_not_confirmed(self):
        result, conn, link = self.fly(mode_accept=False)
        self.assertFalse(result["success"])
        self.assertIn("ACK/mode timeout", result["error"])
        self.assertNotIn(400, [c["command"] for c in link.commands])
        self.assertEqual(self.command_list(link), [(176, 4)])

    def test_arm_rejected_reports_statustext(self):
        result, conn, link = self.fly(arm_result=4)
        self.assertFalse(result["success"])
        self.assertIn("PreArm: GPS", result["error"])
        self.assertEqual([c["command"] for c in link.commands], [176, 400])

    def test_anchor_drift_aborts(self):
        result, conn, link = self.fly(fault="anchor_drift")
        self.assertFalse(result["success"])
        self.assertIn("ANCHOR_DRIFT", result["error"])
        self.assertEqual(self.command_list(link).count((176, 9)), 1)

    def test_envelope_intersection(self):
        box = dict(name="box", lower=[1.8, 0.9, 0.0], upper=[2.2, 1.1, 3.0])
        result, conn, link = self.fly(obstacles=[box])
        self.assertFalse(result["success"])
        self.assertIn("Measured vehicle envelope intersects obstacle AABB/bounds", result["error"])

    def test_takeoff_ignored(self):
        result, conn, link = self.fly(takeoff_ignored=True)
        self.assertFalse(result["success"])
        self.assertIn("TAKEOFF_NOT_AIRBORNE", result["error"])
        takeoff_at = link.commands[2]["sent"]
        self.assertLessEqual(result["failed_at"] - takeoff_at, 8.1)
        self.assertEqual(self.command_list(link), [(176, 4), (400, None), (22, None), (176, 9)])

    def test_disarm_in_flight(self):
        result, conn, link = self.fly(fault="disarm")
        self.assertFalse(result["success"])
        self.assertIn("Disarmed before route completion", result["error"])
        self.assertNotIn((176, 9), self.command_list(link))



def polyline_distance(route, point):
    route = np.asarray(route, float)
    a, d = route[:-1], np.diff(route, axis=0)
    t = np.clip(((point - a) * d).sum(1) / np.maximum((d * d).sum(1), 1e-300), 0, 1)
    return float(np.linalg.norm(a + t[:, None] * d - point, axis=1).min())


def polyline_arc(route, point):
    """Arc length of the closest point on the polyline (global search; ROUTE has no hairpin)."""
    route = np.asarray(route, float)
    a, d = route[:-1], np.diff(route, axis=0)
    lengths = np.linalg.norm(d, axis=1)
    t = np.clip(((point - a) * d).sum(1) / np.maximum((d * d).sum(1), 1e-300), 0, 1)
    i = int(np.argmin(np.linalg.norm(a + t[:, None] * d - point, axis=1)))
    return float(np.r_[0, np.cumsum(lengths)][i] + t[i] * lengths[i])


class CarrotWorkerTests(unittest.TestCase):
    """follow='carrot' (O3b). Existing waypoint cases above are unchanged."""

    def fly(self, follow, speed=1.0, lead=1.5, timeout=120, **vehicle):
        conn = FakeConnection()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        out = Path(tmp.name)
        sim = self.sim = FakeVehicle(conn, **vehicle)
        link = MavlinkLink(conn, clock=sim.clock)
        cfg = config(out)
        cfg.update(timeout=timeout)
        if follow is not None:
            cfg.update(follow=follow, carrot_speed_mps=speed, carrot_lead_m=lead)
        result = worker.execute(cfg, link, sim.truth, clock=sim.clock, sleep=sim.step)
        self.out = out
        return result, conn, link

    def telemetry(self):
        lines = (self.out / "telemetry.csv").read_text().splitlines()
        header = lines[0].split(",")
        return header, [dict(zip(header, line.split(","))) for line in lines[1:]], lines

    def test_carrot_flies_route_with_targets_on_polyline(self):
        result, conn, link = self.fly("carrot", speed=1.0)
        self.assertTrue(result["success"], result["error"])
        self.assertEqual(result["follow"], "carrot")
        self.assertEqual(result["carrot_speed_mps"], 1.0)
        self.assertEqual(result["carrot_lead_m"], 1.5)
        self.assertEqual(self.command_list(link), [(176, 4), (400, None), (22, None), (176, 9)])
        self.assertEqual([a["index"] for a in result["waypoint_arrivals"]], [0, 2])
        targets = conn.sent_named("set_position_target_local_ned_send")
        self.assertTrue(targets)
        points = [ned_to_enu(np.array([m["x"], m["y"], m["z"]]) - EKF_BIAS_NED) for m in targets]
        for p in points:
            self.assertLessEqual(polyline_distance(ROUTE, p), 1e-6)
        for (m0, p0), (m1, p1) in zip(zip(targets, points), zip(targets[1:], points[1:])):
            dt = (m1["time_boot_ms"] - m0["time_boot_ms"]) / 1000.0
            self.assertLessEqual(float(np.linalg.norm(p1 - p0)), 1.0 * dt + 1e-6)
        header, rows, _ = self.telemetry()
        follow = [r for r in rows if r["state"] == "follow"]
        self.assertTrue(follow)
        self.assertTrue(all(float(r["carrot_s_m"]) >= 0 for r in follow))
        self.assertTrue(all(float(r["carrot_s_m"]) == -1.0 for r in rows if r["state"] != "follow"))

    def test_slow_vehicle_fails_on_gate_without_runaway(self):
        # Vehicle (0.05 m/s) far slower than the carrot (1.0 m/s); 60 s flight deadline.
        result, conn, link = self._slow()
        self.assertFalse(result["success"])
        self.assertTrue("Flight deadline exceeded" in result["error"] or "stalled" in result["error"], result["error"])
        self.assertEqual(self.command_list(link).count((176, 9)), 1)
        _, rows, _ = self.telemetry()
        follow = [r for r in rows if r["state"] == "follow"]
        self.assertTrue(follow)
        for r in follow:
            arc = polyline_arc(ROUTE, np.array([float(r[k]) for k in ("estimator_x", "estimator_y", "estimator_z")]))
            self.assertLessEqual(float(r["carrot_s_m"]), arc + 1.5 + 1.0 * 0.025 + 1e-6)

    def _slow(self):
        conn = FakeConnection()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        out = Path(tmp.name)
        sim = self.sim = FakeVehicle(conn, speed=0.05)
        link = MavlinkLink(conn, clock=sim.clock)
        cfg = config(out)
        cfg.update(timeout=60, follow="carrot", carrot_speed_mps=1.0, carrot_lead_m=1.5)
        result = worker.execute(cfg, link, sim.truth, clock=sim.clock, sleep=sim.step)
        self.out = out
        return result, conn, link

    def test_waypoint_follow_unchanged(self):
        result, conn, link = self.fly("waypoint")
        self.assertTrue(result["success"], result["error"])
        self.assertEqual(result["follow"], "waypoint")
        self.assertEqual(self.command_list(link), [(176, 4), (400, None), (22, None), (176, 9)])
        self.assertEqual([a["index"] for a in result["waypoint_arrivals"]], [0, 1, 2])
        targets = conn.sent_named("set_position_target_local_ned_send")
        sent = {tuple(np.round(ned_to_enu(np.array([m["x"], m["y"], m["z"]]) - EKF_BIAS_NED), 9)) for m in targets}
        self.assertEqual(sent, {tuple(np.round(p, 9)) for p in np.array(ROUTE)[1:]})

    def test_missing_follow_key_is_waypoint(self):
        result, conn, link = self.fly(None)
        self.assertTrue(result["success"], result["error"])
        self.assertEqual(result["follow"], "waypoint")
        self.assertEqual([a["index"] for a in result["waypoint_arrivals"]], [0, 1, 2])

    def test_telemetry_columns_identical_on_every_row(self):
        for follow in ("waypoint", "carrot"):
            result, conn, link = self.fly(follow)
            self.assertTrue(result["success"], result["error"])
            header, rows, lines = self.telemetry()
            self.assertIn("carrot_s_m", header)
            self.assertTrue(all(len(line.split(",")) == len(header) for line in lines[1:]))

    def command_list(self, link):
        return [(c["command"], c["params"][1] if c["command"] == 176 else None) for c in link.commands]


if __name__ == "__main__":
    unittest.main()
