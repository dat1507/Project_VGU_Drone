import unittest
from unittest import mock

from pso_flight_demo import mavlink_link
from pso_flight_demo.mavlink_link import Heartbeat, MavlinkLink
from pso_flight_demo.tests.mavlink_fakes import FakeConnection, FakeMsg, heartbeat


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


class MavlinkLinkTests(unittest.TestCase):
    def setUp(self):
        self.conn = FakeConnection()
        self.clock = Clock()
        self.link = MavlinkLink(self.conn, clock=self.clock)

    def test_position_target_encoding(self):
        self.link.send_position_ned((1, 2, -3))
        [msg] = self.conn.sent_named("set_position_target_local_ned_send")
        self.assertEqual(msg["coordinate_frame"], 1)
        self.assertEqual(msg["type_mask"], 3576)
        self.assertEqual((msg["x"], msg["y"], msg["z"]), (1, 2, -3))
        self.assertEqual((msg["target_system"], msg["target_component"]), (1, 1))
        self.assertEqual(self.link.commands, [])

    def test_commands_sent_once(self):
        self.link.set_mode(4)
        modes = self.conn.sent_named("command_long_send")
        self.assertEqual(len(modes), 1)
        self.assertEqual((modes[0]["command"], modes[0]["param1"], modes[0]["param2"]), (176, 1, 4))
        self.link.arm()
        self.link.takeoff(10)
        sent = self.conn.sent_named("command_long_send")
        self.assertEqual([m["command"] for m in sent], [176, 400, 22])
        self.assertEqual(sent[1]["param1"], 1)
        self.assertEqual(sent[2]["param7"], 10)
        self.assertEqual(len(self.link.commands), 3)
        self.assertEqual([c["command"] for c in self.link.commands], [176, 400, 22])

    def test_vehicle_heartbeat_parsed(self):
        self.conn.push(heartbeat(custom_mode=4, armed=True, system_status=4))
        self.link.pump()
        self.assertEqual(self.link.heartbeat(), Heartbeat(custom_mode=4, armed=True, system_status=4, received=100.0))

    def test_gcs_heartbeat_ignored(self):
        self.conn.push(heartbeat(custom_mode=4, mav_type=6, src_system=255, src_component=190))
        self.link.pump()
        self.assertIsNone(self.link.heartbeat())

    def test_telemetry_accessors(self):
        self.conn.push(FakeMsg("LOCAL_POSITION_NED", x=1.0, y=2.0, z=-3.0, vx=0, vy=0, vz=0, time_boot_ms=5),
                       FakeMsg("EKF_STATUS_REPORT", flags=831),
                       FakeMsg("GPS_RAW_INT", fix_type=6))
        self.link.pump()
        self.assertEqual(self.link.local_position(), (1.0, 2.0, -3.0, 100.0))
        self.assertEqual(self.link.ekf_flags(), 831)
        self.assertEqual(self.link.gps_fix(), 6)

    def test_open_refuses_hardware_without_confirmation(self):
        with mock.patch.object(mavlink_link.mavutil, "mavlink_connection", return_value=FakeConnection()) as factory:
            with self.assertRaises(ValueError):
                MavlinkLink.open("/dev/ttyAMA0", 921600)
            with self.assertRaises(ValueError):
                MavlinkLink.open("udpin:0.0.0.0:14550")
            with self.assertRaises(ValueError):
                MavlinkLink.open("tcp:192.168.1.5:5760", confirm_hardware="yes")
            factory.assert_not_called()
            link = MavlinkLink.open("/dev/ttyAMA0", 921600, confirm_hardware="HARDWARE_CONTROL_APPROVED")
            self.assertIsInstance(link, MavlinkLink)
            self.assertEqual(factory.call_args.args[0], "/dev/ttyAMA0")
            self.assertEqual(factory.call_args.kwargs["baud"], 921600)
            MavlinkLink.open("tcp:127.0.0.1:5760")
            self.assertEqual(factory.call_args.args[0], "tcp:127.0.0.1:5760")
            self.assertEqual(factory.call_args.kwargs["source_system"], 245)
            self.assertEqual(factory.call_args.kwargs["source_component"], 190)

    def test_statustext_ring(self):
        for i in range(30):
            self.conn.push(FakeMsg("STATUSTEXT", severity=6, text=f"msg {i}"))
        self.link.pump()
        self.assertEqual(self.link.statustexts(5), [f"msg {i}" for i in range(25, 30)])

    def test_ack_after_since(self):
        self.conn.push(FakeMsg("COMMAND_ACK", command=400, result=4))
        self.link.pump()
        self.clock.t = 101.0
        self.assertIsNone(self.link.ack(400, since=100.5))
        self.assertEqual(self.link.ack(400, since=99.0), 4)
        self.conn.push(FakeMsg("COMMAND_ACK", command=400, result=0))
        self.link.pump()
        self.assertEqual(self.link.ack(400, since=100.5), 0)
        self.assertIsNone(self.link.ack(176, since=0))
        self.assertEqual(self.link.acknowledgements,
                         [dict(command=400, result=4, received=100.0), dict(command=400, result=0, received=101.0)])

    def test_request_streams_uses_message_interval(self):
        self.link.request_streams()
        sent = self.conn.sent_named("command_long_send")
        self.assertEqual([m["command"] for m in sent], [511, 511, 511, 511])
        self.assertEqual([m["param1"] for m in sent], [32, 193, 24, 1])
        self.assertEqual({m["param2"] for m in sent}, {100000})
        self.assertEqual(self.link.commands, [])
        self.assertEqual([r["message_id"] for r in self.link.stream_requests], [32, 193, 24, 1])
        self.assertFalse(self.conn.sent_named("param_set_send"))

    def test_prearm_ok_from_sys_status_health_bit(self):
        self.assertIsNone(self.link.prearm_ok())
        bit = 0x10000000
        self.conn.push(FakeMsg("SYS_STATUS", onboard_control_sensors_present=bit, onboard_control_sensors_enabled=bit,
                               onboard_control_sensors_health=0))
        self.link.pump()
        self.assertFalse(self.link.prearm_ok())
        self.conn.push(FakeMsg("SYS_STATUS", onboard_control_sensors_present=bit, onboard_control_sensors_enabled=bit,
                               onboard_control_sensors_health=bit | 1))
        self.link.pump()
        self.assertTrue(self.link.prearm_ok())
        self.clock.t += 2.0
        self.assertIsNone(self.link.prearm_ok())  # stale SYS_STATUS is not evidence

    def test_heartbeat_if_due(self):
        self.link.heartbeat_if_due()
        self.link.heartbeat_if_due()
        self.assertEqual(len(self.conn.sent_named("heartbeat_send")), 1)
        self.assertEqual(self.conn.sent_named("heartbeat_send")[0]["type"], 6)
        self.clock.t += 1.0
        self.link.heartbeat_if_due()
        self.assertEqual(len(self.conn.sent_named("heartbeat_send")), 2)


if __name__ == "__main__":
    unittest.main()
