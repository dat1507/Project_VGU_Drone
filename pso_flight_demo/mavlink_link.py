"""Thin pymavlink wrapper for ArduPilot (SITL now, hardware later).

The connection is injected so tests never open sockets. Every command method
sends exactly one message; nothing here retries. Links that are not loopback
(serial ports, other hosts) are refused unless the caller passes the exact
string HARDWARE_CONTROL_APPROVED.
"""
from collections import deque
from dataclasses import dataclass
import time

from pymavlink import mavutil

HARDWARE_CONFIRMATION = "HARDWARE_CONTROL_APPROVED"
LOOPBACK_HOSTS = ("127.0.0.1", "localhost")
NETWORK_SCHEMES = ("tcp", "tcpin", "udp", "udpin", "udpout")

MAV_CMD_DO_SET_MODE = 176
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_SET_MESSAGE_INTERVAL = 511
# SITL serial ports other than the MAVProxy one stream nothing until asked
# (measured 2026-12-03, docs/ardupilot_sitl_findings.md). SET_MESSAGE_INTERVAL
# applies to this link only and writes no parameter (decision D10).
STREAM_MESSAGE_IDS = (32, 193, 24, 1)  # LOCAL_POSITION_NED, EKF_STATUS_REPORT, GPS_RAW_INT, SYS_STATUS
STREAM_INTERVAL_US = 100000
MAV_TYPE_GCS = 6
MAV_FRAME_LOCAL_NED = 1
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
# Position only: ignore velocity, acceleration, force, yaw and yaw rate
# (ArduPilot "Copter Commands in Guided Mode").
POSITION_ONLY_TYPE_MASK = 3576
HEARTBEAT_PERIOD_S = 1.0
MAV_SYS_STATUS_PREARM_CHECK = 0x10000000
SYS_STATUS_MAX_AGE_S = 1.5


@dataclass(frozen=True)
class Heartbeat:
    custom_mode: int
    armed: bool
    system_status: int
    received: float


def is_loopback(link):
    scheme, _, rest = str(link).partition(":")
    if scheme not in NETWORK_SCHEMES or not rest:
        return False
    host = rest.rsplit(":", 1)[0]
    return host in LOOPBACK_HOSTS


class MavlinkLink:
    def __init__(self, connection, *, source_system=245, source_component=190, clock=time.monotonic):
        self.connection = connection
        self.source_system = source_system
        self.source_component = source_component
        self.clock = clock
        self.started = clock()
        self.latest = {}
        self._heartbeat = None
        self._acks = {}
        self._statustexts = deque(maxlen=50)
        self._last_gcs_heartbeat = None
        self.commands = []
        self.acknowledgements = []
        self.stream_requests = []

    @classmethod
    def open(cls, link, baud=None, confirm_hardware="", **kwargs):
        if not is_loopback(link) and confirm_hardware != HARDWARE_CONFIRMATION:
            raise ValueError(f"Refusing non-loopback MAVLink link {link!r}: pass confirm_hardware="
                             f"{HARDWARE_CONFIRMATION!r} only for explicitly approved hardware control")
        source_system = kwargs.pop("source_system", 245)
        source_component = kwargs.pop("source_component", 190)
        connection = mavutil.mavlink_connection(link, baud=baud or 115200, source_system=source_system,
                                                source_component=source_component)
        return cls(connection, source_system=source_system, source_component=source_component, **kwargs)

    def close(self):
        close = getattr(self.connection, "close", None)
        if close:
            close()

    # --- receive -------------------------------------------------------
    def pump(self, timeout=0.02):
        while True:
            msg = self.connection.recv_match(blocking=False)
            if msg is None:
                return
            self._handle(msg)

    def _handle(self, msg):
        now = self.clock()
        kind = msg.get_type()
        if kind == "BAD_DATA":
            return
        if kind == "HEARTBEAT":
            if msg.type == MAV_TYPE_GCS:
                return
            self._heartbeat = Heartbeat(int(msg.custom_mode), bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED),
                                        int(msg.system_status), now)
        elif kind == "COMMAND_ACK":
            self._acks.setdefault(int(msg.command), []).append((now, int(msg.result)))
            self.acknowledgements.append(dict(command=int(msg.command), result=int(msg.result), received=now))
        elif kind == "STATUSTEXT":
            self._statustexts.append(str(msg.text))
        self.latest[kind] = (now, msg)

    def heartbeat(self):
        return self._heartbeat

    def local_position(self):
        item = self.latest.get("LOCAL_POSITION_NED")
        if item is None:
            return None
        received, msg = item
        return (float(msg.x), float(msg.y), float(msg.z), received)

    def ekf_flags(self):
        item = self.latest.get("EKF_STATUS_REPORT")
        return None if item is None else int(item[1].flags)

    def gps_fix(self):
        item = self.latest.get("GPS_RAW_INT")
        return None if item is None else int(item[1].fix_type)

    def prearm_ok(self):
        """ArduPilot pre-arm result from a fresh SYS_STATUS; None when unknown or stale."""
        item = self.latest.get("SYS_STATUS")
        if item is None or self.clock() - item[0] > SYS_STATUS_MAX_AGE_S:
            return None
        msg = item[1]
        return bool(msg.onboard_control_sensors_present & MAV_SYS_STATUS_PREARM_CHECK
                    and msg.onboard_control_sensors_enabled & MAV_SYS_STATUS_PREARM_CHECK
                    and msg.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK)

    def ack(self, command, since):
        for received, result in reversed(self._acks.get(int(command), [])):
            if received >= since:
                return result
            break
        return None

    def statustexts(self, n=5):
        return list(self._statustexts)[-n:]

    # --- send ----------------------------------------------------------
    def heartbeat_if_due(self):
        now = self.clock()
        if self._last_gcs_heartbeat is not None and now - self._last_gcs_heartbeat < HEARTBEAT_PERIOD_S:
            return
        self._last_gcs_heartbeat = now
        self.connection.mav.heartbeat_send(MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def _command(self, command, *params):
        params = list(params) + [0] * (7 - len(params))
        self.connection.mav.command_long_send(self.connection.target_system, self.connection.target_component,
                                              command, 0, *params)
        self.commands.append(dict(command=command, params=params, sent=self.clock()))

    def request_streams(self, message_ids=STREAM_MESSAGE_IDS, interval_us=STREAM_INTERVAL_US):
        """Ask once per message for a telemetry rate on this link; not a flight command."""
        for message_id in message_ids:
            self.connection.mav.command_long_send(self.connection.target_system, self.connection.target_component,
                                                  MAV_CMD_SET_MESSAGE_INTERVAL, 0, message_id, interval_us,
                                                  0, 0, 0, 0, 0)
            self.stream_requests.append(dict(message_id=message_id, interval_us=interval_us, sent=self.clock()))

    def set_mode(self, mode_id):
        self._command(MAV_CMD_DO_SET_MODE, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)

    def arm(self):
        self._command(MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def takeoff(self, alt_m):
        self._command(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, float(alt_m))

    def send_position_ned(self, ned):
        x, y, z = (float(v) for v in ned)
        time_boot_ms = int(max(0.0, self.clock() - self.started) * 1000) & 0xFFFFFFFF
        self.connection.mav.set_position_target_local_ned_send(
            time_boot_ms, self.connection.target_system, self.connection.target_component,
            MAV_FRAME_LOCAL_NED, POSITION_ONLY_TYPE_MASK, x, y, z, 0, 0, 0, 0, 0, 0, 0, 0)
