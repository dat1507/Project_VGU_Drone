"""Manual ArduPilot SITL smoke flight (plan Task 5). Measures, never assumes.

Run only against an owner-started SITL (sim_vehicle.py + Gazebo iris_runway).
Loopback links only; parameters are read, never written. Each mode/arm/takeoff/
land command is sent once. Writes runs/ardupilot_smoke_<UTC>/findings.json.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import platform
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from pso_flight_demo.ardupilot_safety import ekf_ok, readiness  # noqa: E402
from pso_flight_demo.mavlink_link import MavlinkLink, is_loopback  # noqa: E402

GUIDED, LAND = 4, 9
PREARM_CHECK_BIT = 0x10000000  # MAV_SYS_STATUS_PREARM_CHECK
READ_PARAMS = ('FS_GCS_ENABLE', 'FS_GCS_TIMEOUT', 'GUID_TIMEOUT', 'WPNAV_SPEED', 'WPNAV_SPEED_UP',
               'WPNAV_SPEED_DN', 'WPNAV_RADIUS', 'LAND_SPEED', 'DISARM_DELAY', 'EK3_ENABLE', 'AHRS_EKF_TYPE',
               'SR0_POSITION', 'SR0_EXTRA3', 'SR1_POSITION', 'SR1_EXTRA3', 'SR2_POSITION', 'SR2_EXTRA3')


class CountingLink(MavlinkLink):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.counts = Counter(); self.modes_seen = []; self.params = {}; self.flag_history = []

    def _handle(self, msg):
        super()._handle(msg)
        kind = msg.get_type(); self.counts[kind] += 1
        if kind == 'HEARTBEAT' and self.heartbeat() and (not self.modes_seen or self.modes_seen[-1] != self.heartbeat().custom_mode):
            self.modes_seen.append(self.heartbeat().custom_mode)
        if kind == 'PARAM_VALUE':
            name = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode()
            self.params[name.rstrip('\x00')] = msg.param_value
        if kind == 'EKF_STATUS_REPORT' and (not self.flag_history or self.flag_history[-1][1] != int(msg.flags)):
            self.flag_history.append((round(self.clock() - self.started, 3), int(msg.flags)))


def fields(link, kind):
    item = link.latest.get(kind)
    return None if item is None else {k: v for k, v in item[1].to_dict().items() if k != 'mavpackettype'}


def wait(link, seconds, done=lambda: False):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.pump(); link.heartbeat_if_due()
        if done():
            return True
        time.sleep(.02)
    return done()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--link', default='tcp:127.0.0.1:5762')
    parser.add_argument('--altitude', type=float, default=5.0)
    parser.add_argument('--output-root', type=Path, default=ROOT / 'runs')
    args = parser.parse_args()
    out = args.output_root / ('ardupilot_smoke_' + datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S'))
    if not is_loopback(args.link):
        raise SystemExit('Smoke test is loopback-only')
    from pymavlink import mavutil
    connection = mavutil.mavlink_connection(args.link, source_system=245, source_component=190)
    out.mkdir(parents=True, exist_ok=False)
    link = CountingLink(connection)
    findings = dict(utc=datetime.now(timezone.utc).isoformat(), link=args.link, host=platform.platform(),
                    steps=[], error=None)
    armed_seen = land_sent = False

    def step(name, **data):
        findings['steps'].append(dict(name=name, t=round(time.monotonic() - link.started, 3), **data))
        print('STEP', name, data, flush=True)
    try:
        if not wait(link, 15, lambda: link.heartbeat() is not None):
            raise RuntimeError('No vehicle heartbeat within 15 s')
        findings['target'] = [connection.target_system, connection.target_component]
        link.request_streams()  # SET_MESSAGE_INTERVAL on this link only; writes no parameter
        wait(link, 1)
        counts_before = Counter(link.counts); t0 = time.monotonic(); wait(link, 5)
        span = time.monotonic() - t0
        findings['message_rates_hz'] = {k: round((link.counts[k] - counts_before[k]) / span, 2)
                                        for k in sorted(link.counts)}
        for name in READ_PARAMS:
            connection.mav.param_request_read_send(connection.target_system, connection.target_component,
                                                   name.encode(), -1)
        for message_id in (49, 242):  # GPS_GLOBAL_ORIGIN, HOME_POSITION (read requests only)
            connection.mav.command_long_send(connection.target_system, connection.target_component, 512, 0,
                                             message_id, 0, 0, 0, 0, 0, 0)
        wait(link, 3)
        findings['params'] = link.params
        findings['gps_global_origin'] = fields(link, 'GPS_GLOBAL_ORIGIN')
        findings['home_position'] = fields(link, 'HOME_POSITION')

        def ready_codes():
            hb = link.heartbeat(); pos = link.local_position(); now = time.monotonic()
            return readiness(dict(heartbeat_age=now - hb.received, system_status=hb.system_status, armed=hb.armed,
                                  ekf_flags=link.ekf_flags(), gps_fix=link.gps_fix(), prearm_ok=link.prearm_ok(),
                                  position_age=None if pos is None else now - pos[3], truth_age=0.0))
        ready = wait(link, 90, lambda: ready_codes() == [])
        sys_status = fields(link, 'SYS_STATUS') or {}
        findings['readiness'] = dict(ready=ready, codes=ready_codes(), ekf_flags=link.ekf_flags(),
                                     ekf_ok=ekf_ok(link.ekf_flags()), gps_fix=link.gps_fix(),
                                     heartbeat=vars(link.heartbeat()) if link.heartbeat() else None,
                                     local_position=link.local_position(),
                                     prearm_bit_present=bool(sys_status.get('onboard_control_sensors_present', 0) & PREARM_CHECK_BIT),
                                     prearm_bit_enabled=bool(sys_status.get('onboard_control_sensors_enabled', 0) & PREARM_CHECK_BIT),
                                     prearm_bit_health=bool(sys_status.get('onboard_control_sensors_health', 0) & PREARM_CHECK_BIT),
                                     sys_status=sys_status, statustexts=link.statustexts(20))
        if not ready:
            raise RuntimeError(f'Not ready after 90 s: {ready_codes()}')
        sent = time.monotonic(); link.set_mode(GUIDED)
        ok = wait(link, 3, lambda: link.ack(176, sent) is not None and link.heartbeat().custom_mode == GUIDED)
        step('guided', ack=link.ack(176, sent), custom_mode=link.heartbeat().custom_mode, confirmed=ok)
        if not ok:
            raise RuntimeError('GUIDED not confirmed')
        sent = time.monotonic(); link.arm()
        ok = wait(link, 10, lambda: link.ack(400, sent) is not None and link.heartbeat().armed)
        armed_seen = link.heartbeat().armed
        step('arm', ack=link.ack(400, sent), armed=link.heartbeat().armed, statustexts=link.statustexts(5))
        if not ok:
            raise RuntimeError('Arm not confirmed')
        sent = time.monotonic(); link.takeoff(args.altitude)
        ok = wait(link, 30, lambda: link.local_position() is not None and -link.local_position()[2] >= args.altitude - 1)
        step('takeoff', ack=link.ack(22, sent), reached=ok, local_position=link.local_position(),
             seconds=round(time.monotonic() - sent, 2))
        if not ok:
            raise RuntimeError('Takeoff altitude not reached')
        wait(link, 3)
        step('hover', local_position=link.local_position(), ekf_flags=link.ekf_flags())
        sent = time.monotonic(); link.set_mode(LAND); land_sent = True
        ok = wait(link, 60, lambda: link.heartbeat().custom_mode == LAND and not link.heartbeat().armed)
        step('land', ack=link.ack(176, sent), custom_mode=link.heartbeat().custom_mode,
             armed=link.heartbeat().armed, disarmed=ok, seconds=round(time.monotonic() - sent, 2),
             local_position=link.local_position())
    except Exception as exc:
        findings['error'] = f'{type(exc).__name__}: {exc}'; print('FAILED', findings['error'], flush=True)
        hb = link.heartbeat()
        if hb is not None and hb.armed and not land_sent:
            link.set_mode(LAND); land_sent = True
            wait(link, 30, lambda: not link.heartbeat().armed)
            step('emergency_land', armed=link.heartbeat().armed)
    finally:
        findings.update(commands=link.commands, stream_requests=link.stream_requests, acknowledgements=link.acknowledgements, modes_seen=link.modes_seen,
                        ekf_flag_history=link.flag_history, statustexts=link.statustexts(50),
                        armed_seen=armed_seen, counts=dict(link.counts))
        (out / 'findings.json').write_text(json.dumps(findings, indent=2, default=str) + '\n')
        print('FINDINGS', out / 'findings.json', flush=True)
        link.close()
    return 0 if findings['error'] is None else 2


if __name__ == '__main__':
    raise SystemExit(main())
