"""ArduPilot (SITL) GUIDED-mode executor over MAVLink.

Replaces px4_worker for ``--mode ardupilot``. Keeps px4_worker's safety gates
and thresholds (arrival 0.18 m estimator + 0.30 m world, stale telemetry 1.5 s,
ground truth 1.0 s in flight / 0.3 s at readiness, readiness 45 s, stall 20 s,
landing 40 s) and its output files. Every mode/arm/takeoff/land command is sent
once and never retried. A SITL success is not evidence of real-flight readiness.

``config['follow']``: ``waypoint`` (default; one target per route vertex) or
``carrot`` (O3b): after reaching route[0] a CarrotTarget slides along the same
certified polyline at ``carrot_speed_mps`` with lead ``carrot_lead_m``; no
per-vertex arrival gate; hover when the carrot has finished and the unchanged
goal arrival gate holds; the stall gate watches carrot progress (>= 0.03 m in 20 s).
"""
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

from .carrot import CarrotTarget
from .ardupilot_safety import MAV_STATE_STANDBY, AnchorMonitor, ekf_ok, readiness
from .frames import enu_to_ned, ned_to_enu
from .geometry import AABB, FlightEnvironment
from .safety import Freshness, mode_confirmed

GUIDED = 4
LAND = 9
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_NAV_TAKEOFF = 22
MAV_RESULT_ACCEPTED = 0
MAV_RESULT_IN_PROGRESS = 5

READINESS_S = 45.0
STALE_S = 1.5
TRUTH_FLIGHT_S = 1.0
POSITION_FRESH_S = 0.3
ARM_TIMEOUT_S = 10.0
TAKEOFF_AIRBORNE_S = 8.0
AIRBORNE_RISE_M = 0.15
STALL_S = 20.0
LANDING_S = 40.0
EMERGENCY_LAND_S = 15.0
ARRIVAL_ESTIMATOR_M = 0.18
ARRIVAL_WORLD_M = 0.30
HOVER_SIM_S = 2.0
LOOP_S = 0.025


def _cross_track(route, flown):
    a = route[:-1]; d = np.diff(route, axis=0); den = np.maximum(np.sum(d * d, axis=1), 1e-12)
    fraction = np.clip(np.sum((flown[:, None] - a) * d, axis=2) / den, 0, 1)
    return np.linalg.norm(flown[:, None] - (a + fraction[:, :, None] * d), axis=2).min(1)


def execute(config, link, truth, clock=time.monotonic, sleep=time.sleep):
    out = Path(config['output'])
    route = np.array(config['route'], float)
    records = []; events = []; arrivals = []
    boxes = [AABB(**b) for b in config['obstacles']]
    collision_env = FlightEnvironment(boxes, [config['bounds'][0][0], config['bounds'][0][1], config['floor_z'] - .5],
                                      config['bounds'][1], config['radius'], 0.)
    freshness = Freshness()
    started = clock(); state = 'readiness'; last_state = None; state_wall = started
    success = False; route_completed = False; takeoff_observed = False; armed = False
    failure = None; failed_at = None; anchor = None; ground_z = None; ground_ned_z = None; index = 0; hold_since = None
    flight_started = None; best = math.inf; progress_at = started; last_log = -math.inf
    sent_at = {}; land_sent = False; land_confirmed = False
    previous_point = None; recorded = {}
    track_file = (out / 'measured_track.jsonl').open('a'); track_at = -math.inf
    follow = config.get('follow', 'waypoint')
    if follow not in ('waypoint', 'carrot'):
        raise ValueError(f'Unknown follow mode {follow!r}')
    carrot_speed = float(config.get('carrot_speed_mps', 1.0)); carrot_lead = float(config.get('carrot_lead_m', 1.5))
    carrot = None; carrot_sim = None; carrot_best = -math.inf

    def status_snapshot(now, **extra):
        payload = dict(state=state, utc=datetime.now(timezone.utc).isoformat(), wall_s=now - started,
                       waypoint=index, **extra)
        (out / 'flight_status.json').write_text(json.dumps(payload, indent=2))
        return payload

    def send_mode(mode_id, now):
        nonlocal land_sent
        link.set_mode(mode_id); sent_at[(MAV_CMD_DO_SET_MODE, mode_id)] = now
        if mode_id == LAND:
            land_sent = True
        print(f'COMMAND DO_SET_MODE {mode_id}', flush=True)

    def record_fresh(now):
        """Feed new position/truth samples to Freshness (source time must progress)."""
        item = link.latest.get('LOCAL_POSITION_NED')
        if item and recorded.get('position') != item[0]:
            freshness.record('position', int(item[1].time_boot_ms) * 1000 + 1, item[0]); recorded['position'] = item[0]
        t = truth()
        if t and recorded.get('truth') != t['wall']:
            freshness.record('truth', int(t['sim'] * 1e6), t['wall']); recorded['truth'] = t['wall']
        return t

    try:
        while clock() - started < config['timeout'] + READINESS_S:
            link.pump(); link.heartbeat_if_due(); now = clock()
            if state != last_state:
                events.append(status_snapshot(now)); print(f'STATE_CHANGE {last_state} -> {state}', flush=True)
                last_state = state
            t = record_fresh(now)
            hb = link.heartbeat(); position = link.local_position()
            if not link.stream_requests and hb is not None and hb.system_status == MAV_STATE_STANDBY:
                # Once, after boot: requests sent while SITL was still booting were ACKed but
                # never produced streams (measured 2026-12-03, docs/ardupilot_sitl_findings.md).
                link.request_streams(); print('STREAMS requested (SET_MESSAGE_INTERVAL)', flush=True)
            if hb is not None:
                armed = hb.armed
            if state == 'readiness':
                checks = dict(heartbeat_age=None if hb is None else now - hb.received,
                              system_status=None if hb is None else hb.system_status,
                              armed=None if hb is None else hb.armed, ekf_flags=link.ekf_flags(), gps_fix=link.gps_fix(),
                              prearm_ok=link.prearm_ok(),
                              position_age=None if position is None else now - position[3],
                              truth_age=None if not t else now - t['wall'])
                codes = readiness(checks)
                if now - started > READINESS_S:
                    raise TimeoutError(f'45 s readiness deadline: {codes} {link.statustexts()}')
                if now - last_log > 2:
                    status_snapshot(now, blocking=codes); print(f'STATE readiness {codes}', flush=True); last_log = now
                if codes:
                    sleep(LOOP_S); continue
                ekf = np.array(position[:3])
                anchor = AnchorMonitor(ekf - enu_to_ned(t['point']))
                ground_z = float(t['point'][2]); ground_ned_z = float(ekf[2])
                (out / 'anchor.json').write_text(json.dumps(dict(
                    gazebo_enu=np.asarray(t['point']).tolist(), ardupilot_ned=ekf.tolist(),
                    offset=anchor.offset_ned.tolist(), gazebo_sim_time=t['sim'],
                    source='gazebo_groundtruth_and_ardupilot_local_position_ned'), indent=2))
                send_mode(GUIDED, now); state = 'mode'; state_wall = now
                sleep(LOOP_S); continue

            # --- every state after readiness: freshness, estimator, anchor, envelope ---
            if hb is None or now - hb.received > STALE_S:
                raise RuntimeError('HEARTBEAT_STALE: lost vehicle heartbeat')
            try:
                freshness.check(['position'], now, STALE_S, STALE_S)
                freshness.check(['truth'], now, TRUTH_FLIGHT_S, TRUTH_FLIGHT_S)
            except ValueError as exc:
                raise RuntimeError(f'STALE telemetry: {exc}') from None
            if not ekf_ok(link.ekf_flags()):
                raise RuntimeError(f'EKF_FLAGS invalid: {link.ekf_flags()}')
            ekf = np.array(position[:3])
            if now - position[3] <= POSITION_FRESH_S:
                # Compare only near-simultaneous samples; older EKF data is the STALE gate's job.
                anchor.check(ekf, t['point'])
            truth_point = np.asarray(t['point'], float)
            actual_enu = ned_to_enu(ekf - anchor.offset_ned)
            airborne = bool(truth_point[2] - ground_z >= AIRBORNE_RISE_M)
            takeoff_observed = takeoff_observed or (armed and airborne)
            carrot_active = carrot is not None and state == 'follow'
            if carrot_active:
                target_enu = carrot.update(actual_enu, t['sim'] - carrot_sim); carrot_sim = t['sim']
                index = carrot.next_index
            else:
                target_enu = route[min(index, len(route) - 1)]
            distance = float(np.linalg.norm(actual_enu - target_enu))
            if now - track_at > .3:
                track_file.write(json.dumps(dict(point=actual_enu.tolist(), source='ardupilot_local_position_anchored_enu',
                                                 time_boot_ms=int(link.latest['LOCAL_POSITION_NED'][1].time_boot_ms))) + '\n')
                track_file.flush(); track_at = now
            if previous_point is not None and collision_env.collision_mask([previous_point, truth_point])[0]:
                raise RuntimeError('Measured vehicle envelope intersects obstacle AABB/bounds')
            previous_point = truth_point.copy()
            records.append(dict(wall_s=now - started, sim_s=t['sim'], state=state, waypoint=index, armed=armed,
                                landed=not airborne, nav_state=hb.custom_mode,
                                x_enu_m=float(truth_point[0]), y_enu_m=float(truth_point[1]), z_enu_m=float(truth_point[2]),
                                estimator_x=float(actual_enu[0]), estimator_y=float(actual_enu[1]),
                                estimator_z=float(actual_enu[2]), target_x=float(target_enu[0]),
                                target_y=float(target_enu[1]), target_z=float(target_enu[2]), target_error_m=distance,
                                carrot_s_m=float(carrot.progress_m) if carrot_active else -1.0))

            if state == 'mode':
                ack = link.ack(MAV_CMD_DO_SET_MODE, sent_at[(MAV_CMD_DO_SET_MODE, GUIDED)])
                if mode_confirmed(ack, hb.custom_mode, GUIDED, now - state_wall):
                    link.arm(); sent_at[MAV_CMD_COMPONENT_ARM_DISARM] = now; print('COMMAND ARM', flush=True)
                    state = 'arm'; state_wall = now
            elif state == 'arm':
                ack = link.ack(MAV_CMD_COMPONENT_ARM_DISARM, sent_at[MAV_CMD_COMPONENT_ARM_DISARM])
                if ack not in (None, MAV_RESULT_ACCEPTED, MAV_RESULT_IN_PROGRESS):
                    raise RuntimeError(f'Arm rejected (MAV_RESULT {ack}): {" | ".join(link.statustexts())}')
                if ack == MAV_RESULT_ACCEPTED and armed:
                    # NAV_TAKEOFF altitude is above home (set at arming, on the ground); SITL measured
                    # LOCAL_POSITION_NED.z = HOME z = -0.19 m on the ground, not 0 (docs/ardupilot_sitl_findings.md).
                    altitude = ground_ned_z - float((anchor.offset_ned + enu_to_ned(route[0]))[2])
                    link.takeoff(altitude); sent_at[MAV_CMD_NAV_TAKEOFF] = now
                    print(f'COMMAND TAKEOFF {altitude:.3f} m', flush=True)
                    state = 'takeoff'; state_wall = now; flight_started = now; progress_at = now; best = math.inf
                elif now - state_wall > ARM_TIMEOUT_S:
                    raise TimeoutError(f'Arming acceptance timeout: {" | ".join(link.statustexts())}')
            elif state in ('takeoff', 'follow', 'hover'):
                if not armed:
                    raise RuntimeError('Disarmed before route completion')
                if hb.custom_mode != GUIDED:
                    raise RuntimeError(f'ArduPilot left GUIDED (custom_mode {hb.custom_mode})')
                if now - flight_started > config['timeout']:
                    raise TimeoutError('Flight deadline exceeded')
                if carrot_active:
                    if carrot.progress_m > carrot_best + .03:
                        carrot_best = carrot.progress_m; progress_at = now
                    if now - progress_at > STALL_S:
                        raise TimeoutError('Vehicle stalled: carrot progress below 0.03 m in 20 s')
                    goal = route[-1]
                    arrived = (carrot.finished and float(np.linalg.norm(actual_enu - goal)) < ARRIVAL_ESTIMATOR_M
                               and float(np.linalg.norm(truth_point - goal)) < ARRIVAL_WORLD_M)
                else:
                    if distance < best - .03:
                        best = distance; progress_at = now
                    if now - progress_at > STALL_S:
                        raise TimeoutError('Vehicle stalled approaching waypoint')
                    arrived = distance < ARRIVAL_ESTIMATOR_M and float(np.linalg.norm(truth_point - target_enu)) < ARRIVAL_WORLD_M
                if state == 'takeoff':
                    ack = link.ack(MAV_CMD_NAV_TAKEOFF, sent_at[MAV_CMD_NAV_TAKEOFF])
                    if ack not in (None, MAV_RESULT_ACCEPTED, MAV_RESULT_IN_PROGRESS):
                        raise RuntimeError(f'Takeoff rejected (MAV_RESULT {ack}): {" | ".join(link.statustexts())}')
                    if not airborne and now - state_wall > TAKEOFF_AIRBORNE_S:
                        raise TimeoutError('TAKEOFF_NOT_AIRBORNE: ground truth did not rise 0.15 m within 8 s')
                if state in ('takeoff', 'follow') and arrived:
                    arrivals.append(dict(index=index, sim_s=t['sim'], actual_enu=truth_point.tolist(),
                                         target_enu=target_enu.tolist(), estimator_error_m=distance,
                                         world_error_m=float(np.linalg.norm(truth_point - target_enu))))
                    print(f'WAYPOINT_ARRIVED {index}/{len(route) - 1} error={arrivals[-1]["world_error_m"]:.3f} m', flush=True)
                    if index == len(route) - 1:
                        state = 'hover'; hold_since = t['sim']; route_completed = True
                    elif follow == 'carrot':
                        carrot = CarrotTarget(route, carrot_speed, carrot_lead); carrot_sim = t['sim']
                        carrot_best = carrot.progress_m; index = carrot.next_index; progress_at = now; state = 'follow'
                    else:
                        index += 1; best = math.inf; progress_at = now; state = 'follow'
                if state in ('follow', 'hover'):
                    if carrot is not None and state == 'follow':
                        command_enu = carrot.point_at(carrot.progress_m)
                    else:
                        command_enu = route[min(index, len(route) - 1)]
                    link.send_position_ned(anchor.offset_ned + enu_to_ned(command_enu))
                if state == 'hover' and t['sim'] - hold_since > HOVER_SIM_S:
                    send_mode(LAND, now); state = 'landing'; state_wall = now
            elif state == 'landing':
                if not land_confirmed:
                    ack = link.ack(MAV_CMD_DO_SET_MODE, sent_at[(MAV_CMD_DO_SET_MODE, LAND)])
                    land_confirmed = mode_confirmed(ack, hb.custom_mode, LAND, now - state_wall)
                if land_confirmed and not armed and not airborne:
                    success = route_completed
                    events.append(status_snapshot(now, landed=True, armed=False, completed=success))
                    break
                if now - state_wall > LANDING_S:
                    raise TimeoutError('Landing/disarm not confirmed')
            if now - last_log > 2:
                status_snapshot(now, armed=armed, custom_mode=hb.custom_mode, actual_enu=truth_point.tolist(),
                                target_error_m=distance)
                print(f'STATE {state} waypoint {index}/{len(route) - 1} target_error={distance:.3f} sim={t["sim"]:.3f}',
                      flush=True); last_log = now
            sleep(LOOP_S)
        if not success:
            raise TimeoutError('Total execution deadline exceeded')
    except Exception as exc:
        failure = f'{type(exc).__name__}: {exc}'; failed_at = clock(); print('FAILED', failure, flush=True)
        if armed and not land_sent:
            send_mode(LAND, clock())
            deadline = clock() + EMERGENCY_LAND_S
            while clock() < deadline:
                link.pump(); link.heartbeat_if_due()
                hb = link.heartbeat()
                if hb is not None and not hb.armed and clock() - hb.received < STALE_S:
                    break
                sleep(LOOP_S)
    finally:
        track_file.close()
        result = dict(mode='ardupilot', firmware='ArduPilot SITL', success=success, route_completed=route_completed,
                      status='LANDED_AFTER_ROUTE' if success else 'FAILED', error=failure, failed_at=failed_at,
                      measured_samples=len(records), commands=list(link.commands),
                      acknowledgements=list(link.acknowledgements), events=events, waypoint_arrivals=arrivals,
                      takeoff_observed=takeoff_observed, statustexts=link.statustexts(20),
                      stream_requests=list(link.stream_requests), follow=follow,
                      carrot_speed_mps=carrot_speed if follow == 'carrot' else None,
                      carrot_lead_m=carrot_lead if follow == 'carrot' else None)
        if records:
            with (out / 'telemetry.csv').open('w') as f:
                writer = csv.DictWriter(f, fieldnames=list(records[0])); writer.writeheader(); writer.writerows(records)
            points = np.array([[r[k] for k in ('x_enu_m', 'y_enu_m', 'z_enu_m')] for r in records])
            result['actual_traveled_m'] = float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())
            result['max_target_error_m'] = max(r['target_error_m'] for r in records)
            route_records = [r for r in records if r['state'] in ('follow', 'hover') and r['waypoint'] > 0]
            if route_records:
                flown = np.array([[r[k] for k in ('x_enu_m', 'y_enu_m', 'z_enu_m')] for r in route_records])
                result['actual_route_traveled_m'] = float(np.linalg.norm(np.diff(flown, axis=0), axis=1).sum())
                errors = _cross_track(route, flown)
                result['route_cross_track_rms_m'] = float(np.sqrt(np.mean(errors ** 2)))
                result['route_cross_track_max_m'] = float(errors.max())
            hovering = [r for r in records if r['state'] == 'hover']
            if hovering:
                result['goal_hover_enu'] = [hovering[-1][k] for k in ('x_enu_m', 'y_enu_m', 'z_enu_m')]
                result['goal_error_m'] = float(np.linalg.norm(np.array(result['goal_hover_enu']) - route[-1]))
        status_snapshot(clock(), success=success, error=failure, route_completed=route_completed)
        (out / 'execution.json').write_text(json.dumps(result, indent=2, allow_nan=False))
    return result


def check_imports():
    import importlib
    modules = {name: str(importlib.import_module(name).__file__)
               for name in ('numpy', 'pymavlink.mavutil', 'gz.transport13', 'gz.msgs10.pose_v_pb2')}
    return dict(ready=True, executable=sys.executable, prefix=sys.prefix, modules=modules)


def main():
    if sys.argv[1:] == ['--check-runtime']:
        print(json.dumps(check_imports(), indent=2))
        return 0
    config = json.loads(Path(sys.argv[1]).read_text())
    from .groundtruth import GazeboPoseObserver
    from .mavlink_link import MavlinkLink
    observer = GazeboPoseObserver(config['world'], config['model']); link = None

    def truth():
        with observer.lock:
            sample = observer.samples[-1] if observer.samples else None
        if sample is None:
            return None
        return dict(wall=sample['received_monotonic'], sim=sample['native_timestamp_us'] * 1e-6,
                    point=np.array(sample['position_enu'], float))
    try:
        observer.start()
        link = MavlinkLink.open(config['link'])  # loopback only: no hardware confirmation is ever passed here
        result = execute(config, link, truth)
    except Exception as exc:
        result = dict(mode='ardupilot', firmware='ArduPilot SITL', success=False, error=f'{type(exc).__name__}: {exc}')
        (Path(config['output']) / 'execution.json').write_text(json.dumps(result, indent=2))
        print(result, flush=True)
    finally:
        if link is not None:
            link.close()
        observer.finish()
    return 0 if result['success'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
