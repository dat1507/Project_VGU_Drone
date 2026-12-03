# ArduPilot SITL findings (MAVLink flight layer)

Plan: `docs/superpowers/plans/2026-12-03-mavlink-flight-layer.md`. Every value below is a measured value; nothing is assumed.

## Baseline tests (2026-12-03, before MAVLink work)
- Branch `feature/mavlink-flight-layer` cut from `feature/pso-gazebo-end-to-end` @ `7f97ea4`.
- Command: `python3 -m unittest discover -s pso_flight_demo/tests`
- Result: `Ran 462 tests ... OK (skipped=1)` — 461 passed, 0 failures, 0 errors, 1 skipped.
- This is the comparison baseline for Task 7.

## Planner regression fixtures
- Generated with `python scripts/research_benchmark.py plan --world <id> --scenario baseline --seeds <42|42|43>` (`.venv` + `PYTHONPATH=/usr/lib/python3/dist-packages`), output roots `runs/plan_regression_<id>_20261203_154545`.
- Fixtures: `tests/fixtures/planner_regression/{warehouse,obstacle,random8}.json`; test `pso_flight_demo/tests/test_planner_regression.py` passes under `/usr/bin/python3` (same hashes).
- Note: `.venv/bin/python` without that `PYTHONPATH` cannot import `sdformat14`, so the regression test must run with `python3` or the venv plus the `PYTHONPATH` above.

## pymavlink
- `python3 -c "import pymavlink"` works: version 2.4.50 from `~/.local/lib/python3.12/site-packages` (ArduPilot prereqs). Not installed in `.venv`.

## Task 5 — SITL smoke run 1 (2026-12-03, owner laptop)
Evidence: `runs/ardupilot_smoke_20261203_085608/findings.json` (+ owner-pasted terminal output).
- Gazebo: `gz sim -v4 -r iris_runway.sdf` with `GZ_SIM_SYSTEM_PLUGIN_PATH=~/ardupilot_gazebo/build`, `GZ_SIM_RESOURCE_PATH=~/ardupilot_gazebo/models:~/ardupilot_gazebo/worlds`.
- SITL: `sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console` (needs `source ~/.profile` in terminals opened before the last login: PATH to `Tools/autotest` and `~/venv-ardupilot` are set only in `~/.profile`).
- Exact arducopter command line: `/home/phuocdat/ardupilot/build/sitl/bin/arducopter --model JSON --speedup 1 --slave 0 --defaults /home/phuocdat/ardupilot/Tools/autotest/default_params/copter.parm,/home/phuocdat/ardupilot/Tools/autotest/default_params/gazebo-iris.parm --sim-address=127.0.0.1 -I0`
- MAVProxy: `mavproxy.py --retries 5 --out 127.0.0.1:14550 --master tcp:127.0.0.1:5760 --sitl 127.0.0.1:5501 --console`.
- Plugin: `ArduPilotPlugin`, `fdm_addr 127.0.0.1`, `fdm_port_in 9002` (`iris_with_ardupilot/model.sdf`). World name `iris_runway`; vehicle model `iris_with_gimbal`.
- `gz topic -l` (vehicle sensors): `/world/iris_runway/model/iris_with_gimbal/model/iris_with_standoffs/link/imu_link/sensor/imu_sensor/imu`, `/world/iris_runway/model/axes/link/link/sensor/navsat_sensor/navsat` (navsat is on the `axes` model, not the vehicle), gimbal camera `.../pitch_link/sensor/camera/{image,camera_info}`, `/world/iris_runway/pose/info`, `/world/iris_runway/dynamic_pose/info`, `/world/iris_runway/model/iris_with_gimbal/joint_state`, rotor `cmd_force` topics.
- Link `tcp:127.0.0.1:5762` (SERIAL1): vehicle sysid 1; pymavlink `target_component` = 0; COMMAND_LONG to component 0 was ACKed (MAV_CMD_REQUEST_MESSAGE → result 0).
- **Only HEARTBEAT streamed on 5762** (no LOCAL_POSITION_NED / EKF_STATUS_REPORT / GPS_RAW_INT in 90 s) → readiness codes `EKF_FLAGS, GPS_FIX, POSITION_STALE`; no flight command sent, vehicle never armed.
- Heartbeat custom_mode 0 (STABILIZE), system_status 3; SYS_STATUS PREARM_CHECK bit present/enabled/healthy.
- Params (read only): FS_GCS_ENABLE 0, FS_GCS_TIMEOUT 5, GUID_TIMEOUT 3, DISARM_DELAY 10, EK3_ENABLE 1, AHRS_EKF_TYPE 10. `WPNAV_*` and `SR*_*` names returned PARAM_ERROR in this build.
- GPS_GLOBAL_ORIGIN lat −353632621, lon 1491652374, alt 584000 mm; HOME_POSITION same lat/lon, alt 584190 mm, local z −0.19 m. STATUSTEXT: "EKF3 IMU0 is using GPS", "EKF3 IMU1 is using GPS".
- **Owner decision (2026-12-03):** worker and smoke request LOCAL_POSITION_NED(32), EKF_STATUS_REPORT(193), GPS_RAW_INT(24), SYS_STATUS(1) at 100 000 µs with MAV_CMD_SET_MESSAGE_INTERVAL, once each per link. Writes no parameter (D10 kept); not a flight command.

## Task 5 — SITL smoke run 2 (2026-12-03, with SET_MESSAGE_INTERVAL) — PASS
Evidence: `runs/ardupilot_smoke_20261203_090227/findings.json`; owner confirmed the Iris climbed and landed in Gazebo, no MAVProxy warnings.
- Stream rates on 5762 after the request: LOCAL_POSITION_NED 9.99 Hz, EKF_STATUS_REPORT 9.99 Hz, GPS_RAW_INT 9.99 Hz, SYS_STATUS 9.99 Hz, HEARTBEAT 2.0 Hz. All four SET_MESSAGE_INTERVAL ACKs = 0.
- Readiness reached with codes `[]`: EKF_STATUS_REPORT.flags **895** (required 63 present; CONST_POS_MODE 128 / GPS_GLITCH 1024 / ACCEL_ERROR 2048 absent → `ekf_ok` true; flags unchanged for the whole run), GPS_RAW_INT.fix_type **6** (RTK fixed, SITL), system_status 3, heartbeat custom_mode 0.
- Ground LOCAL_POSITION_NED = (0.0, 0.0, **−0.19**) = HOME_POSITION z; GPS_GLOBAL_ORIGIN unchanged from run 1 (lat −353632621, lon 1491652374, alt 584000 mm). No origin reset observed.
- DO_SET_MODE GUIDED: ACK 0, heartbeat custom_mode **4**. ARM: ACK 0, armed, STATUSTEXT "Arming motors". NAV_TAKEOFF 5 m: ACK 0, z −4.11 m after 6.12 s, hover z −5.18 m (= home −0.19 − 5 → takeoff altitude is relative to home). DO_SET_MODE LAND: ACK 0, custom_mode **9**, disarmed 19.9 s after the command, final z −0.19. Modes seen: 0 → 4 → 9.
- Other STATUSTEXT: "EKF3 IMU0/IMU1 MAG0 in-flight yaw alignment complete", "PrecLand: Failsafe Measures", "Disarming motors".
- Host: Ubuntu 24.04.5 LTS (kernel 7.0.0-43) with Gazebo Sim 8.15.0 → SITL + ardupilot_gazebo plugin works on 24.04 for this run (spec §8 [VERIFY]).

### Comparison with Task 2–4 assumptions
| Assumption | Measured | Action |
|---|---|---|
| ESTIMATOR_REQUIRED_FLAGS 63, forbidden 128/1024/2048 | 895 when ready, no forbidden bit | unchanged |
| GUIDED = 4, LAND = 9 | 4, 9 | unchanged |
| DO_SET_MODE/ARM/TAKEOFF ACK 0 on success | 0, 0, 0 | unchanged |
| GPS fix ≥ 3 | 6 | unchanged |
| Position age ≤ 0.3 s | 10 Hz after SET_MESSAGE_INTERVAL | stream request added (owner-approved) |
| Takeoff altitude = −target NED z (EKF z = 0 on ground) | ground EKF z = −0.19, altitude is above home | **fixed**: altitude = ground EKF z (at readiness) − target NED z; test `test_takeoff_altitude_is_relative_to_ground_not_ekf_origin` RED→GREEN |

### Spec §8 [VERIFY] items after this run
- EKF origin/home reset detection: no MAVLink reset counter used; not observed in this run. Detection relies on `AnchorMonitor` (EKF vs Gazebo ground truth, 0.5 m). Still **unverified** whether ArduPilot emits a distinct message on origin reset.
- Position-target expiry: `GUID_TIMEOUT` = 3 s (read). Worker re-sends position targets at ~20 Hz in follow/hover; timeout behaviour itself **not measured**.
- GCS failsafe: `FS_GCS_ENABLE` = 0 (disabled), `FS_GCS_TIMEOUT` = 5. With these defaults the vehicle does not react to loss of the companion heartbeat; worker-side loss handling is the only reaction in SITL. Not changed (D10). Relevant for hardware later.
- 0.2 m/s / 0.25 m tracking limits: not applicable to this worker (it uses px4_worker gates, not RouteTracker); flight speed/accuracy measured in Task 8.
- Ubuntu 24.04: works (above).

## Task 6 — pre-existing test order dependence (owner: record, do not fix)
- `pso_flight_demo.tests.test_raw_pso_gazebo.SafetyTests.test_installed_transport_properties_and_isolated_cli_request_with_fake_node` fails with `TypeError: No message class registered for 'gz.msgs.Model'` when run alone or as `python3 -m unittest pso_flight_demo.tests.test_ardupilot_adapter pso_flight_demo.tests.test_raw_pso_gazebo pso_flight_demo.tests.test_session_launcher` (plan Task 6 Step 4). It fails identically at `be29312` (before Task 6). It passes under `python3 -m unittest discover -s pso_flight_demo/tests` (501 tests OK, 1 skipped, after Task 6), where another module imports `gz.msgs10.model_pb2` first.

## Task 8 — warehouse trial 1 (2026-12-03) — FAIL (readiness)
Evidence: `runs/ardupilot_warehouse_20261203_161409/`.
- `doctor --ardupilot` → ready true. Gazebo + `pso_iris` spawn + IMU sensor preflight PASS; standalone `arducopter` listened on TCP 5760 (SERIAL0) and the worker connected (no MAVProxy needed); arducopter log ends with "Closed connection on SERIAL0" at worker exit.
- Both algorithms: `45 s readiness deadline: ['EKF_FLAGS', 'GPS_FIX', 'POSITION_STALE']`; STATUSTEXT "GPS 1: detected u-blox", "EKF3 IMU0/IMU1 origin set", "EKF3 IMU0/IMU1 is using GPS". No flight command was sent; vehicle never armed.
- The four SET_MESSAGE_INTERVAL requests were sent ~0.3 s after connecting, before the first heartbeat (first readiness log showed NOT_STANDBY = still booting); all were ACKed 0, yet no LOCAL_POSITION_NED / EKF_STATUS_REPORT / GPS_RAW_INT ever arrived. In smoke run 2 the same requests, sent long after boot, worked.
- Hypothesis (**unverified**): requests made during boot are reset when ArduPilot finishes initialising. Fix: the worker now sends the four requests once, only after the first vehicle heartbeat with system_status STANDBY (3). Test `test_streams_requested_once_after_boot` RED (reproduced the 45 s readiness failure) → GREEN.

## Task 8 — warehouse trial 2 (2026-12-03) — FAIL (arm rejected)
Evidence: `runs/ardupilot_warehouse_20261203_162154/`.
- Stream fix confirmed: readiness passed, DO_SET_MODE GUIDED confirmed (both algorithms).
- ARM: `MAV_RESULT 4` with STATUSTEXT `Arm: Accels inconsistent`. Worker sent ARM once, no retry, no takeoff, vehicle never armed (commands: DO_SET_MODE 4, ARM).
- ArduPilot source (`~/ardupilot` @ da4c6314): `AP_Arming.cpp:114` `AP_ARMING_IMU_CONSISTENCY_CHECK_TIME_MS 10000` — accelerometers must have been consistent for 10 s; ARM came seconds after boot. `GCS.cpp:650-658` + `AP_Arming_Copter.cpp:8-12`: SYS_STATUS `MAV_SYS_STATUS_PREARM_CHECK` health bit = `AP_Notify::flags.pre_arm_check`, i.e. set only when ArduPilot's own pre-arm checks pass (or armed). Smoke run 2 measured that bit healthy before arming.
- Not yet changed: awaiting owner decision on adding a PREARM readiness gate.
- **Owner decision (2026-12-03): PREARM readiness gate added.** `readiness()` now also requires `prearm_ok` (code `PREARM`, after `GPS_FIX`): SYS_STATUS fresher than 1.5 s with PREARM_CHECK present+enabled+healthy (`MavlinkLink.prearm_ok()`). Stricter gate only; the 45 s readiness deadline and all other thresholds are unchanged; no ArduPilot parameter changed. Tests RED→GREEN: `test_readiness`, `test_readiness_order_and_missing_values`, `test_prearm_ok_from_sys_status_health_bit`, `test_waits_for_ardupilot_prearm_before_guided`, `test_prearm_never_passes_fails_without_commands`; suite 512 OK (1 skipped).

## Task 8 — SITL baseline results (ArduPilot SITL + Gazebo Harmonic; NOT real-flight evidence)
`max_target_error_m` includes on-ground samples before takeoff (distance from the parked vehicle to route[0]), as in px4_worker; route-tracking quality is the cross-track columns.

| World | Algorithm | Result | Waypoints arrived | Max arrival world error (m) | Cross-track RMS / max (m) | Goal hover error (m) | max_target_error_m | Evidence |
|---|---|---|---|---|---|---|---|---|
| warehouse | standard | PASS (LANDED_AFTER_ROUTE) | 17/17 | 0.164 | 0.072 / 0.188 | 0.036 | 3.005 | `runs/ardupilot_warehouse_20261203_162601` |
| warehouse | enhanced | PASS (LANDED_AFTER_ROUTE) | 17/17 | 0.161 | 0.033 / 0.103 | 0.055 | 3.005 | `runs/ardupilot_warehouse_20261203_162601` |
| obstacle | standard | PASS (LANDED_AFTER_ROUTE) | 17/17 | 0.175 | 0.055 / 0.126 | 0.031 | 2.305 | `runs/ardupilot_obstacle_20261203_163003` |
| obstacle | enhanced | PASS (LANDED_AFTER_ROUTE) | 17/17 | 0.180 | 0.047 / 0.123 | 0.021 | 2.305 | `runs/ardupilot_obstacle_20261203_163003` |
| random8 | standard | PASS (LANDED_AFTER_ROUTE) | 5/5 | 0.158 | 0.113 / 0.271 | 0.036 | 5.042 | `runs/ardupilot_random8_20261203_163248` |
| random8 | enhanced | PASS (LANDED_AFTER_ROUTE) | 5/5 | 0.150 | 0.060 / 0.131 | 0.082 | 5.000 | `runs/ardupilot_random8_20261203_163248` |

Warehouse timing (worker wall clock): readiness incl. PREARM ≈ 13.1 s; takeoff ≈ 6 s; route ≈ 25 s; landing+disarm ≈ 15–16 s. Commands each run: DO_SET_MODE 4, ARM, NAV_TAKEOFF, DO_SET_MODE 9 (once each). Last telemetry row landed=True, armed=False.

All six runs: `--scenario baseline --mode ardupilot --algorithms both --headless`, one try each after the PREARM gate; same four commands sent once each; readiness incl. PREARM ≈ 13.1–13.2 s. The 0.30 m world-arrival gate and 0.18 m estimator gate were not changed. Headless runs produce no GUI screenshots, so `audit_visual_comparison.py` / `audit_random8_evidence.py` (which require planned-comparison screenshots) were not run on them.
