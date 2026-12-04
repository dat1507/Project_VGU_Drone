# PSO drone simulation

Active three-world suite: **Warehouse / Obstacle / Random 8 Obstacles**. [Vietnamese reproduction guide](THREE_WORLD_SIMULATION_GUIDE_VI.md), [avoidance validation](RANDOM8_AVOIDANCE_VALIDATION_REPORT.md), [central manifest](config/research_worlds.json). Legacy Sparse and Dense 90 evidence is preserved outside the active suite.

Plan Standard and Enhanced PSO routes from arbitrary Gazebo world ENU coordinates, then demonstrate them sequentially as visible Gazebo replay or measured PX4 SITL flight. Original LUT research scripts and legacy flight commands remain available. The planner has no dependency on ROS or a flight controller.

Run commands from the repository root. `python3 -m pso_flight_demo doctor` reports the current installation and desktop socket connectivity. Tested with Ubuntu 24.04, Python 3.12, Gazebo Harmonic 8.15, ROS 2 Jazzy and the installed PX4 1.18 development build. The new planner/replay uses NumPy and installed Gazebo `sdformat14`, `transport13`, `msgs10` Python bindings; SciPy is only needed by the original research scripts. The existing `.venv/bin/python` runs those original scripts and tests. The host's system SciPy and user NumPy are incompatible; this application does not import that SciPy.

## Run the visible demonstration

The warehouse contains walls up to 2 m. These verified endpoints are model-origin coordinates in metres, East/North/Up:

```bash
python3 -m pso_flight_demo demo \
  --world "$PWD/simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf" \
  --start -6 -4 3.2 --goal 6 4 3.2 \
  --algorithms both --path auto --mode replay --gui --seed 42
```

Use `--algorithms standard` or `--algorithms enhanced` independently. Planned overlays are cyan (Standard) and magenta (Enhanced); replay vehicle colors are separate from the route legend. Terminal progress labels each algorithm. `--markers` adds the selected polyline; `--screenshots` captures the Gazebo window through XWayland. `--speed 3 --fps 8 --hold 2` controls interpolation and endpoint holds. Replay includes every original vertex and executes sampled cubic output as straight segments. Its quadrotor is a kinematic visual with no collision geometry; it is intentionally able to pass through walls. It never represents PX4 flight.

Each run starts an owned, isolated Gazebo server, runs one algorithm, shuts it down, and starts a fresh simulation for the next algorithm. Existing Gazebo/PX4/DDS sessions are left running. It does not attach to an arbitrary existing instance. Readiness uses service discovery; every replay pose is confirmed using the simulator pose stream. A persistent request-only client avoids blocking transport callback threads. Missing Physics/UserCommands/SceneBroadcaster plugins are added to a generated runtime copy; original SDF is preserved.

## Plan and compare

```bash
python3 -m pso_flight_demo plan \
  --world worlds/empty.sdf --start 0 0 2 --goal 3 2 3 \
  --algorithms both --path auto --seed 42 --output runs/my_plan
python3 -m pso_flight_demo compare runs/my_plan
```

`--output` must name a new directory. Without it a unique UTC/UUID run directory is created beneath ignored `runs/`. Plan and demo accept the same world, endpoint, seed, particle and collision options. Full help: `python3 -m pso_flight_demo demo --help` or `plan --help`. Legacy `plan --anchor ... --sdf ...` continues to use the original anchor-based interface.

Default comparable budgets are 100 particles, 200 iterations, 15 intermediate waypoints, c1=c2=2, binary collision penalty 10000, and jitter 2.5 m. Standard inertia is 0.7; Enhanced is `0.9 - 0.5*t/T`. Zero velocities, RNG ordering, best-update ordering and clipping match the preserved research implementation exactly; regression tests compare both RNG histories and particle coordinates. No new search heuristic replaces either algorithm. Warehouse bounds, safety inflation and jitter scaling are explicitly adaptations of the research environment. Use `--jitter`, `--swarm`, `--iterations`, `--waypoints` to set an explicit comparable experiment.

`--path auto` prefers a feasible smoothed polyline, then feasible raw, and records failure if neither is feasible. `--path raw` and `--path smoothed` select explicitly and still validate. Raw and smoothed collisions and lengths are always saved independently. With the verified warehouse endpoints and seed 42 at default jitter, Enhanced's raw route is feasible and its spline is not; auto correctly falls back to raw. A sampled-polyline certificate does not certify a reconstructed continuous cubic.

## Collision-tolerant demonstration

This diagnostic deliberately initializes an unchanging straight line through a wall (`--jitter 0`). It is exported as infeasible and replay still completes:

```bash
python3 -m pso_flight_demo demo \
  --world simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf \
  --start -3 -3 1.5 --goal 3 -3 1.5 \
  --algorithms both --jitter 0 --path raw \
  --mode replay --allow-collisions --gui --seed 42
```

PX4 refuses an infeasible route or the collision-tolerant option. `--mode auto --fallback replay` explicitly permits fallback and retains `px4_attempt` diagnostics beside the actual replay result. The default fallback is `none`; a replay never changes `px4_flight` to true.

## PX4 physics flight

For the tested virtualenv workflow, failure diagnosis, live DDS checks and safe cleanup, see [the Vietnamese PX4 SITL guide](PX4_SITL_GUIDE_VI.md). The ROS worker uses an explicit system interpreter and preflight dependency check; the outer planner/replay interpreter remains in your activated environment. `python3 -m pso_flight_demo doctor --px4` checks that actual worker runtime.

The installed PX4 build, X500 models, MicroXRCEAgent and matching workspace `px4_msgs` are reused. The adapter sources the ROS workspaces in its own child process, so the outer terminal need not be sourced. Verified warehouse command:

```bash
python3 -m pso_flight_demo demo \
  --world simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf \
  --start -6 -4 3.2 --goal 6 4 3.2 \
  --algorithms both --jitter .4 --path raw \
  --mode px4 --gui --screenshots --px4-timeout 130 --seed 42
```

Jitter .4 is an explicit flight demonstration parameter; both algorithms still use the same full computational budget. It produces shorter routes than the default 2.5 m initialization. A separate fully measured Enhanced flight was also verified in the empty world with default jitter, A=(0,0,2), B=(2,1,2).

The adapter adds sensor plugins and a navigation reference only to `sitl_world.sdf`, removes the passive source X500 from that copy, and spawns its own physics X500 at A's XY coordinates. It validates the spawn/takeoff column. It launches its own PX4 executable with a separate writable rootfs, a nonzero instance, loopback GCS heartbeat, an ephemeral DDS agent port, a random DDS domain, and namespace `pso_sitl`. No preflight checks are disabled. All owned PIDs and process exit codes are recorded; cleanup signals only owned process groups.

Readiness requires fresh valid estimator position and odometry, a disarmed/landed vehicle, preflight checks, synchronized DDS timestamps, advancing messages, fresh Gazebo truth and the expected SITL system ID. A measured ground-truth/estimator anchor accounts for ENU→NED orientation and local translation. EKF resets invalidate it. Heartbeat/setpoints precede Offboard request; command acknowledgements and observed mode/arming must agree. Actual position confirms waypoint arrival. Watchdogs catch stalls, timeouts, stale odometry, unexpected landing, mode exit, failsafe and conservative obstacle-envelope intersection. Goal hover precedes accepted landing, landed detection and disarming. Target error and path cross-track error are different metrics; full flight distance includes takeoff/landing, while route distance is reported separately.

`--px4-root` overrides `~/PX4-Autopilot`. Environment overrides: `PSO_PX4_ROOT`, `PSO_ROS_SETUP` (default `/opt/ros/jazzy/setup.bash`) and `PSO_PX4_ROS_SETUP` (default `~/ros2_px4_ws/install/setup.bash`). Gazebo resource search uses `--resource-path` (repeatable), source world directory, `GZ_SIM_RESOURCE_PATH` and the selected PX4 model directory. Headless replay does not need ROS, DDS or PX4 executable startup.

## SDF support and bounds

One named SDF world, zero-heading ENU and downward Z gravity are required. Installed libsdformat resolves nested models, explicit `relative_to` frames, link/collision poses and local included resources. Static boxes, spheres and cylinders become conservative world AABBs; rotations are retained when enclosing transformed geometry. OBJ and ASCII/binary STL collision meshes are enclosed after scale/pose; submesh selection and other mesh formats fail with diagnostics. Horizontal upward planes define an infinite floor. Sloping planes, actors, dynamic obstacles other than the execution X500, heightmaps and unsupported shapes fail closed. Unsupported geometry is never assumed free. Remote Fuel downloading and animated obstacle planning are not implemented.

The warehouse's four walls determine XY limits, inset by radius+margin. Other worlds default to the A/B bounding box plus 5 m on each axis, clamped above the floor. This is a search domain, not a discovered property boundary. Override with `--bounds XMIN YMIN ZMIN XMAX YMAX ZMAX`. Defaults are vehicle radius .60 m and extra margin .25 m. Start/goal must be finite, distinct, within bounds and clear of inflated obstacles; intentional obstacle intersection is allowed only with `--allow-collisions`. Placement through a floor remains invalid. All straight segments use continuous slab intersection, including touching. AABBs can reject valid routes around curved or rotated geometry; diagnostics explicitly record approximations.

## Headless and manual desktop verification

```bash
python3 -m pso_flight_demo demo \
  --world worlds/empty.sdf --start 0 0 2 --goal 3 2 3 \
  --algorithms both --mode replay --headless --seed 42
PSO_GAZEBO_TEST=1 python3 -m unittest pso_flight_demo.tests.test_end_to_end.RealGazeboTests -v
python3 -m unittest discover -s pso_flight_demo/tests -v
.venv/bin/python -m unittest discover -s tests -v
```

`--headless` is also the default if `--gui` is absent. If an agent cannot access desktop sockets, run the same demo command with `--gui` in an unrestricted Ubuntu Desktop terminal. No planner or controller logic changes are required. This session's X11/Wayland socket checks and Gazebo GUI window captures succeeded. GUI uses XWayland (`QT_QPA_PLATFORM=xcb`) because whole-desktop screenshots under Wayland may be black. Headless state measurements establish simulation movement, while actual window captures establish rendering; keep those claims separate.

## Scientific artifacts and evidence

Each run includes arguments, environment doctor output, original SDF/hash, resolved resource hashes, conservative geometry, bounds, seed/configuration, convergence history, raw and smoothed CSVs, selected CSV, fitness, independent collision certificates and lengths, planning time and actual execution status. Replay writes only measured Gazebo pose telemetry. PX4 writes estimator/Gazebo telemetry, origin anchor, command/ACK history, goal error, cross-track metrics and separate actual distances. Simulator, DDS and PX4 logs and GUI screenshots are retained beneath each algorithm directory. Failures stay available in their original directories; results are never overwritten. Relevant successful session evidence: `runs/warehouse_gui_verified`, `runs/empty_both`, `runs/colliding_both`, `runs/px4_attempt2`, `runs/warehouse_px4_gui`. Raw data and screenshots are ignored by Git.

## Hardware boundary

Planning and ENU routes are independent of the flight executor. Future CubeBlack integration should run planning/control on a companion computer and implement a separately reviewed MAVLink/MAVSDK or firmware-supported XRCE transport adapter. Check the actual board firmware's module availability and matching message definitions before selecting ROS 2 DDS. This task neither checked nor changed CubeBlack firmware, MAIN OUT 1–4, Skywalker ESC configuration or the power system. No physical serial link, physical arm or actuator command was used. SITL success establishes no physical readiness.

ArduPilot (MAVLink) SITL execution now exists as `--mode ardupilot` (branch `feature/mavlink-flight-layer`): owned Gazebo + standalone `arducopter`, a `pymavlink` worker in GUIDED mode, no ROS 2 in the flight path. Baseline of warehouse, obstacle and random8 passed in SITL for Standard and Enhanced PSO on 2026-12-03 ([findings](docs/ardupilot_sitl_findings.md), [Vietnamese guide](docs/ARDUPILOT_SITL_GUIDE_VI.md)). This is simulation only. `MavlinkLink.open()` refuses any non-loopback link (serial port or other host) unless the caller passes the exact string `HARDWARE_CONTROL_APPROVED`; the benchmark worker never does. No ArduPilot parameter is written, and PSO performance on a Raspberry Pi has not been measured.

### Optimization study (O1–O3, branch `feature/pso-optimization`)

Results: [O1 multi-seed](docs/optimization/O1_RESULTS.md), [O2 clearance](docs/optimization/O2_RESULTS.md), [O3 path quality and tracking](docs/optimization/O3_RESULTS.md). Standard and Enhanced remain unchanged (planner regression tests pass); everything below is an extension, not part of the thesis reproduction.

- `scripts/multi_seed_study.py` runs the planner directly (no Gazebo) over many seeds and writes `runs/stats_<UTC>_<label>/{config.json,results.csv,report.md}` with bootstrap CIs and paired Wilcoxon tests; `--resume DIR` continues an interrupted study, `--simplify` adds certified-simplification columns. Example: `python3 scripts/multi_seed_study.py --worlds all --algorithms standard enhanced --seeds 0-49 --output-root runs --label O1`.
- `--algorithms enhanced_clearance` (or `all` = standard + enhanced + enhanced_clearance; `both` is still the two reproduced algorithms) adds a linear penalty `clearance_weight * max(0, d_safe - clearance)`; it requires `--d-safe` and `--clearance-weight`. The configuration frozen on seeds 0–19 is `--d-safe 0.45 --clearance-weight 10`.
- `--path simplified` selects a certified line-of-sight shortcut of the raw route (never longer, never more turns, collision-checked, clearance floor `min(original slack, d_floor)` where `d_floor` is `--d-safe` if given, else 0 — so without `--d-safe` only collision-freedom is guaranteed and the original margin may shrink). In ArduPilot SITL with `--follow waypoint` it caused an ANCHOR_DRIFT abort (warehouse) and envelope intrusion (random8), so it is not recommended with waypoint following. With `--follow carrot` (v 1.0/2.0, `--d-safe 0.45`) all 12 SITL flights completed with the strict envelope kept (`docs/optimization/O3_RESULTS.md`); defaults are unchanged.
- `--bounds-inset M` (e2e, `research_benchmark.py`, `multi_seed_study.py`; default 0 = unchanged) plans inside the vehicle-center bounds shrunk by M m on every side; the flight worker still receives the original bounds (`bounds` vs `planning_bounds` in `<algorithm>.json`). A start/goal within M of a bound is rejected (e.g. random8 `cylinders_avoidance` goal is 0.15 m from the y bound).
- `--follow carrot --carrot-speed V --carrot-lead L` (ArduPilot only) slides the target along the certified polyline instead of jumping between waypoints. No speed met the pre-declared rule, so `--follow waypoint` stays the default.
- `scripts/tracking_metrics.py RUN_DIR... --csv OUT.csv` computes completion time, speed, acceleration, stops and true-obstacle distance from existing SITL `telemetry.csv`.

Primary references: [SDFormat pose semantics](https://sdformat.org/tutorials/specification/pose_frame_semantics/1.7/), [PX4 ROS 2 Offboard](https://docs.px4.io/main/en/ros2/offboard_control), [PX4 DDS and message matching](https://docs.px4.io/main/en/middleware/uxrce_dds), [PX4 companion computers](https://docs.px4.io/v1.15/en/companion_computer/index).

## Version control

Original source is preserved in baseline commit `6eb66de7a2e9c242bd0ee571c49fb2ba334f6b81`; implementation is on `feature/pso-gazebo-end-to-end`. The designated remote is `https://github.com/dat1507/Project_VGU_Drone.git`. No history was removed or force-pushed. Publication status and exact remaining blockers are recorded in the local acceptance report. Generated investigations, credentials, environments and simulation output remain outside tracked source.

## Gazebo PSO visual comparison

See [the Vietnamese visual comparison guide](PSO_GAZEBO_VISUAL_COMPARISON_GUIDE_VI.md)
for tested SDF/A–B selection, simultaneous cyan Standard / magenta Enhanced
overlays, waypoint indices, collision highlights, preview, Replay, and PX4 SITL
with a measured white flight trail. `--markers` remains supported; overlays are
shown by default and can be disabled with `--show-paths none`.

Reviewed offline copies of the two external environments are in
[`worlds/external_validated`](worlds/external_validated). See the
[validation report](EXTERNAL_SDF_VALIDATION_REPORT.md) and
[Vietnamese guide](EXTERNAL_SDF_SIMULATION_GUIDE_VI.md) for actual Replay/PX4
results, tested A/B positions and exact reproduction commands.
