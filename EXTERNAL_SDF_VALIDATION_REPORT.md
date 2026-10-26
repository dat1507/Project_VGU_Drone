> **Suite hiện hành (2026-10-27):** Warehouse, Obstacle và **Random 8 Obstacles**. Xem [hướng dẫn ba world](THREE_WORLD_SIMULATION_GUIDE_VI.md), [manifest](config/research_worlds.json) và [bằng chứng tránh vật cản](RANDOM8_AVOIDANCE_VALIDATION_REPORT.md). Nội dung/kết quả dưới đây là tài liệu lịch sử của cấu hình đã ghi nhận; Sparse trùng Warehouse và Dense 90 không còn là World 3 đang dùng. Không suy diễn kết quả cũ sang World 3 mới.

# External SDF validation report

Validated 2026-10-26 in the VGU project, branch `feature/pso-gazebo-end-to-end`, starting from clean commit `25b3e4353715f3a3519d082a31e70a4c30cdaa3e`. Both original external files remain intact. No packages, system configuration, firmware or physical hardware were changed. All PX4 work used isolated SITL.

**Both environments passed actual GUI Replay and genuine PX4 flight**, including standalone Standard, standalone Enhanced and sequential dual execution. Evidence root, abbreviated **E** below:

`runs/external_sdf_20261026T151324Z/`

[Vietnamese reproduction commands](EXTERNAL_SDF_SIMULATION_GUIDE_VI.md) cover all four main scenarios and the retained research failure.

## Resource diagnosis and corrections

### obstacle_world.sdf

Original `/home/phuocdat/Documents/VGU_Project_Drone/obstacle_world.sdf`: SDF 1.9, world `default`. Includes local `model://x500` named `x500_0`, pose `(0,0,.2,0,0,0)`; Fuel Sun; Fuel Ground Plane. There were two static cylinder models and no world plugins. The application's local resolver rejected Fuel HTTPS URIs even though these two OpenRobotics assets were cached.

The Sun failure was reproduced (`E/obstacle_world_original_inspect.json`). Replacing only Sun in an intermediate copy exposed Ground Plane as the next unresolved resource (`E/obstacle_after_sun_only_inspect.json`).

Corrected copy: `worlds/external_validated/obstacle_world_validated.sdf`.

- Inline the exact cached **Sun/3 native directional light**. Its source contains no obstacle/collision geometry: pose `(0,0,10)`, direction `(-.5,.1,-.9)`, diffuse .8, specular .2, original attenuation/shadows retained.
- Inline the exact cached **Ground Plane/5**: static plane at Z=0, normal +Z, size 100x100, ODE friction `mu=100`, `mu2=50`, material/shadows retained. Dimensions and friction were not invented.
- Remove only the reviewed execution-vehicle include `x500_0`. A separate probe retaining that include confirmed the local PX4 X500 is a dynamic execution vehicle, with installed sensors/motor resources. The environment-only copy lets the application spawn its one owned X500 at A.
- Add standard Physics, UserCommands and SceneBroadcaster for standalone loading. No physics timestep, gravity, obstacle or controller parameters changed.

The cached assets' model.config credits Nate Koenig/OpenRobotics. Sources, SHA256 and modifications are in `worlds/external_validated/repair_manifest.json`. Embedded native XML removes network/cache dependencies for environment loading.

### sparse_world.sdf

Original `/home/phuocdat/Documents/VGU_Project_Drone/sparse_world.sdf`: SDF 1.10, world `warehouse_world`. Its one include references `file:///home/vboxuser/.gz/fuel/fuel.gazebosim.org/rrobertson/models/x500/1`, named `x500`, pose `(-11.741300836980269,4.3117265028794103,.24,0,0,0)`. This path from another installation does not exist here; the rrobertson Fuel asset is also absent. Original airframe internals therefore remain unverified. The name and ground-level pose identify the intended execution vehicle; it was not treated as a static obstacle or assumed identical to the installed PX4 model.

Corrected copy: `worlds/external_validated/sparse_world_validated.sdf`.

Only the reviewed execution-vehicle include was removed. **All fifteen static models and their collision/visual geometry, poses, inertial, friction/contact settings, light, gravity, magnetic field, atmosphere, physics and existing plugins remain unchanged.** Plugins remain Physics, UserCommands, SceneBroadcaster and Sensors with its original `ogre` setting. Existing application code adds sensor systems/georeference in a runtime copy.

This is not a blind URI rename: the airframe-free environment is loaded, then the application spawns the installed sensor/motor-equipped `model://x500` as `pso_x500` at A. The old vehicle pose is provenance only. Original error: `E/sparse_world_original_inspect.json`. Verified local model resources/sensors/dynamic-role probe: `E/local_x500_assets.json`.

## Geometry and local resource validation

Both `gz sdf -k` commands returned `Valid.`: `E/obstacle_syntax.log`, `E/sparse_syntax.log`. Both `inspect-world` reports have `usable_for_replay: true`, `resource_resolution_errors: []`, `validation_errors: []`: `E/obstacle_inspect.json`, `E/sparse_inspect.json`.

Both copies use Gazebo world ENU, metres, Z up, zero heading, floor Z=0 and gravity along -Z. `physical_world_bounds` remains null; scenario bounds are explicit planner search regions, not invented physical world dimensions.

| World | Preserved geometry |
|---|---|
| Obstacle | Cylinders at `(3,2,2.5)`, `(6,5,2.5)`, radius .4, length 5; cached floor 100x100 at Z=0 |
| Sparse | Original floor 40x40; 14 original boxes listed below |

All source model/link/collision rotations are zero and remain unchanged.

| Sparse models | Centres | Dimensions |
|---|---|---|
| wall_north/south | `(0,+/-12,1)` | `30 x .2 x 2` |
| wall_east/west | `(+/-15,0,1)` | `.2 x 24 x 2` |
| mid_wall_left/right | `(+/-8.5,0,1)` | `13 x .2 x 2` |
| mid_vertical_top/bottom | `(0,+/-10,1)` | `.2 x 4 x 2` |
| mid_vertical_upper/lower | `(0,+/-3.5,1)` | `.2 x 5 x 2` |
| Four shelves, original colours | `(+/-10,+/-8,.5)` | `2 x 1 x 1` |

The repair manifest contains semantic hashes of every original inline static subtree, including collision/surface settings. `E/original_hash_audit.json` proves both external originals unchanged. `E/geometry_inventory.json` lists extracted world AABBs. Cylinders use conservative AABBs; all obstacles retain radius .6 m + margin .25 m inflation. No safety margin was reduced.

The independent audit compares actual Scene obstacle poses, rotations and rendered shape dimensions. SceneBroadcaster does **not** include physical collision messages for these objects, so collision preservation is separately checked against the complete static subtrees in the **exact runtime SDF passed to Gazebo**. It does not pretend visual messages prove collision-component contents. See `E/external_scene_audit.json` and each `overlay_scene.pbtxt`.

## Validated A/B configurations and planning results

All main scenarios use both algorithms, seed 42, 100 particles, 200 iterations, 15 internal waypoints (17 including A/B), radius .6 and margin .25. Endpoint and full-segment checks ran before execution. Exact configuration: `worlds/external_validated/scenarios.json`.

| ID | A -> B (ENU m) | Jitter | Planner bounds | Straight line |
|---|---|---:|---|---|
| O1, obstacle easy | `(0,-2,2.5)` -> `(8,-2,2.5)` | .4 | `[-3,-4,1]` to `[10,8,4.5]` | Clear |
| O2, obstacle avoidance | `(0,2,2.5)` -> `(8,5,2.5)` | 2.5 | Same as O1 | Blocked by inflated pillars |
| S1, sparse cruise | `(-6,-4,3.2)` -> `(6,4,3.2)` | .4 | Existing adapter defaults | Clear above low walls |
| S2, sparse avoidance | `(-3,3.5,2.7)` -> `(3,3.5,2.7)` | .4 | `[-6,1,1.1]` to `[6,7.5,4.5]` | Blocked by inflated middle wall |

O2's ceiling prevents going over the 5 m pillars; S2 varies altitude to clear the wall. All four cases produced safe raw routes for both algorithms and completed measured GUI Replay. **Only O1/S1 were attempted in PX4**; O2/S2 flight remains UNVERIFIED.

| Case | Algorithm | Raw m | Smoothed m | Raw unsafe | Smoothed unsafe/reason |
|---|---|---:|---:|---|---|
| O1 | Standard | 8.987126 | 9.137826 | false | false |
| O1 | Enhanced | 8.145959 | 8.176261 | false | false |
| O2 | Standard | 32.594713 | 35.260442 | false | true: search bounds |
| O2 | Enhanced | 31.856875 | 34.419291 | false | true: search bounds |
| S1 | Standard | 15.213087 | 15.422156 | false | true: inflated wall clearance |
| S1 | Enhanced | 14.489621 | 14.498883 | false | false |
| S2 | Standard | 8.465524 | 8.741325 | false | false |
| S2 | Enhanced | 7.161704 | 7.596700 | false | false |

`E/safety_details.json` separates obstacle intersections and leaving search bounds. O2's red spline sections are bounds violations, not observed pillar hits: neither spline intersects inflated obstacle AABBs in that diagnostic. S1 Standard's spline violates the inflated wall envelope while its zero-radius geometry certificate is clear. Unsafe secondary paths remained visible and were never silently executed. Raw was explicitly selected throughout. Long O2 paths are genuine PSO results, not hand-edited substitutes. One seed/world establishes no global ranking.

### Retained research failure

An additional sparse trial used A `(-3,3.5,1.6)`, B `(3,3.5,1.6)`, jitter 2.5 and S2 bounds. Endpoints were valid, but **Standard did not find a safe raw route** under the unchanged budget/seed: length 12.325451 m, collision segments 8-13, selected path null. Enhanced found safe raw length 19.075116 m; its smoothing was unsafe. Plan returned 2 and no flight started. Evidence: `E/sparse_avoidance_plan/`, its log, and `sparse_low_research_failure` in the scenarios file.

Standard flight for that extra trial is **BLOCKED by its route certificate**; Enhanced flight is **UNVERIFIED**, not attempted. This does not prove the world infeasible. The failure was not discarded or relabelled as S2: Z=2.7 S2 is a different, separately tested coordinate configuration. No PSO equations, fitness, RNG, seed or margins were altered.

## Actual Replay and PX4 execution

### Replay: 8 commands, 12 measured animations

Each world ran standalone Standard, standalone Enhanced, dual O1/S1 and dual O2/S2 with GUI, A/B, spheres/indices, raw/smoothed variants, red violations, measured trail and screenshots. Dual runs displayed both computed references; standalone runs displayed their own computed reference. **All passed.** Exact commands, codes and log paths: `E/replay_suite.json`.

Directories under E: `replay_obstacle_easy_standard`, `replay_obstacle_easy_enhanced`, `replay_obstacle_easy_both`, `replay_obstacle_avoidance_both`, and the corresponding four `replay_sparse_*` directories. Pose CSVs confirm nonzero measured movement and requested goal arrival along the selected 3D routes. These are kinematic Replay results, not claimed PX4 flights.

### PX4: 6 commands, 8 genuine flights

Each world ran O1/S1 with standalone Standard, standalone Enhanced and both sequentially. All eight flights observed Offboard ACK, arm ACK, takeoff, 17 arrivals, goal hover, land ACK, landed detection and disarm. Both restarted dual sessions recreated both references. No fallback or collision tolerance was used.

| Directory under E | Algorithm | Total measured m | Goal hover error m | Result |
|---|---|---:|---:|---|
| px4_obstacle_easy_standard | Standard | 13.976 | .0632 | LANDED_AFTER_ROUTE |
| px4_obstacle_easy_enhanced | Enhanced | 13.151 | .0476 | LANDED_AFTER_ROUTE |
| px4_obstacle_easy_both | Standard | 13.965 | .0642 | LANDED_AFTER_ROUTE |
| px4_obstacle_easy_both | Enhanced | 13.234 | .0605 | LANDED_AFTER_ROUTE |
| px4_sparse_easy_standard | Standard | 21.526 | .0782 | LANDED_AFTER_ROUTE |
| px4_sparse_easy_enhanced | Enhanced | 21.211 | .1006 | LANDED_AFTER_ROUTE |
| px4_sparse_easy_both | Standard | 21.684 | .0957 | LANDED_AFTER_ROUTE |
| px4_sparse_easy_both | Enhanced | 21.027 | .0368 | LANDED_AFTER_ROUTE |

Total distance includes takeoff/landing; route-only distance, sample counts, planning time, fitness and collisions are in `E/comparison_all.csv/json` and each execution file. Goal error is measured before landing, not after return to floor height.

`E/flight_verification.json` independently verifies ACKs 176/400/21, takeoff, 17 arrivals, final landed/disarmed events, nontrivial measured world displacement, fresh odometry and `/usr/bin/python3` runtime. All eight measured truth trajectories additionally passed an offline obstacle-AABB check with the original .6+.25 inflation. Sensor preflight required advancing IMU/mag/baro/GPS; ENU/NED anchor handling and existing runtime safety checks remained active.

A read-only observer captured six running sessions across both worlds and both dual restarts, each with exactly one execution model `pso_x500` and no `x500`/`x500_0` duplicate. See `E/live_scene_captures.json` and per-session `live_vehicle_scene.pbtxt` / `vehicle_spawn_audit.json`. The earliest two obstacle standalone flights preceded observer startup; their airframe-free runtime inputs, startup logs and complete telemetry remain available.

## Regression, screenshots and scope

- Known-good warehouse GUI Replay passed before changes at `E/pre_regression/` and after at `E/regression-after_known_good_both/`, with the user's exact command plus unique output. `E/regression_parity.json` confirms identical selected coordinates, fitness and collision certificates.
- Original research: **10 passed**, `E/research_tests.log`.
- Full suite with `PSO_GAZEBO_TEST=1`: **450 passed, no skips**, `E/integration_tests.log`, including six new external-world tests and real Gazebo integration.
- `doctor --px4`: PASS, `E/doctor_px4.json`; original venv/system interpreter repair preserved.
- `E/external_scene_audit.json` checks reference coordinates, rendered geometry, exact runtime static geometry, source hashes, nonblank screenshots, measured native trails and cleanup. All runs use new directories; original failures/intermediate probes/research failure and historical evidence are retained.
- `E/screenshot_audit.json` validates 48 nonblank comparison PNGs. `E/process_cleanup_audit.json` checks all 24 session registries: no matching live owned processes and no cleanup warnings. `E/preserved_application_hashes.json` confirms eleven existing application/algorithm/fixture files are byte-identical to the starting commit.

Images inspected include O2 `standard/replay/planned_comparison.png`, S2 `enhanced/replay/final_comparison.png`, and both worlds' dual PX4 `gazebo/final_comparison.png`. They show the original environment and the cyan Standard/magenta Enhanced references, green A/yellow B, waypoints, red violations where applicable and distinguishable white measured trails. Per-flight telemetry/anchor/control events provide independent flight evidence. Labels/camera may require zoom/orbit for long routes; screenshot creation alone is not proof of a correct trajectory.

## Acceptance matrix

Paths below are relative to E unless identified as project files. PASS applies to the four main scenarios and O1/S1 flight scope, not the extra low-altitude failed Standard trial.

| Requirement | obstacle_world | sparse_world |
|---|---|---|
| SDF syntax valid | PASS: `obstacle_syntax.log` | PASS: `sparse_syntax.log` |
| Resources resolved | PASS: `obstacle_inspect.json`, embedded assets | PASS: `sparse_inspect.json`, stale URI removed |
| Geometry preserved | PASS: manifest/static hashes + runtime/Scene audit | PASS: manifest/static hashes + runtime/Scene audit |
| inspect-world PASS | PASS: `obstacle_inspect.json` | PASS: `sparse_inspect.json` |
| Gazebo GUI loads | PASS: O1/O2 PNGs and Scene audit | PASS: S1/S2 PNGs and Scene audit |
| Standard Replay | PASS: `replay_obstacle_easy_standard/summary.json` | PASS: `replay_sparse_easy_standard/summary.json` |
| Enhanced Replay | PASS: `replay_obstacle_easy_enhanced/summary.json` | PASS: `replay_sparse_easy_enhanced/summary.json` |
| Dual Replay | PASS: `replay_obstacle_easy_both`, `replay_obstacle_avoidance_both` | PASS: `replay_sparse_easy_both`, `replay_sparse_avoidance_both` |
| Overlay and waypoints visible | PASS: dual manifests, Scene and PNGs | PASS: dual manifests, Scene and PNGs |
| Valid A/B Scenario 1 | PASS: `obstacle_easy_plan`, O1 Replay/flight | PASS: `sparse_easy_plan`, S1 Replay/flight |
| Valid A/B Scenario 2 | PASS: `obstacle_avoidance_plan`, O2 Replay | PASS: `sparse_avoidance_high_plan`, S2 Replay |
| PX4 Standard flight | PASS: `px4_obstacle_easy_standard`, flight audit | PASS: `px4_sparse_easy_standard`, flight audit |
| PX4 Enhanced flight | PASS: `px4_obstacle_easy_enhanced`, flight audit | PASS: `px4_sparse_easy_enhanced`, flight audit |
| PX4 dual flight | PASS: `px4_obstacle_easy_both`, both landed/disarmed | PASS: `px4_sparse_easy_both`, both landed/disarmed |
| Telemetry and screenshots | PASS: telemetry/anchor/PNG + Scene/flight audits | PASS: telemetry/anchor/PNG + Scene/flight audits |

## Remaining limitations and reviewed changes

No external-asset blocker remains for these validated copies. The originals intentionally retain their original resource errors. The missing rrobertson airframe internals remain unverified; the installed PX4 airframe used in these tests was checked independently. O2/S2 PX4 was not attempted. Historical sensor-startup intermittency remains a general runtime limitation, but none of this suite's eight flights needed a bypass or retry.

Changes are confined to validated SDF copies, provenance/scenario files, repair/validation/audit scripts, six tests and documentation. PSO mathematics, planner implementation, Replay/PX4 application code, interpreter selection, controller settings and source worlds are unchanged. The final local commit SHA is given in the completion response; nothing was pushed.
