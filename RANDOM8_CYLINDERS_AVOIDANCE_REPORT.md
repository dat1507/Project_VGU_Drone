# Random8 cylinder-region avoidance validation — 2026-10-27

The new `random8 / cylinders_avoidance` scenario is **REPLAY_VALIDATED**. Both selected raw PSO routes are collision-free and both Gazebo Replays completed. Both PX4 flights reached the goal, landed and disarmed, but **Enhanced failed the full 0.85 m inflated-AABB safety check near cylinder 003**. Standard passed that check in one flight. The scenario is not certified for safe dual PX4 execution.

Evidence root: `runs/random8_cylinders_20261027/` (abbreviated **E** below). Machine-readable results: `E/final_validation.json`. World SHA256: `2fea3f5897435c3db94275d0dc9c7e357188134becd590e8fd535b40c8a4efda`. World 1, World 2, all eight World-3 obstacles, the PSO equations, collision radius/margin and PX4 controller/interpreter were preserved; see `E/preservation_after.json`. Existing `baseline` and `multi_obstacle` manifest objects are unchanged.

## Exact cylinder geometry

The source SDF contains four native static vertical cylinders, all with roll/pitch/yaw zero and bases at approximately Z=0. No Fuel assets or mesh substitutions are involved. Poses and dimensions below are rounded to six decimals; `E/search_final/cylinder_geometry.json` preserves the full source precision, physical AABBs and inflated AABBs. Planner geometry is the world AABB enclosing each cylinder, inflated by 0.60+0.25=0.85 m in every axis. The circular radial comparison is an additional check, not a replacement for that conservative model.

| Cylinder | XYZ pose, m | Radius, m | Height, m | Expanded radial radius, m | Inflated X range | Inflated Y range | Inflated Z range |
|---|---|---:|---:|---:|---|---|---|
| random8_cylinder_000 | (3.889691, 4.798275, 1.828878) | 0.709751 | 3.657756 | 1.559751 | [2.329939, 5.449442] | [3.238524, 6.358027] | [-0.850000, 4.507756] |
| random8_cylinder_002 | (6.532177, 4.771817, 3.241396) | 0.748985 | 6.482792 | 1.598985 | [4.933192, 8.131161] | [3.172833, 6.370802] | [-0.850000, 7.332792] |
| random8_cylinder_003 | (2.216864, -1.146652, 2.663482) | 0.743057 | 5.326963 | 1.593057 | [0.623807, 3.809922] | [-2.739709, 0.446405] | [-0.850000, 6.176963] |
| random8_cylinder_007 | (4.866931, 0.704807, 1.868426) | 0.657380 | 3.736853 | 1.507380 | [3.359551, 6.374311] | [-0.802573, 2.212187] | [-0.850000, 4.586853] |

## A/B, direct obstruction and independent reachability

**A=(2,-4,2.5), B=(6,7,2.5)** in Gazebo world ENU metres. Accepted planner-origin bounds are `[-9.15,-7.15,1.8] .. [9.15,7.15,3.2]`; these are declared search bounds, not inferred physical walls. Both endpoints are free and both vertical spawn/takeoff/landing columns pass the existing validator. Cruise floor clearance after the 0.85 m envelope is 1.65 m. The floor contact phase uses the existing X500 spawning/landing behavior.

The 11.704700 m straight segment hits the inflated AABBs of **000, 002, 003 and 007**. It also intersects all four exact horizontal radius+0.85 circular footprints. A/B have equal Z=2.5, below every cylinder top, so this is a genuine 3D obstruction rather than a projection artifact. The direct centreline-to-physical-cylinder radial surface gaps are:

| Cylinder | Direct surface gap, m | Gap < drone radius 0.60 m | Gap < radius+margin 0.85 m |
|---|---:|---|---|
| random8_cylinder_000 | 0.521079 | Yes | Yes |
| random8_cylinder_002 | 0.512618 | Yes | Yes |
| random8_cylinder_003 | 0.028247 | Yes | Yes |
| random8_cylinder_007 | 0.429107 | Yes | Yes |

The dashed centreline itself need not intersect each rendered cylinder surface: the UAV has finite size. Even the 0.60 m vehicle radius, before adding the safety margin, makes all four direct passages unsafe.

Independent 6-neighbour **3D A*** at 0.5 m resolution expanded **765** nodes and found a collision-checked **20.583095 m** witness. Every edge and endpoint connector was checked against the same inflated AABBs. This is a finite-grid feasible witness, not a continuous shortest-path proof. It never initializes PSO. The witness is stored in `E/search_final/selected_scenario.json` and the manifest check output under `E/final_check/`.

## Fair Standard / Enhanced planning comparison

Both use seed **42**, swarm **100**, **200** iterations, jitter **3 m**, **4 internal waypoints** (6 points including A/B), the same bounds and unchanged 0.60+0.25 collision model. Execute **raw**. Each smoothed 200-point polyline collides and is shown with red segments in Replay.

| Metric | Standard | Enhanced |
|---|---:|---:|
| Raw selected length, m | 15.518986 | 15.565797 |
| Smoothed length, m | 15.812292 | 15.989933 |
| Detour over direct, m | 3.814286 | 3.861097 |
| Maximum XY lateral deviation, m | 3.341181 | 3.416578 |
| Maximum 3D deviation, m | 3.413721 | 3.487550 |
| Minimum Euclidean distance to physical AABB, m | 0.961301 | 1.029230 |
| Minimum uniform AABB inflation before collision, m | 0.861050 | 0.861702 |
| Search-run planning time, s | 0.110872 | 0.111472 |
| Fitness | 15.518986 | 15.565797 |
| Raw collision | No | No |
| Smoothed collision | Yes | Yes |

Complete raw/smoothed waypoint arrays are retained in `E/search_final/selected_scenario.json` and `E/planning/plan_random8_cylinders_avoidance_both_seed42/`. The selected paths remain at Z=2.5..3.2, below the inflated tops of all four cylinders, so they genuinely detour laterally.

### Which cylinders actually constrain the route?

Both paths skirt the eastern boundary of the cylinder group. To establish a local geometric constraint, remove one internal waypoint and collision-check the shortcut joining its two neighbors. This does not infer the optimizer's intent and does not prove global necessity; it shows whether that particular turn can be removed from the recorded route.

| Cylinder | Standard closest physical AABB / blocked shortcut waypoint indices | Enhanced closest physical AABB / blocked shortcut waypoint indices |
|---|---|---|
| random8_cylinder_000 | 2.046350 m / [] | 2.046350 m / [] |
| random8_cylinder_002 | 0.961301 m / [2, 3, 4] | 1.029230 m / [1, 2, 4] |
| random8_cylinder_003 | 1.393792 m / [1] | 1.197944 m / [1] |
| random8_cylinder_007 | 1.229875 m / [2] | 1.142856 m / [1] |

Thus **003, 007 and 002** constrain local turns of each selected route. Cylinder **000** blocks the direct reference and lies inside the collectively avoided cluster, but no individually necessary local turn is established for it. We do not claim four independent avoidance maneuvers. The four unrelated boxes are outside the active route corridor.

## Gazebo Replay and genuine PX4 results

Final Replay: `E/replay_topdown/demo_replay_random8_cylinders_avoidance_both_seed42/`. Both routes completed with 44 measured Gazebo poses each. Scene readback validates all 8 obstacle visuals plus ground and exact reference/waypoint coordinates. The dashed reference is visual-only, with no collision geometry and no executor command. Both reference routes precede movement, and invalid smoothing segments are red. `E/replay_audit.json` verifies these records and cleanup.

Camera: `(0,-2,24,0,1.49,pi/2)`. The before-movement Replay and PX4 screenshots contain all eight obstacles. The final PX4 close-up is tighter and clips the tallest cylinder's top; use the initial full-field image for the eight-obstacle overview. The saved native white trail is anchored PX4 local odometry; telemetry also includes Gazebo world ground truth for collision and tracking checks.

PX4: `E/px4/demo_px4_random8_cylinders_avoidance_both_seed42/`. Each fresh session passed IMU/magnetometer/barometer/GPS readiness, Offboard and arming acknowledgements, takeoff, six waypoint arrivals, hover at Goal, landing and disarm. Flight-completion status alone does not certify clearance.

| Metric | Standard | Enhanced |
|---|---:|---:|
| Measured route distance, m | 16.323478 | 16.667903 |
| Total distance including takeoff/landing, m | 21.331438 | 21.697069 |
| Goal hover error, m | 0.092621 | 0.156734 |
| Route cross-track RMS, m | 0.134963 | 0.182073 |
| Route cross-track maximum, m | 0.299706 | 0.313759 |
| Minimum measured Euclidean AABB distance, m | 1.077661 | 0.996062 |
| Minimum measured uniform AABB inflation, m | 0.868150 | 0.710974 |
| Ground-truth telemetry samples | 1245 | 1149 |
| Waypoint arrivals | 6/6 | 6/6 |
| Takeoff / goal / landing / disarm | PASS | PASS |
| Full measured 0.85 m inflated-AABB safety | PASS, one run | **FAIL near 003** |

Enhanced enters the inflated corner of cylinder 003 on **five successive measured segments**, beginning at telemetry segment 438 (wall time 19.538760 s), ending around 19.643452 s. The minimum uniform AABB inflation is **0.710974 m**, below 0.85 m. Its minimum Euclidean AABB distance remains 0.996062 m: this illustrates why Euclidean distance alone is insufficient to certify the conservative AABB model. It does not establish physical cylinder contact, but it fails the required collision model and safety margin. Standard's uniform-inflation result is only 0.868150 m, leaving a small 0.018150 m reserve beyond 0.85 m; one run is not evidence of robust repeatability.

The selected nominal paths provide only about 0.011 m of additional uniform AABB reserve beyond 0.85 m. Position tracking can therefore enter a conservative corner despite collision-free waypoints. The existing online flight guard checks the 0.60 m vehicle envelope without the additional 0.25 m planning margin; it allowed this flight to complete because measured uniform clearance remained above 0.60 m. That existing controller/guard was preserved. The offline acceptance check now applies the full 0.85 m model and rejects the trajectory; the flight-completion flag is insufficient for safety acceptance.

The first `E/evidence_audit.json` used a distance-only check and incorrectly marked PX4 safety PASS. **That result is superseded** by `E/first_flight_safety_review.json`, `E/first_flight_strict_audit_failure.log` and `E/final_validation.json`. The audit implementation now checks every measured segment against the full inflated AABBs and bounds. It correctly rejects this Enhanced flight. `E/overlay_completion_audit.json` covers rendered coordinates and completion only, not the failed safety claim.

No concurrent live Scene snapshot counted aircraft during flight. Runtime SDFs contain no embedded X500; the adapter has one spawn request and bridge logs identify `pso_x500`. This is source/log evidence, not a live vehicle-count readback. No physics, safety checks, flight controller or ROS interpreter were changed to make the run pass.

## Bounded search and preserved failures

A geometry-first inventory contains 539 candidate pairs with at least three inflated cylinder AABB hits, prioritizing four exact circular blockers. The initial accepted pair had two fair parameter trials: the three-waypoint Standard trial collided; the four-waypoint trial gave the two safe selected raw paths. Exploration before flight sought additional Euclidean clearance; after the Enhanced corner finding, further bounded searches required extra uniform AABB clearance. Planner collision inflation stayed unchanged throughout:

| Evidence folder | A/B candidates with PSO trials | Shared parameter trials (both algorithms each) | Result |
|---|---:|---:|---|
| E/search_tracking_reserve | 24 | 192 | REJECT_PSO_OR_VISUAL_OR_TRACKING_RESERVE |
| E/search_seed_refinement | 1 | 54 | REJECT_PSO_OR_VISUAL_OR_TRACKING_RESERVE |
| E/search_tracking_corners | 1 | 81 | REJECT_PSO_OR_VISUAL_OR_TRACKING_RESERVE |
| E/search_early_budget | 1 | 171 | REJECT_PSO_OR_VISUAL_OR_TRACKING_RESERVE |
| E/search_altitude_tracking | 4 | 64 | REJECT_PSO_OR_VISUAL_OR_TRACKING_RESERVE |
| E/search_swarm_tracking | 1 | 16 | REJECT_PSO_OR_VISUAL_OR_TRACKING_RESERVE |

These search trials include legitimate optimizer collision failures and candidates rejected for insufficient extra clearance, boundary saturation, excessive detour or weak route proximity. Budgets/seeds vary during exploration; these are not a controlled algorithm success-rate experiment. No accepted replacement with the requested extra tracking reserve emerged from these finite searches. This does not prove such a route is impossible: geometric reachability is already established. Failed JSONs, all route arrays and logs are retained. `search_environment_failure.log` records the initial missing sdformat binding path, corrected by adding `/usr/lib/python3/dist-packages` to PYTHONPATH; no package installation was needed.

## Reproduction and acceptance

From a fresh Ubuntu Desktop terminal, follow the ROS/.venv setup in [THREE_WORLD_SIMULATION_GUIDE_VI.md](THREE_WORLD_SIMULATION_GUIDE_VI.md). All commands below were exercised with this manifest; use a new output directory each time.

```bash
cd /home/phuocdat/Documents/VGU_Project_Drone/LUT_PSO_3D_Recreation
source /opt/ros/jazzy/setup.bash
source /home/phuocdat/ros2_px4_ws/install/setup.bash
source .venv/bin/activate
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages"
python -m pso_flight_demo doctor --px4
python -m pso_flight_demo inspect-world --world worlds/research/random_8_obstacles.sdf
python scripts/research_benchmark.py check --world random8 --scenario cylinders_avoidance --output-root runs/manual_cylinders_check_01
python scripts/research_benchmark.py plan --world random8 --scenario cylinders_avoidance --seeds 42 --output-root runs/manual_cylinders_plan_01
python scripts/research_benchmark.py demo --world random8 --scenario cylinders_avoidance --mode replay --algorithms both --output-root runs/manual_cylinders_replay_01
```

The following reproduces the **known tracking-clearance research failure**, not a safe dual-flight demonstration:

```bash
python scripts/research_benchmark.py demo --world random8 --scenario cylinders_avoidance --mode px4 --algorithms both --output-root runs/manual_cylinders_px4_01
```

| Acceptance | Result / evidence |
|---|---|
| Exact cylinder geometry and unchanged SDF | PASS — E/search_final/cylinder_geometry.json, E/preservation_after.json |
| All four inflated cylinders obstruct direct line | PASS — E/final_validation.json |
| Endpoints and takeoff/landing columns | PASS — E/final_check/ |
| Independent safe alternative | PASS — A* witness in E/search_final/selected_scenario.json |
| Standard / Enhanced selected planning | PASS / PASS — E/planning/ |
| Both GUI Replays, overlays, indices, direct reference and smoothing warnings | PASS — E/replay_audit.json and Replay planned_comparison.png |
| PX4 Standard safety | PASS, one run — E/first_flight_safety_review.json |
| PX4 Enhanced safety / safe dual flight | **FAIL / FAIL** — same review and E/final_validation.json |
| PX4 takeoff, waypoint completion, goal, landing, disarm | PASS both — */px4/execution.json and telemetry.csv |
| GUI aircraft count during PX4 | UNVERIFIED by live readback; source/log spawn checks only |
| Regression tests | PASS — 462 application tests run (1 skipped); 10 research tests passed — E/application_tests.log and E/research_tests.log |

Figures: `E/route_geometry.png` shows actual rendered footprints, conservative inflation and the planned detours; `E/planned_actual_geometry.png` adds measured PX4 paths and the Enhanced corner violation. Screenshots: Replay `standard/replay/planned_comparison.png`; PX4 `standard/px4/gazebo/planned_comparison.png` (full field) and `enhanced/px4/gazebo/final_comparison.png` (measured trail close-up). These images complement, rather than replace, coordinate/segment certificates.
