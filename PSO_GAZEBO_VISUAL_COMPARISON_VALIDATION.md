> **Suite hiện hành (2026-10-27):** Warehouse, Obstacle và **Random 8 Obstacles**. Xem [hướng dẫn ba world](THREE_WORLD_SIMULATION_GUIDE_VI.md), [manifest](config/research_worlds.json) và [bằng chứng tránh vật cản](RANDOM8_AVOIDANCE_VALIDATION_REPORT.md). Nội dung/kết quả dưới đây là tài liệu lịch sử của cấu hình đã ghi nhận; Sparse trùng Warehouse và Dense 90 không còn là World 3 đang dùng. Không suy diễn kết quả cũ sang World 3 mới.

# Visual comparison implementation and validation

Workspace: `/home/phuocdat/Documents/VGU_Project_Drone/LUT_PSO_3D_Recreation`.
Branch: `feature/pso-gazebo-end-to-end`. Local changes only; no push.

## Design and resolved rendering issues

The old `--markers` implementation created a single visual-only static route model for the currently replayed algorithm and removed it after that animation. PX4 never created those reference visuals. `PathOverlay` now reuses and extends `marker_sdf`: both selected 3D polylines, their waypoint spheres and A/B markers are inserted before movement in every owned Gazebo session, including after the sequential PX4 restart. Optional secondary raw/smoothed paths are thin dashed references. Each segment uses its full 3D midpoint, rotation and length. Red means intersection with the configured inflated geometry or search bounds. No reference model contains collision geometry; the original world is unchanged.

Gazebo Sim **8.15.0** and installed `gz.msgs.Marker` were inspected. Native TEXT (type 7) was accepted by the transport service but rejected by Ogre2 with `Invalid Marker type 7`; it did not render text. Labels therefore use runtime PNG textures on visual-only SDF planes. Native LINE_STRIP is used only for the measured trail, through the discovered `/marker_array` service, verified as `gz.msgs.Marker_V -> gz.msgs.Boolean`. This follows the [Gazebo GUI MarkerManager implementation](https://github.com/gazebosim/gz-gui/blob/gz-gui8/src/plugins/marker_manager/MarkerManager.cc). Trail scale is exactly `(1,1,1)`; a nonunit scale would incorrectly shrink world coordinates. Trail rendering is decimated and capped at approximately 1,500 points; full flight telemetry remains intact.

Two further rendering fixes were necessary. SceneBroadcaster does not guarantee a newly created model appears in the immediately following Scene response, so verification polls for up to five seconds. Camera framing uses the combined path extent with perspective clearance. On Mutter/XWayland, grabbing the GL client returned completely black images: the corrected screenshot helper proves the client belongs to the owned GUI, finds its decorated Gazebo frame, and captures that frame without grabbing the desktop. Blank screenshots now raise an error and have dedicated regression tests. Earlier black PNGs are retained as failed capture evidence, not used as proof of rendered output.

Scene readback validates model presence, waypoint positions, segment translations, rotations and dimensions, and absence of physical collisions. The separate `scripts/audit_visual_comparison.py` reconstructs segment endpoints from the returned Scene quaternion/geometry and compares them to the actual selected route, checks A/B, native trail registration/unit scale, source SDF hashes, nonblank screenshots and process cleanup. This is additional evidence beyond screenshots.

## Preserved behavior

`pso_core.py`, `pso.py`, `baseline_pso.py`, the original environment/fitness equations and planner RNG/update ordering are unchanged. Research parity tests still compare the original and adapted PSO results exactly. Raw, smoothed and auto selection, explicit collision-tolerant replay, telemetry CSV/JSON and isolated sequential SITL remain available. `px4_runtime.py` is unchanged: planner/replay use `.venv`, and the ROS/PX4 worker explicitly uses `/usr/bin/python3`. No physical hardware, firmware, ESC or controller parameters were modified. Preflight checks were not weakened.

`inspect-world` validates local resources (including transitive includes and visual meshes), static geometry and frame support before launch, reports conservative AABB approximations and provides coordinates/floor information. It does not invent physical world bounds. Scenario validation rejects nonfinite or identical endpoints, inadequate floor/vehicle clearance and invalid PX4 takeoff/landing columns before opening simulation. Explicit safe `auto --fallback replay` remains possible when only the PX4 scenario setup is unavailable.

## Test evidence and commands

Full copy-paste commands, including the exact Ubuntu/ROS/venv setup, are in [PSO_GAZEBO_VISUAL_COMPARISON_GUIDE_VI.md](PSO_GAZEBO_VISUAL_COMPARISON_GUIDE_VI.md). Run directories preserve `arguments.json`, frozen SDF, route CSV/JSON, comparison tables, Scene dumps, marker manifests, runtime/flight logs, telemetry, screenshots and process cleanup evidence. The consolidated evidence directory is `runs/visual_comparison_validation/`.

| Test | Configuration and evidence |
|---|---|
| A/B: warehouse plan and Replay | `sparse_world.x500_test.sdf`, A `(-6,-4,3.2)`, B `(6,4,3.2)`, both, seed 42, jitter .4, raw; `runs/visual_comparison_replay_rendered/` |
| Preview without arming | Same warehouse; `plan --preview --markers --show-variants`; `runs/visual_comparison_preview_rendered/`, fresh nonblank GUI screenshot and no PX4 process |
| C: PX4 dual completion | Same warehouse and coordinates; both algorithms completed in `runs/visual_comparison_px4_final/` and `runs/visual_comparison_px4_retry/`; see the startup-failure note below |
| C: final sensor-witness build | Both completed with clear owned-frame PNGs and advancing IMU/mag/baro/GPS before launch: `runs/visual_comparison_px4_sensors/` |
| D: different SDF | `worlds/empty.sdf`, A `(0,0,2)`, B `(3,2,3)`, both raw, 12 particles/20 iterations/4 internal waypoints; `runs/visual_comparison_empty_rendered/` |
| E: different A/B and smoothing | Empty world, A `(-2,1,2)`, B `(1,-2,2.5)`, both smoothed, 12/20/4; `runs/visual_comparison_coordinates_rendered/`; measured replay, Scene, moved A/B and fresh nonblank PNGs verified |
| F: invalid input | Empty world A `(0,0,.2)`, B `(3,2,3)`, PX4 mode: exit 2, floor/clearance reason, no simulator started; `runs/visual_comparison_invalid/failure.json` |
| G: original research | `python3 -m unittest discover -s tests -v`: **10 passed** |
| G: application and integration | `PSO_GAZEBO_TEST=1 python3 -m unittest discover -s pso_flight_demo/tests -v`: **444 passed, no skipped tests**, including scientific parity, existing Offboard/runtime tests, sensor witness and actual headless Gazebo Replay |
| Runtime | `python3 -m pso_flight_demo doctor --px4`: PASS; system interpreter and all required ROS/PX4 dependencies verified |

The explicit source/marker audit command is:

```bash
PYTHONPATH=/usr/lib/python3/dist-packages .venv/bin/python scripts/audit_visual_comparison.py \
  runs/visual_comparison_empty_rendered \
  runs/visual_comparison_replay_rendered \
  runs/visual_comparison_px4_sensors
```

For any new successful GUI run, append its output directory to the same command. This audit requires planned screenshots with nonzero image variation; a successful headless run alone cannot pass its GUI evidence checks.

## Measured comparison

Warehouse, seed 42, jitter .4, 100 particles × 200 iterations, 15 internal waypoints; the executed raw route contains 17 points including A/B. Final complete dual flight: `runs/visual_comparison_px4_sensors/comparison.csv`.

| Metric | Standard | Enhanced |
|---|---:|---:|
| Selected path | raw | raw |
| Planned/raw length, m | 15.213087 | 14.489621 |
| Smoothed length, m | 15.422156 | 14.498883 |
| Raw inflated collision | false | false |
| Smoothed inflated collision | **true** | false |
| Planning time, s | 0.573 | 0.555 |
| Fitness | 15.213087 | 14.489621 |
| Measured total distance including takeoff/landing, m | 21.665245 | 21.154251 |
| Goal hover error, m | 0.083576 | 0.120852 |
| Completion | LANDED_AFTER_ROUTE | LANDED_AFTER_ROUTE |

These measurements describe one seed/world/run and establish no global algorithm ranking. Replay travel matches the selected polyline length, and measured endpoint errors in the tested Replay cases are zero. PX4 total distance includes takeoff and landing; `execution.json` also exports route-only distance and cross-track errors.

## Remaining runtime limitation, preserved honestly

Repeated SITL tests exposed intermittent sensor initialization failures unrelated to path feasibility. In `runs/visual_comparison_px4_verified/enhanced/px4/`, PX4 reported `no heading reference` and timed out at the existing 45-second readiness limit. Offline ULog inspection found no `sensor_mag`/`vehicle_magnetometer`, `mag_device_id=0` and no yaw alignment, despite fresh position/odometry/status messages. In a later Standard attempt, PX4 reported `barometer 0 missing`. These attempts did **not** arm and cleaned up all owned processes. The underlying trigger for the intermittent missing Gazebo/PX4 sensor stream remains unverified; this task does not claim to have repaired it or bypassed preflight. Successful dual flights are preserved separately. PNGs and marker data prove reference overlays remain present even when preflight refuses flight.

The final build adds a **subscriber-only sensor witness** before the existing PX4 initialization sequence. It keeps all four streams subscribed throughout the session and requires fresh, advancing samples before launching the DDS agent/PX4. The exact x500 topic suffixes were checked against this machine's PX4 `GZBridge.cpp`, and the message schemas against installed `gz.msgs10`. Missing/frozen streams stop safely before PX4 launch with `sensor_preflight.json`. The final dual run passed with this check active. This is a readiness/diagnostic guard; the underlying discovery failure trigger and long-run startup reliability remain unverified. No sensor values are fabricated and no preflight or flight parameters are changed.

Other limits: local static worlds only; collision OBJ/STL meshes are conservatively boxed; unsupported/dynamic geometry fails closed; custom world plugins must not move geometry. Endpoint validity does not prove PSO will find a safe route. Label planes face the initial camera direction and are not billboards. Dense smoothed waypoint indices can clutter the GUI; disable indices/waypoints/secondary curves as needed. Rendered labels, paths and trails are visualization entities only.

## Acceptance matrix

| Criterion | Status | Evidence / scope |
|---|---|---|
| SDF input and world switching | PASS | Warehouse and empty loaded, resources validated |
| Start/Goal configuration | PASS | Original and two empty-world A/B pairs |
| Coordinate validation | PASS | NaN, identical, floor, obstacle and spawn/landing unit checks; real invalid CLI test |
| Standard PSO path generation | PASS | Route exports and original-equation parity |
| Enhanced PSO path generation | PASS | Route exports and original-equation parity |
| Both planned paths simultaneously | PASS | Both models in each Scene; visible cyan/magenta GUI references |
| Waypoints visible | PASS | Spheres plus optional textured indices |
| Start/Goal markers visible | PASS | Green A/yellow B, verified world coordinates |
| Correct 3D alignment | PASS | Scene endpoint reconstruction; varying-altitude Replay |
| Raw/smoothed collision visualization | PASS | Standard unsafe spline segments red, raw retained for flight |
| Replay regression | PASS | Both algorithms, two worlds, raw/auto/smoothed and tolerant integration |
| PX4 SITL regression | PASS | Complete dual flights including the final sensor-witness build; **intermittent startup failures were observed**, as documented above |
| Actual trajectory visualization | PASS | Registered unit-scale measured native trail; clear GUI evidence from successful flight |
| New environment test | PASS | Empty-world Replay |
| New coordinates test | PASS | Both moved A/B and smoothed measured Replay |
| Screenshot evidence | PASS | Nonblank rendered-run PNGs inspected; black historical PNGs excluded |
| Vietnamese user guide | PASS | Detailed exact commands and limitations |
| Original research tests | PASS | 10 tests plus application scientific parity |

## Files changed

- `pso_flight_demo/path_overlay.py`: simultaneous references, labels, Scene verification, trail lifecycle.
- `gazebo_runner.py`, `transport_worker.py`: extend original marker SDF/transport, 3D dashes, camera and measured Replay hook.
- `e2e.py`, `__main__.py`: inspection/preview/control CLI, scenario validation, collision segment certificates and comparison CSV/JSON.
- `sdf_world.py`: resource checks, geometry inspection and supported-world diagnostics.
- `px4_adapter.py`, `px4_worker.py`: recreate both references before PX4, measured anchored estimator trail; original control state machine unchanged.
- `screenshot.py`: owned-client/frame resolution and blank capture rejection.
- `sensor_witness.py`: read-only, advancing sensor preflight and scoped subscriber cleanup.
- `tests/test_path_overlay.py`, `tests/test_screenshot.py`, `tests/test_sensor_witness.py`, `tests/test_px4_runtime.py`: new regression checks and complete mock route metadata for comparison output.
- `scripts/audit_visual_comparison.py`: independent saved-evidence audit.
- `requirements.txt`: explicitly declare the already-installed Pillow dependency used for label textures.
- `README.md`, this report and the Vietnamese guide: usage, evidence and known limitations.

The final local commit SHA is reported in the task completion response; `git rev-parse HEAD` retrieves it. Generated run evidence remains local under the existing `runs/` ignore rule.
