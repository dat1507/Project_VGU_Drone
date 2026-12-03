# Lớp bay MAVLink (ArduPilot SITL) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Chạy kịch bản `baseline` của 3 world (warehouse, obstacle, random8) với Standard và Enhanced PSO trong ArduPilot SITL + Gazebo Harmonic qua MAVLink, giữ nguyên planner.

**Architecture:** Thêm chế độ `--mode ardupilot` song song `px4`. Mới: `ardupilot_safety.py` (hàm thuần), `mavlink_link.py` (bọc `pymavlink`, nhận kết nối được tiêm vào), `ardupilot_worker.py` (máy trạng thái bay, thay cho `px4_worker.py`), `ardupilot_runtime.py` + `ardupilot_adapter.py` (khởi động Gazebo + `arducopter`, thay cho `px4_adapter.py`/`px4_runtime.py`). Worker ghi cùng định dạng `execution.json`/`telemetry.csv`/`measured_track.jsonl` như `px4_worker`.

**Tech Stack:** Python 3.12, `pymavlink`, `gz.transport13`/`gz.msgs10`, `unittest` (khung kiểm thử hiện có), ArduPilot SITL (`~/ardupilot`, ArduCopter V4.8.0-dev `da4c6314`), plugin `~/ardupilot_gazebo`, Gazebo Harmonic 8.15.

**Spec:** `docs/superpowers/specs/2026-12-03-mavlink-flight-layer-design.md` (đọc cả mục 9, hiệu chỉnh).

## Global Constraints
- Không sửa `pso_core.py`, `planner.py`, `environment.py`, `research_geometry.py`, `geometry.py`, `sdf_world.py` (planner phải cho đầu ra y hệt).
- Không nới lỏng cổng an toàn của `px4_worker`; mọi ngưỡng đã có (`arrival` 0,18 m + 0,30 m thế giới, dữ liệu cũ 1,5 s, ground truth 1,0 s lúc bay / 0,3 s lúc sẵn sàng, readiness 45 s) giữ nguyên số.
- Lệnh `arm`, `mode`, `takeoff`, `land` mỗi lần chỉ gửi **một** lần, không tự gửi lại.
- Không xóa/ghi đè `runs/`; mỗi lần chạy dùng `--output-root` mới. Không đổi tham số ArduPilot tự động (quyết định D10).
- Kết nối ngoài loopback (cổng serial, IP khác) chỉ mở khi truyền đúng chuỗi `HARDWARE_CONTROL_APPROVED`.
- Khung tọa độ: ENU của Gazebo ↔ NED của ArduPilot bằng `frames.enu_to_ned`/`ned_to_enu`; neo đo từ ground truth Gazebo lúc sẵn sàng, không dùng vị trí spawn.
- SITL thành công **không** được gọi là sẵn sàng bay thật; kết quả chỉ ghi `mode='ardupilot'`, `firmware='ArduPilot SITL'`.
- Chạy trên laptop của chủ dự án (có Gazebo/ArduPilot); không chạy được trong môi trường đám mây.

## Review Focus
1. Mất heartbeat từ máy bay giữa chuyến → dừng gửi mục tiêu mới, gửi LAND đúng một lần, ghi lỗi (Task 4).
2. Gốc EKF/home đổi hoặc EKF lệch ground truth giữa chuyến → hủy (Task 2, 4).
3. `arm` bị từ chối do PreArm → lỗi nêu nội dung STATUSTEXT gần nhất, không thử lại, không để máy bay đang arm (Task 3, 4).
4. Lệnh `takeoff` bị bỏ qua, máy bay vẫn nằm đất → thất bại `TAKEOFF_NOT_AIRBORNE` đúng hạn (Task 4).
5. Cổng 5760/9002 đang bị phiên SITL khác dùng → từ chối khởi động, không giết tiến trình lạ (Task 6).

## File Structure
- Create: `pso_flight_demo/ardupilot_safety.py`, `mavlink_link.py`, `ardupilot_worker.py`, `ardupilot_runtime.py`, `ardupilot_adapter.py`; `scripts/ardupilot_smoke.py`; `tests/fixtures/planner_regression/*.json`; `pso_flight_demo/tests/{test_planner_regression,test_ardupilot_safety,test_mavlink_link,test_ardupilot_worker,test_ardupilot_adapter,test_ardupilot_wiring}.py`, `pso_flight_demo/tests/mavlink_fakes.py`; `docs/ardupilot_sitl_findings.md`, `docs/ARDUPILOT_SITL_GUIDE_VI.md`.
- Modify: `pso_flight_demo/gazebo_runner.py:94` (`GazeboSession.__init__`), `pso_flight_demo/sensor_witness.py` (`SensorWitness.__init__`), `pso_flight_demo/e2e.py` (lines ~69, 171, 210-217, 269-277), `scripts/research_benchmark.py` (lines ~30-45, 97, 118), `scripts/audit_visual_comparison.py:92`, `scripts/audit_random8_evidence.py:51`, `requirements.txt`, `README.md` (mục Hardware boundary).

### Task 1: Nhánh làm việc và hồi quy planner
**Files:** Create `tests/fixtures/planner_regression/{warehouse,obstacle,random8}.json`; Test `pso_flight_demo/tests/test_planner_regression.py`; Modify `requirements.txt`.
**Interfaces:** Produces: fixture `{ "standard_raw_sha256": str, "enhanced_raw_sha256": str }` mỗi world; test chạy lại `plan` và so sánh.
- [ ] **Step 1:** `git switch -c feature/mavlink-flight-layer` từ `feature/pso-gazebo-end-to-end`; chạy `python3 -m unittest discover -s pso_flight_demo/tests 2>&1 | tail -5` và ghi số test đạt/lỗi vào `docs/ardupilot_sitl_findings.md` mục "Baseline tests" (đây là mốc so sánh cho Task 7).
- [ ] **Step 2:** Với mỗi world, chạy `python scripts/research_benchmark.py plan --world <id> --scenario baseline --seeds <42|42|43> --output-root runs/plan_regression_<id>_$(date +%Y%m%d_%H%M%S)`; tính sha256 của `standard_raw.csv` và `enhanced_raw.csv` trong thư mục tag sinh ra; lưu vào 3 file fixture. Expected: mỗi fixture có 2 giá trị 64 ký tự hex.
- [ ] **Step 3: Test** `test_planner_outputs_unchanged` (lặp cho 3 world): chạy lại lệnh `plan` vào thư mục tạm, `self.assertEqual(sha256(standard_raw.csv), fixture["standard_raw_sha256"])` và tương tự enhanced. Run: `python3 -m unittest pso_flight_demo.tests.test_planner_regression -v` → PASS.
- [ ] **Step 4:** Thêm `pymavlink>=2.4,<3` vào `requirements.txt` (chưa có trong `.venv`; ghi chú: ArduPilot prereqs đã cài vào Python người dùng, kiểm tra `python3 -c "import pymavlink"` thật).
- [ ] **Step 5: Commit** `git add tests/fixtures pso_flight_demo/tests/test_planner_regression.py requirements.txt docs/ && git commit -m "test: pin planner outputs before MAVLink work"`.

### Task 2: Kiểm tra an toàn thuần (`ardupilot_safety.py`)
**Files:** Create `pso_flight_demo/ardupilot_safety.py`; Test `pso_flight_demo/tests/test_ardupilot_safety.py`.
**Interfaces:** Produces: `ESTIMATOR_REQUIRED_FLAGS: int`; `ekf_ok(flags: int) -> bool`; `class AnchorMonitor(offset_ned: tuple, tolerance_m: float = 0.5)` với `.check(ekf_ned: tuple, truth_enu: tuple) -> float` (ném `ValueError("ANCHOR_DRIFT")`); `readiness(s: dict) -> list[str]`. Consumes: `frames.enu_to_ned`.
- [ ] **Step 1: Test**
```python
def test_ekf_ok(self):
    self.assertTrue(ekf_ok(0b111111)); self.assertFalse(ekf_ok(0b011111))
    self.assertFalse(ekf_ok(0b111111 | 1024))   # GPS glitch
def test_anchor(self):
    m = AnchorMonitor((1, 2, 0), 0.5)           # truth_enu (2,1,3) -> NED (1,2,-3) -> expected EKF (2,4,-3)
    self.assertAlmostEqual(m.check((2.1, 4.0, -3.0), (2, 1, 3)), 0.1)
    with self.assertRaisesRegex(ValueError, "ANCHOR_DRIFT"): m.check((3.0, 4.0, -3.0), (2, 1, 3))
def test_readiness(self):  # s = dict(heartbeat_age, system_status, armed, ekf_flags, gps_fix, position_age, truth_age)
    good = dict(heartbeat_age=.2, system_status=3, armed=False, ekf_flags=63, gps_fix=3, position_age=.1, truth_age=.1)
    self.assertEqual(readiness(good), [])
    self.assertEqual(readiness({**good, "armed": True}), ["ARMED"])
    self.assertEqual(readiness({**good, "ekf_flags": 31, "gps_fix": 2}), ["EKF_FLAGS", "GPS_FIX"])
    self.assertEqual(readiness({**good, "heartbeat_age": 2.0}), ["HEARTBEAT_STALE"])
```
- [ ] **Step 2:** Run `python3 -m unittest pso_flight_demo.tests.test_ardupilot_safety -v` → FAIL (module chưa có).
- [ ] **Step 3: Implement** theo chữ ký trên. `ESTIMATOR_REQUIRED_FLAGS = 63` (ATTITUDE|VELOCITY_HORIZ|VELOCITY_VERT|POS_HORIZ_REL|POS_HORIZ_ABS|POS_VERT_ABS); `ekf_ok` còn yêu cầu không có bit CONST_POS_MODE(128), GPS_GLITCH(1024), ACCEL_ERROR(2048). `readiness` trả các mã: `HEARTBEAT_STALE` (>1,5 s), `NOT_STANDBY` (system_status ≠ 3), `ARMED`, `EKF_FLAGS`, `GPS_FIX` (<3), `POSITION_STALE` (>0,3 s), `TRUTH_STALE` (>0,3 s), theo thứ tự này. Các hằng số cờ được xác nhận bằng bằng chứng SITL ở Task 5, sửa tại đây nếu khác.
- [ ] **Step 4:** Run test → PASS. **Step 5: Commit** `feat: pure ArduPilot readiness and anchor checks`.

### Task 3: Lớp MAVLink (`mavlink_link.py`)
**Files:** Create `pso_flight_demo/mavlink_link.py`, `pso_flight_demo/tests/mavlink_fakes.py` (`FakeConnection` giả `recv_match`, `target_system`, `mav.*_send` và ghi lại mọi thông điệp gửi); Test `pso_flight_demo/tests/test_mavlink_link.py`.
**Interfaces:** Produces: `class MavlinkLink(connection, *, source_system=245, source_component=190, clock=time.monotonic)`; `MavlinkLink.open(link: str, baud: int | None = None, confirm_hardware: str = "") -> MavlinkLink`; `pump(timeout: float = 0.02) -> None`; `heartbeat_if_due() -> None`; `heartbeat() -> Heartbeat | None` (`dataclass(frozen=True) Heartbeat(custom_mode:int, armed:bool, system_status:int, received:float)`, chỉ từ máy bay, bỏ qua `MAV_TYPE_GCS`); `local_position() -> tuple[float,float,float,float] | None` (x,y,z NED, thời điểm nhận); `ekf_flags() -> int | None`; `gps_fix() -> int | None`; `ack(command: int, since: float) -> int | None`; `statustexts(n: int = 5) -> list[str]`; `set_mode(mode_id: int)`; `arm()`; `takeoff(alt_m: float)`; `send_position_ned(ned: tuple)`; `commands: list[dict]`.
- [ ] **Step 1: Test** (mỗi cái một hàm): `test_position_target_encoding` (gọi `send_position_ned((1,2,-3))` → thông điệp `SET_POSITION_TARGET_LOCAL_NED` có `coordinate_frame == 1`, `type_mask == 3576`, `x,y,z == 1,2,-3`); `test_commands_sent_once` (`set_mode(4)` → đúng một `COMMAND_LONG` command 176, param1 1, param2 4; `arm()` → command 400 param1 1; `takeoff(10)` → command 22 param7 10; `commands` có 3 mục); `test_gcs_heartbeat_ignored` (heartbeat `type=6` không thành `heartbeat()`); `test_open_refuses_hardware_without_confirmation` (`open("/dev/ttyAMA0", 921600)` ném `ValueError`; truyền `confirm_hardware="HARDWARE_CONTROL_APPROVED"` thì được chấp nhận, kết nối tiêm bằng patch `mavutil.mavlink_connection`; `open("tcp:127.0.0.1:5760")` không cần xác nhận); `test_statustext_ring` (30 STATUSTEXT → `statustexts(5)` trả 5 mới nhất, đúng thứ tự); `test_ack_after_since` (ACK cũ hơn `since` bị bỏ qua).
- [ ] **Step 2:** Run `python3 -m unittest pso_flight_demo.tests.test_mavlink_link -v` → FAIL.
- [ ] **Step 3: Implement.** Dùng `pymavlink.mavutil`; `pump` đọc hết hàng đợi, lưu `latest[type] = (recv_time, msg)`; `local_position` từ `LOCAL_POSITION_NED`, `ekf_flags` từ `EKF_STATUS_REPORT.flags`, `gps_fix` từ `GPS_RAW_INT.fix_type`. Lệnh qua `command_long_send(target_system, target_component, ...)`; `set_mode` dùng command 176 (DO_SET_MODE, param1=1, param2=mode_id). `type_mask=3576` (chỉ vị trí, bỏ yaw) theo tài liệu ArduPilot "Copter Commands in Guided Mode".
- [ ] **Step 4:** Run test → PASS. **Step 5: Commit** `feat: MAVLink link wrapper with hardware confirmation gate`.

### Task 4: Worker bay (`ardupilot_worker.py`)
**Files:** Create `pso_flight_demo/ardupilot_worker.py`; Test `pso_flight_demo/tests/test_ardupilot_worker.py` (dùng `FakeConnection` cộng một mô phỏng vật lý đơn giản trong test: máy bay lên theo lệnh takeoff và bám mục tiêu vị trí).
**Interfaces:** Consumes: `MavlinkLink` (Task 3), `ardupilot_safety` (Task 2), `safety.Freshness`, `safety.mode_confirmed`, `groundtruth.GazeboPoseObserver`, `geometry.AABB`/`FlightEnvironment`, `frames.enu_to_ned`/`ned_to_enu`. Produces: `execute(config: dict, link: MavlinkLink, truth: Callable[[], dict | None], clock=time.monotonic, sleep=time.sleep) -> dict` (`truth()` trả `dict(wall, sim, point)` như `px4_worker`); `main() -> int` (đọc `config.json` từ `sys.argv[1]`, mở `MavlinkLink.open(config["link"])`, đăng ký `GazeboPoseObserver`); hằng số `GUIDED = 4`, `LAND = 9`. `config` khóa: `algorithm, route, world, model, link, timeout, output, floor_z, bounds, obstacles, radius, margin`. Kết quả: các khóa của `px4_worker` (`success, route_completed, status, error, commands, acknowledgements, events, waypoint_arrivals, max_target_error_m, route_cross_track_rms_m, ...`) cộng `mode="ardupilot"`, `firmware="ArduPilot SITL"`, **không** có `px4_flight`.
- Trạng thái: `readiness → mode → arm → takeoff → follow → hover → landing`. Readiness: `ardupilot_safety.readiness(...) == []` trong 45 s, đặt `offset = ekf_ned − enu_to_ned(truth_point)`; `mode`: `set_mode(GUIDED)` rồi chờ `mode_confirmed` (ACK 0 và heartbeat `custom_mode == 4`, 3 s); `arm`: một lệnh, chờ ACK 0 và `armed` (10 s); `takeoff`: `takeoff(alt)` với `alt = −(offset + enu_to_ned(route[0]))[2]`, rồi chờ ground truth lên ≥ 0,15 m trong 8 s và đạt `route[0]`; `follow/hover/landing`: giống `px4_worker` (gửi `send_position_ned` 20 Hz, tới điểm khi `distance < .18` và sai lệch thế giới `< .30`, treo 2 s mô phỏng tại đích) nhưng hạ cánh bằng `set_mode(LAND)` và xác nhận qua heartbeat `custom_mode == 9`, landed + disarmed trong 40 s. Hạ cánh khẩn cấp khi lỗi: nếu đang arm, `set_mode(LAND)` một lần và chờ tối đa 15 s.
- [ ] **Step 1: Test** (mỗi cái một hàm, `config` mẫu 3 waypoint, một AABB): `test_nominal_flight_succeeds` (`result["success"] is True`, `result["mode"] == "ardupilot"`, thứ tự `commands` = DO_SET_MODE 4, arm, takeoff, DO_SET_MODE 9, `"px4_flight" not in result`); `test_heartbeat_lost_mid_flight_lands_once` (ngừng heartbeat khi `state == "follow"` → `success False`, `error` chứa `STALE`, đúng một `DO_SET_MODE` 9, không có `send_position_ned` sau lúc mất); `test_mode_not_confirmed` (heartbeat vẫn `custom_mode 0` → lỗi chứa `ACK/mode timeout`, không có lệnh arm); `test_arm_rejected_reports_statustext` (ACK arm = 4, STATUSTEXT `"PreArm: GPS ..."` → `error` chứa `PreArm: GPS`, không có lệnh takeoff, đúng một lệnh arm); `test_anchor_drift_aborts` (EKF nhảy 1 m so với ground truth → `error` chứa `ANCHOR_DRIFT`); `test_envelope_intersection` (ground truth đi vào AABB phồng → `error` chứa `Measured vehicle envelope intersects obstacle AABB/bounds`); `test_takeoff_ignored` (máy bay không rời đất → `error` chứa `TAKEOFF_NOT_AIRBORNE`, sau tối đa 8 s mô phỏng); `test_disarm_in_flight` (disarm giữa chuyến → `error` chứa `Disarmed before route completion`).
- [ ] **Step 2:** Run `python3 -m unittest pso_flight_demo.tests.test_ardupilot_worker -v` → FAIL.
- [ ] **Step 3: Implement** `execute`/`main`; tái dùng cách ghi `execution.json`, `telemetry.csv`, `measured_track.jsonl`, `flight_status.json` và công thức cross-track của `px4_worker.py` (đọc file đó, giữ tên cột nguyên văn). Sửa hằng số Task 2/3 nếu Task 5 cho thấy khác.
- [ ] **Step 4:** Run test → PASS. **Step 5: Commit** `feat: ArduPilot MAVLink flight worker with fault tests`.

### Task 5: Khảo sát SITL thật và chốt hằng số (thủ công, trên laptop)
**Files:** Create `scripts/ardupilot_smoke.py`, `docs/ardupilot_sitl_findings.md`; Modify `ardupilot_safety.py`, `ardupilot_worker.py` nếu số liệu khác giả định.
**Interfaces:** Consumes: `MavlinkLink`. Produces: `findings.json` + mục trong `docs/ardupilot_sitl_findings.md` ghi **giá trị đo được** của: cờ `EKF_STATUS_REPORT` khi sẵn sàng, bit `PREARM_CHECK` trong `SYS_STATUS` (có/không), `custom_mode` GUIDED/LAND, kết quả ACK của DO_SET_MODE/arm/takeoff, `GPS_GLOBAL_ORIGIN`, dòng lệnh `arducopter` chính xác, tên model và cổng của plugin Gazebo, danh sách topic cảm biến của model (`gz topic -l`).
- [ ] **Step 1:** Mở Gazebo `gz sim -v4 -r iris_runway.sdf` và SITL `cd ~/ardupilot/ArduCopter && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console`; chép dòng `SIM_VEHICLE: Run ArduCopter ...` và các cổng vào findings. Expected: Iris nằm trên đường băng trong Gazebo.
- [ ] **Step 2:** Viết `scripts/ardupilot_smoke.py`: mở `MavlinkLink.open("tcp:127.0.0.1:5760")` (tắt MAVProxy hoặc dùng cổng SERIAL khác nếu 5760 bận), đợi `readiness`, in giá trị các mục trên, thực hiện GUIDED → arm → takeoff 5 m → chờ ≥ 4 m → LAND, ghi `runs/ardupilot_smoke_<giờ>/findings.json`. Run: `python scripts/ardupilot_smoke.py`. Expected: máy bay trong Gazebo lên ~5 m rồi hạ, `findings.json` đủ các trường.
- [ ] **Step 3:** Đối chiếu từng giá trị với giả định ở Task 2–4 và các mục `[VERIFY]` của spec (§8): reset gốc EKF, hết hạn lệnh vị trí, GCS failsafe/heartbeat, hỗ trợ Ubuntu 24.04. Sửa hằng số/mã nếu khác, chạy lại `python3 -m unittest pso_flight_demo.tests.test_ardupilot_safety pso_flight_demo.tests.test_ardupilot_worker -v` → PASS. Ghi mọi chỗ khác biệt vào findings.
- [ ] **Step 4: Commit** `docs: record ArduPilot SITL findings and fix constants`.

### Task 6: Runtime và adapter SITL
**Files:** Create `pso_flight_demo/ardupilot_runtime.py`, `pso_flight_demo/ardupilot_adapter.py`; Modify `gazebo_runner.py:94` (thêm tham số từ khóa `model_paths=(), plugin_paths=()` nối vào `GZ_SIM_RESOURCE_PATH`/`GZ_SIM_SYSTEM_PLUGIN_PATH`, mặc định giữ hành vi cũ), `sensor_witness.py` (thêm tham số `streams` mặc định bộ 4 cảm biến hiện tại; ArduPilot truyền các topic ghi ở Task 5); Test `pso_flight_demo/tests/test_ardupilot_adapter.py`.
**Interfaces:** Produces: `ardupilot_runtime.inspect_runtime() -> dict(ready: bool, error?: str, arducopter: str, plugin: str, modules: dict)` (biến môi trường `PSO_ARDUPILOT_ROOT` mặc định `~/ardupilot`, `PSO_ARDUPILOT_GAZEBO_ROOT` mặc định `~/ardupilot_gazebo`); `ardupilot_runtime.arducopter_command(root: Path, instance: int = 0, home: str = "") -> list[str]` (dựng từ dòng lệnh đo ở Task 5); `ardupilot_runtime.ensure_ports_free(ports=(5760, 9002)) -> None` (ném `RuntimeError("PORT_IN_USE:<cổng>")`); `ardupilot_adapter.execute(args, world, environment, route, output, routes=None) -> dict` (cùng chữ ký `px4_adapter.execute`).
- [ ] **Step 1: Test:** `test_ports_in_use_refused` (bind một socket vào cổng tạm rồi `ensure_ports_free((port,))` → `RuntimeError` chứa `PORT_IN_USE`); `test_arducopter_command_matches_findings` (so sánh với dòng lệnh chép trong `docs/ardupilot_sitl_findings.md`: cùng `--model JSON`, `--defaults`, `-I0`); `test_inspect_runtime_reports_missing` (root không tồn tại → `ready False`, `error` nêu đường dẫn).
- [ ] **Step 2:** Run → FAIL. **Step 3: Implement.** `execute` làm giống `px4_adapter.execute` (đọc file đó): tạo thư mục output mới (`exist_ok=False`), `ensure_ports_free`, dựng world bằng `px4_adapter.simulation_world`, mở `GazeboSession(... model_paths=[<ardupilot_gazebo>/models, <ardupilot_gazebo>/worlds], plugin_paths=[<ardupilot_gazebo>/build])`, spawn model của plugin (tên ghi ở Task 5) đặt tên `pso_iris` tại `[start_x, start_y, floor_z+.24]` sau khi kiểm tra cột spawn như `px4_adapter`, chờ `SensorWitness`, `sim.spawn_process(arducopter_command(...), 'arducopter.log')`, ghi `flight_config.json`, chạy worker bằng `[sys.executable, '-u', '-m', 'pso_flight_demo.ardupilot_worker', str(config_path)]`, vòng đợi/đọc log/`overlay.track` như bản PX4, đọc `execution.json` và trả về. Không kill tiến trình không do phiên sở hữu.
- [ ] **Step 4:** Run `python3 -m unittest pso_flight_demo.tests.test_ardupilot_adapter pso_flight_demo.tests.test_raw_pso_gazebo pso_flight_demo.tests.test_session_launcher -v` → PASS (hai bộ sau chứng minh `GazeboSession` không hồi quy). **Step 5: Commit** `feat: ArduPilot SITL runtime and adapter`.

### Task 7: Nối vào CLI và benchmark
**Files:** Modify `e2e.py`, `scripts/research_benchmark.py`, `scripts/audit_visual_comparison.py:92`, `scripts/audit_random8_evidence.py:51`; Test `pso_flight_demo/tests/test_ardupilot_wiring.py`.
**Interfaces:** Consumes: `ardupilot_adapter.execute`, `ardupilot_runtime.inspect_runtime`. Produces: `--mode ardupilot` (cả `e2e.py demo` và `research_benchmark.py`), đối số `--ardupilot-root`, `--ardupilot-gazebo-root`, `--ardupilot-timeout` (mặc định 180 như `--px4-timeout` của benchmark), `doctor --ardupilot`; kết quả ghi vào `out/<algorithm>/ardupilot/` và khóa `route["ardupilot_attempt"]`.
- [ ] **Step 1: Test:** `test_e2e_accepts_ardupilot_mode` (parser chấp nhận `--mode ardupilot`); `test_benchmark_argv_for_ardupilot` (`argv(...)` trong `research_benchmark.py` chứa `--mode ardupilot` và `--ardupilot-timeout 180`, không chứa `--show-variants`); `test_non_baseline_preflight_applies_to_ardupilot` (kịch bản không phải baseline vẫn chạy `px4_candidate_preflight` khi mode là `ardupilot`); `test_audits_recognise_ardupilot_directory` (hai script kiểm toán coi thư mục `ardupilot` như `px4`).
- [ ] **Step 2:** Run → FAIL. **Step 3: Implement** theo các điểm sửa trong danh sách Files; tái dùng `validate_px4_scenario` (kiểm tra hình học, không phụ thuộc firmware). Không đổi nhánh `px4`.
- [ ] **Step 4:** Run toàn bộ `python3 -m unittest discover -s pso_flight_demo/tests` → số đạt không thấp hơn mốc ở Task 1; chạy lại `test_planner_regression` → PASS. **Step 5: Commit** `feat: add ardupilot mode to CLI and benchmark`.

### Task 8: Chạy SITL đầy đủ và tài liệu
**Files:** Create `docs/ARDUPILOT_SITL_GUIDE_VI.md`; Modify `README.md` (mục Hardware boundary), `docs/ardupilot_sitl_findings.md`.
- [ ] **Step 1:** `python -m pso_flight_demo doctor --ardupilot` → `ready: true`. 
- [ ] **Step 2:** Với từng world: `python scripts/research_benchmark.py demo --world <warehouse|obstacle|random8> --scenario baseline --mode ardupilot --algorithms both --headless --output-root runs/ardupilot_<world>_$(date +%Y%m%d_%H%M%S)`. Expected: mỗi thuật toán có `execution.json` với `mode: "ardupilot"`; ghi PASS/FAIL thật vào `docs/ardupilot_sitl_findings.md` (kể cả thất bại và `max_target_error_m`, `route_cross_track_max_m`); không sửa ngưỡng để cho đạt.
- [ ] **Step 3:** Viết `docs/ARDUPILOT_SITL_GUIDE_VI.md` (cài đặt đã dùng, lệnh chạy, cổng, giới hạn, ranh giới: SITL ≠ sẵn sàng bay thật, kết nối thật cần `HARDWARE_CONTROL_APPROVED`, chưa đo hiệu năng PSO trên Raspberry Pi); cập nhật `README.md`.
- [ ] **Step 4:** Chạy lại toàn bộ test và `test_planner_regression`. **Step 5: Commit** `docs: ArduPilot SITL results and guide`; báo kết quả cho chủ dự án để cập nhật tài liệu dự án (decision log, unresolved questions).
