# Hướng dẫn chạy ArduPilot SITL + Gazebo (chế độ `--mode ardupilot`)

Ngày: 2026-12-03 · Nhánh `feature/mavlink-flight-layer` · Số đo chi tiết: [ardupilot_sitl_findings.md](ardupilot_sitl_findings.md)

> **Ranh giới:** đây chỉ là mô phỏng (ArduPilot SITL + Gazebo Harmonic). Kết quả ghi `mode: "ardupilot"`, `firmware: "ArduPilot SITL"` và **không** chứng minh drone thật sẵn sàng bay. Chưa có phần cứng; chưa đo hiệu năng PSO trên Raspberry Pi.

## 1. Cài đặt đã dùng (máy chủ dự án)
- Ubuntu 24.04.5 LTS, Gazebo Sim 8.15.0, Python 3.12.3.
- ArduPilot tại `~/ardupilot` (ArduCopter, commit `da4c6314`), đã build `build/sitl/bin/arducopter`.
- Plugin `~/ardupilot_gazebo` đã build (`build/libArduPilotPlugin.so`, model `iris_with_ardupilot`).
- `pymavlink` 2.4.50 cho `/usr/bin/python3` (trong `~/.local`). Worker MAVLink chạy bằng `/usr/bin/python3` (đổi được bằng `PSO_ARDUPILOT_PYTHON`); planner vẫn chạy trong `.venv`.
- Đường dẫn khác: `--ardupilot-root` / `PSO_ARDUPILOT_ROOT`, `--ardupilot-gazebo-root` / `PSO_ARDUPILOT_GAZEBO_ROOT`.

## 2. Kiểm tra môi trường (không mở mô phỏng)
```bash
cd ~/Documents/VGU_Project_Drone/LUT_PSO_3D_Recreation
source .venv/bin/activate
export PYTHONPATH=/usr/lib/python3/dist-packages
python -m pso_flight_demo doctor --ardupilot
```
Phải thấy `"ready": true`.

## 3. Chạy benchmark baseline
Tắt mọi phiên Gazebo/SITL/MAVProxy khác trước (cổng 5760, 5762, 5763, 9002 phải trống; nếu bận chương trình dừng với `PORT_IN_USE` và **không** tắt tiến trình của người khác). Mỗi lần chạy dùng thư mục mới:
```bash
python scripts/research_benchmark.py demo --world warehouse --scenario baseline --mode ardupilot --algorithms both --headless --output-root runs/ardupilot_warehouse_$(date +%Y%m%d_%H%M%S)
python scripts/research_benchmark.py demo --world obstacle  --scenario baseline --mode ardupilot --algorithms both --headless --output-root runs/ardupilot_obstacle_$(date +%Y%m%d_%H%M%S)
python scripts/research_benchmark.py demo --world random8   --scenario baseline --mode ardupilot --algorithms both --headless --output-root runs/ardupilot_random8_$(date +%Y%m%d_%H%M%S)
```
Chạy lần lượt, không song song (plugin Gazebo chỉ hỗ trợ instance 0 / UDP 9002). Mỗi lượt khoảng 1–2 phút cho mỗi thuật toán. Bỏ `--headless` để xem cửa sổ Gazebo.

Bằng chứng mỗi thuật toán nằm ở `<output-root>/demo_ardupilot_<world>_.../<standard|enhanced>/ardupilot/`: `execution.json`, `telemetry.csv`, `measured_track.jsonl`, `anchor.json`, `flight_config.json`, `gazebo/arducopter.log`, `gazebo/mavlink_worker.log`.

## 4. Chương trình làm gì
1. Mở Gazebo do dự án sở hữu, spawn `iris_with_ardupilot` tên `pso_iris`, kiểm tra IMU có dữ liệu.
2. Chạy `arducopter` (không MAVProxy) với đúng dòng lệnh `sim_vehicle.py` đã in trên máy này; thư mục làm việc mới mỗi lần, nên tham số luôn là mặc định `copter.parm` + `gazebo-iris.parm`. **Không ghi tham số ArduPilot nào.**
3. Worker nối `tcp:127.0.0.1:5760`. Sau heartbeat STANDBY đầu tiên, xin 4 luồng tin bằng `SET_MESSAGE_INTERVAL` (10 Hz, một lần).
4. Sẵn sàng (tối đa 45 s): heartbeat mới, STANDBY, chưa arm, cờ EKF đủ, GPS fix ≥ 3, **PREARM** của ArduPilot đạt, vị trí và ground truth mới (≤ 0,3 s). Neo khung tọa độ đo từ ground truth Gazebo.
5. GUIDED → ARM → TAKEOFF → bám waypoint (20 Hz, tới điểm khi < 0,18 m theo ước lượng và < 0,30 m theo ground truth) → lơ lửng 2 s → LAND. Mỗi lệnh chế độ/arm/takeoff/land gửi **một** lần.
6. Hủy và LAND (một lần) nếu: mất heartbeat/dữ liệu > 1,5 s, ground truth > 1,0 s, EKF hỏng, EKF lệch ground truth > 0,5 m, rời GUIDED, bị disarm, chạm vùng vật cản phồng, đứng yên 20 s, quá hạn.

## 5. Cổng
| Cổng | Dùng cho |
|---|---|
| TCP 5760 | SERIAL0 của `arducopter -I0` — worker MAVLink |
| TCP 5762 / 5763 | SERIAL1 / SERIAL2 (smoke test thủ công dùng 5762 khi MAVProxy chiếm 5760) |
| UDP 9002 | plugin `ardupilot_gazebo` ↔ SITL (JSON) |

## 6. Kết nối thật (chưa dùng)
`MavlinkLink.open()` từ chối mọi kết nối không phải loopback (cổng serial như `/dev/ttyAMA0`, IP khác) trừ khi truyền đúng chuỗi `HARDWARE_CONTROL_APPROVED`. Worker benchmark **không bao giờ** truyền chuỗi này. Với tham số mặc định đo được, `FS_GCS_ENABLE = 0` (ArduPilot không tự phản ứng khi mất máy tính đồng hành) — cần xem lại trước khi bay thật.

## 7. Giới hạn đã biết
- Kịch bản khác `baseline` (`cylinders_avoidance`, `multi_obstacle`) đã chạy ngày 2026-12-04 nhưng **24/24 chuyến bị hủy** vì tâm xe vượt biên lập kế hoạch (trần z = 3,2 m hoặc biên ngang); xem `docs/optimization/O2_RESULTS.md`. `px4_candidate_preflight` chỉ kiểm tra Standard/Enhanced ở seed của kịch bản.
- Chưa có cách riêng phát hiện "EKF đổi gốc" qua MAVLink; đang dựa vào so sánh EKF với ground truth (0,5 m).
- Hết hạn lệnh vị trí (`GUID_TIMEOUT` = 3 s) chưa đo hành vi.
- Chạy `--headless` không có ảnh chụp, nên hai script audit dùng ảnh chưa chạy trên các lần này.
- Chế độ `px4` vẫn còn nguyên, chưa gỡ.

## 8. Tối ưu hóa (O1–O3): các lệnh
Cùng môi trường như mục 2. Mỗi lần một `--output-root` mới. Kết quả và kết luận: `docs/optimization/O1_RESULTS.md`, `O2_RESULTS.md`, `O3_RESULTS.md`.
```bash
# Thống kê nhiều seed (không mở Gazebo); --resume <thư mục> để chạy tiếp khi bị ngắt
python3 scripts/multi_seed_study.py --worlds all --algorithms standard enhanced enhanced_clearance --seeds 20-49 --d-safe 0.45 --lam 10 --output-root runs --label ten_moi
# Bay SITL với kiểu bám "cà rốt" (mặc định vẫn là waypoint)
python scripts/research_benchmark.py demo --mode ardupilot --headless --world warehouse --scenario baseline --algorithms both --follow carrot --carrot-speed 1.0 --output-root runs/ardupilot_carrot_$(date -u +%Y%m%dT%H%M%SZ)
# Bay biến thể khoảng cách an toàn (mở rộng, không thuộc bản tái hiện luận văn); --seeds cho demo là tùy chọn
python scripts/research_benchmark.py demo --mode ardupilot --headless --world random8 --scenario baseline --algorithms all --d-safe 0.45 --clearance-weight 10 --output-root runs/ardupilot_all_$(date -u +%Y%m%dT%H%M%SZ)
# Đường rút gọn có chứng nhận (không khuyến nghị với --follow waypoint, xem O3_RESULTS.md)
python scripts/research_benchmark.py demo --mode ardupilot --headless --world obstacle --scenario baseline --algorithms both --path simplified --output-root runs/ardupilot_simpl_$(date -u +%Y%m%dT%H%M%SZ)
# Chỉ số bám đường từ telemetry có sẵn
python3 scripts/tracking_metrics.py runs/<...>/<thuật toán>/ardupilot --csv /đường/dẫn/mới.csv
```
Kết luận đã đo (SITL): không tốc độ `carrot` nào đạt quy tắc khai báo trước → giữ `waypoint`; đường rút gọn + waypoint gây ANCHOR_DRIFT (warehouse) và vào vùng đệm (random8).
