> **Suite hiện hành (2026-10-27):** Warehouse, Obstacle và **Random 8 Obstacles**. Xem [hướng dẫn ba world](THREE_WORLD_SIMULATION_GUIDE_VI.md), [manifest](config/research_worlds.json) và [bằng chứng tránh vật cản](RANDOM8_AVOIDANCE_VALIDATION_REPORT.md). Nội dung/kết quả dưới đây là tài liệu lịch sử của cấu hình đã ghi nhận; Sparse trùng Warehouse và Dense 90 không còn là World 3 đang dùng. Không suy diễn kết quả cũ sang World 3 mới.

# Hướng dẫn chạy PX4 SITL với Standard PSO và Enhanced PSO

Đã kiểm tra trên Ubuntu 24.04.5, Python 3.12.3, Gazebo 8.15.0, ROS 2 Jazzy và PX4 `v1.18.0-beta1-834-gb3e343c153`. Chỉ dùng mô phỏng. Không cần nối CubeBlack, ESC hoặc bất kỳ phần cứng bay nào.

Lỗi cũ là tiến trình Offboard gọi `python3` theo PATH của `.venv`, trong khi `pymavlink` nằm trong Python hệ thống. Tiến trình thoát trước khi bay, ứng dụng dọn các tiến trình của nó và đóng Gazebo. Bản sửa giữ planner/replay trong `.venv`, nhưng chọn `/usr/bin/python3` cho ROS/PX4 worker, kiểm tra dependency trước khi mở Gazebo và in tiến độ/lỗi ra Terminal. Không cài lại môi trường và không thay đổi thuật toán PSO.

## Bước 1 — Mở dự án

Mở Ubuntu Terminal trên màn hình Desktop rồi chạy:

```bash
cd /home/phuocdat/Documents/VGU_Project_Drone/LUT_PSO_3D_Recreation
```

## Bước 2 — Chuẩn bị môi trường

Chạy lần lượt trong cùng một Terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/phuocdat/ros2_px4_ws/install/setup.bash
source .venv/bin/activate
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages"
PSO_WORLD="$PWD/simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf"
command -v python3
```

Dòng cuối phải trỏ đến `.venv/bin/python3` của dự án. Dòng PYTHONPATH cho phép planner trong venv dùng các Gazebo bindings đã được cài bởi Ubuntu; không thay đổi file venv. Nếu cấu hình Gazebo hiện tại đã hoạt động thì vẫn giữ nguyên cấu hình đó. Không cần chạy pip, apt hay nâng cấp PX4/ROS/Gazebo.

Ứng dụng tự cấp GZ_PARTITION, ROS_DOMAIN_ID, namespace, cổng DDS, đường dẫn model/plugin và thư mục PX4 rootfs riêng cho từng lượt. Không tự mở thêm PX4 hoặc MicroXRCEAgent cho lệnh demo này. ROS worker dùng Python hệ thống một cách tường minh; vì vậy `import pymavlink` trong chính venv có thể vẫn không có, nhưng `doctor --px4` phải thành công.

## Bước 3 — Kiểm tra trước khi chạy

```bash
python3 -m pso_flight_demo doctor --px4
ps -eo pid,ppid,comm | rg 'px4|MicroXRCEAgent|gz|ruby' || true
```

Kết quả cần thấy trong `px4_runtime`: `ready: true`, `executable: /usr/bin/python3`, các module `pymavlink.mavutil`, `px4_msgs.msg`, `rclpy`, `gz.transport13` có đường dẫn thật. `stderr` của probe không được có ModuleNotFoundError. Phần đầu vẫn ghi interpreter của planner là `.venv/bin/python3` — đây là đúng.

Trên Ubuntu Desktop, kiểm tra `gui.x11`/`gui.wayland`. Kết nối socket PASS chưa tự chứng minh đã render; quan sát cửa sổ và ảnh chụp khi demo chạy. Nếu đang ở môi trường Agent bị chặn socket, chạy các lệnh GUI ở Terminal Desktop; `--headless` dùng để kiểm tra phần mô phỏng không cần màn hình.

Lệnh `ps` chỉ xem tiến trình. Có tiến trình khác không đồng nghĩa phải tắt chúng; ứng dụng dùng các phiên riêng. Không dùng `pkill`, `killall` hoặc tắt toàn bộ Gazebo/PX4.

## Bước 4 — Chạy Standard PSO điều khiển PX4

```bash
python3 -m pso_flight_demo demo \
  --world "$PSO_WORLD" \
  --start -6 -4 3.2 \
  --goal 6 4 3.2 \
  --jitter .4 \
  --path raw \
  --algorithms standard \
  --mode px4 \
  --gui \
  --screenshots \
  --px4-timeout 130 \
  --seed 42
```

Ngay sau khi lệnh kết thúc, kiểm tra mã thoát:

```bash
echo $?
```

Thành công phải là `0` và có dòng `[standard] PASS mode=px4 status=LANDED_AFTER_ROUTE error=None`. Nếu thất bại, mã thoát là `2`, Terminal in FAIL kèm nguyên nhân và đường dẫn evidence. Đừng coi các dòng độ dài đường đi là bằng chứng chuyến bay đã hoàn thành.

## Bước 5 — Chạy Enhanced PSO điều khiển PX4

```bash
python3 -m pso_flight_demo demo \
  --world "$PSO_WORLD" \
  --start -6 -4 3.2 \
  --goal 6 4 3.2 \
  --jitter .4 \
  --path raw \
  --algorithms enhanced \
  --mode px4 \
  --gui \
  --screenshots \
  --px4-timeout 130 \
  --seed 42
```

Cần thấy `[enhanced] PASS mode=px4 status=LANDED_AFTER_ROUTE error=None` và `echo $?` trả về `0`.

## Bước 6 — Chạy cả hai thuật toán lần lượt

```bash
python3 -m pso_flight_demo demo \
  --world "$PSO_WORLD" \
  --start -6 -4 3.2 \
  --goal 6 4 3.2 \
  --jitter .4 \
  --path raw \
  --algorithms both \
  --mode px4 \
  --gui \
  --screenshots \
  --px4-timeout 130 \
  --seed 42
```

Cả hai đều dùng 100 particles × 200 iterations và seed 42. Jitter .4 là cấu hình demo bay đã kiểm tra. Không thay bằng đường spline của Standard trong ví dụ này: raw an toàn nhưng spline của Standard cắt vào vật cản. `--path raw` là lựa chọn có chủ ý.

Mỗi lượt tạo thư mục OUTPUT mới. Không ghi đè thư mục bằng chứng cũ. Nếu dùng `--output`, tên thư mục đó phải chưa tồn tại.

## Bước 7 — Quan sát chuyến bay

Gazebo mở warehouse có tường và các kệ màu. X500 thật của mô phỏng mang tên `pso_x500`; nó không phải drone màu cam/xanh của chế độ replay.

Terminal lần lượt thông báo runtime dependency PASS, PID/cổng/domain, `STATE readiness`, `warmup`, ACK Offboard, ACK arm, `follow`, `WAYPOINT_ARRIVED 0/16` đến `16/16`, `hover`, `landing`, và PASS. Cần quan sát:

1. Drone được spawn trên sàn tại XY=(-6,-4).
2. PX4 khởi tạo và nhận odometry, sau đó arm và cất cánh tới A=(-6,-4,3.2).
3. Drone bay theo các waypoint tới B=(6,4,3.2), đơn vị mét, tọa độ Gazebo ENU.
4. Drone giữ tại đích, nhận lệnh land, hạ xuống và disarm.
5. Lượt Standard đóng các tiến trình của nó, rồi một phiên Gazebo/PX4 mới mở cho Enhanced.

Trên máy đã kiểm tra, mỗi chuyến mất khoảng một phút; thời gian còn phụ thuộc tải máy. Không đóng cửa sổ Gazebo trong lúc đang chạy. Cửa sổ tự đóng sau khi hoàn thành/dọn phiên là bình thường; đóng ngay sau lỗi khác với hoàn thành chuyến bay. ACK riêng lẻ chưa đủ: bộ điều khiển còn kiểm tra trạng thái mode/arm và vị trí đo.

Điểm đến waypoint được xác nhận bằng sai số estimator dưới 0.18 m và sai số vị trí Gazebo dưới 0.30 m. Tại đích còn có giai đoạn hover. Tọa độ odometry PX4 là NED cục bộ, không phải ENU tuyệt đối; `anchor.json` ghi phép đổi gốc đã đo.

## Bước 8 — Đọc kết quả

Lấy đường dẫn từ dòng `OUTPUT=...`. Ví dụ dưới đây đọc lượt kiểm thử đã có sẵn; khi tự chạy, thay `PSO_RUN` bằng OUTPUT mới của mình:

```bash
PSO_RUN="$PWD/runs/repair_both_gui"
python3 -m pso_flight_demo compare "$PSO_RUN"
python3 scripts/verify_evidence.py "$PSO_RUN"
cat "$PSO_RUN/summary.json"
cat "$PSO_RUN/standard/px4/execution.json"
cat "$PSO_RUN/enhanced/px4/execution.json"
tail -n 25 "$PSO_RUN/standard/px4/gazebo/px4.log"
tail -n 30 "$PSO_RUN/enhanced/px4/gazebo/offboard.log"
head -n 5 "$PSO_RUN/standard/px4/telemetry.csv"
find "$PSO_RUN" -name '*.png' -print
```

Trong JSON, xem `success`, `route_completed`, `takeoff_observed`, `waypoint_arrivals`, `acknowledgements`, `goal_error_m`, `actual_route_traveled_m` và `route_cross_track_rms_m`. Độ dài dự kiến nằm ở `raw.length_m`; `actual_traveled_m` gồm cả cất/hạ cánh nên không bằng độ dài route. `runtime.json` ghi interpreter và các module thực sự dùng; `preflight.log` giữ lỗi dependency nếu có. `flight_status.json` cập nhật khi đang bay. `processes.json`/`cleanup.json` nằm trong `px4/gazebo/`.

Đã kiểm thử lượt `runs/repair_both_gui`: 17/17 waypoint cho mỗi thuật toán; goal error Standard khoảng 0.075 m, Enhanced khoảng 0.051 m. Đây là các mẫu đo của lượt đó, không cam kết mọi lượt sẽ có cùng sai số. Dùng Files của Ubuntu để mở các PNG được liệt kê và đối chiếu vị trí drone qua các thời điểm.

Có thể kiểm tra lại replay độc lập bằng lệnh cũ:

```bash
python3 -m pso_flight_demo demo \
  --world "$PSO_WORLD" \
  --start -6 -4 3.2 \
  --goal 6 4 3.2 \
  --algorithms both \
  --path auto \
  --mode replay \
  --gui \
  --seed 42
```

## Bước 9 — Xử lý sự cố

| Hiện tượng | Kiểm tra cụ thể |
|---|---|
| Gazebo mở rồi đóng ngay | Đọc dòng FAIL, `summary.json`, `px4/runtime.json`, `px4/preflight.log`, `px4/gazebo/offboard.log`, `cleanup.json`. Lỗi dependency nay phải được phát hiện trước khi mở GUI. |
| PX4 không khởi tạo | Đọc `px4/gazebo/px4.log` và mã thoát trong `cleanup.json`; kiểm tra PX4 binary trong `flight_config.json`, không tự đổi airframe/bypass safety. |
| Không thấy DDS topics | Dùng đúng domain ngẫu nhiên và namespace `/pso_sitl`; kiểm tra agent/client logs. Sau khi chương trình đã dọn phiên thì không còn topic là bình thường. |
| Không arm | Xem `STATE readiness`, `position_valid`, `pre_flight_checks`, `odometry_samples`, ACK command 176 và 400. Đừng bỏ qua preflight checks. |
| Arm nhưng không cất cánh | Xem trạng thái Offboard, lỗi mode/failsafe, odometry và `Takeoff detected` trong PX4 log. Chương trình có watchdog và không xác nhận thành công khi chỉ arm. |
| Cất cánh nhưng không theo waypoint | Xem `WAYPOINT_ARRIVED`, target_error, `telemetry.csv`, `anchor.json`, seed/path đã chọn. Không tự đổi dấu z của route ENU. |
| Lượt thứ hai không bắt đầu | Đọc summary cho cả hai thuật toán; phải có `[standard] PASS`, sau đó `[enhanced] PX4 runtime ...`. Mỗi lượt có folder/PID/domain/cổng riêng. |
| Còn tiến trình mô phỏng | Dùng Ctrl+C ở Terminal đang chạy để ứng dụng dọn phiên; nếu đã mất Terminal, dùng công cụ kiểm tra ownership bên dưới. Không kill theo tên toàn hệ thống. |

Nếu cần kiểm tra DDS trực tiếp, mở **Terminal thứ hai trong khi chuyến bay đang chạy**. Đặt PSO_RUN tới OUTPUT hiện tại và PSO_ALGORITHM tới thuật toán đang chạy, rồi thực hiện:

```bash
cd /home/phuocdat/Documents/VGU_Project_Drone/LUT_PSO_3D_Recreation
source /opt/ros/jazzy/setup.bash
source /home/phuocdat/ros2_px4_ws/install/setup.bash
PSO_RUN="$PWD/runs/repair_both_gui"
PSO_ALGORITHM=enhanced
export ROS_DOMAIN_ID="$(/usr/bin/python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["domain"])' "$PSO_RUN/$PSO_ALGORITHM/px4/flight_config.json")"
export ROS_LOCALHOST_ONLY=1
ros2 topic list --no-daemon --spin-time 2
ros2 topic echo /pso_sitl/fmu/out/vehicle_odometry px4_msgs/msg/VehicleOdometry \
  --once --timeout 8 --qos-reliability best_effort --qos-durability volatile
```

Lệnh topic/echo đã nhận dữ liệu trực tiếp trong lượt dual kiểm thử. Nếu sử dụng ví dụ `repair_both_gui` sau khi nó đã kết thúc, echo sẽ timeout — cần thay bằng folder lượt **đang chạy**. Không cần khởi động ROS daemon mới cho topic list.

Dọn đúng các tiến trình của một lượt:

```bash
python3 scripts/cleanup_owned.py "$PSO_RUN"
# Chỉ khi công cụ liệt kê OWNED và muốn dừng lượt đó:
python3 scripts/cleanup_owned.py "$PSO_RUN" --stop
```

Lệnh đầu chỉ xem. Lệnh --stop kiểm tra PID, thời điểm khởi tạo Linux, UID, process group và GZ_PARTITION trước khi gửi SIGINT cho group thuộc ứng dụng. PID cũ/đã tái sử dụng hoặc phiên khác sẽ bị bỏ qua. Không có registry thì công cụ từ chối đoán PID. Đã kiểm thử cả kiểm tra và dừng một group thử nghiệm do ứng dụng tạo; không tác động tiến trình khác. Mã `-2` của transport worker hoặc DDS agent trong cleanup có thể là SIGINT do ứng dụng chủ động dọn phiên; xem `reason: flight_completed`, flight worker mã `0`, và kết quả chuyến bay để phân biệt với lỗi khởi tạo.

Các kiểm thử phần mềm:

```bash
python3 -m unittest discover -s pso_flight_demo/tests -v
.venv/bin/python -m unittest discover -s tests -v
PSO_GAZEBO_TEST=1 python3 -m unittest pso_flight_demo.tests.test_end_to_end.RealGazeboTests -v
```

Chạy test Gazebo thật cần quyền truy cập transport/socket; unit test không thay thế bằng chứng bay thật. Cảnh báo `gz_frame_id` trong model X500 không phải lỗi thiếu pymavlink và không cần sửa model chỉ để ẩn cảnh báo.
