# Hướng dẫn mô phỏng ba môi trường và tránh 8 vật cản

Suite đang dùng: **Warehouse**, **Obstacle**, **Random 8 Obstacles**. Nguồn cấu hình duy nhất là [`config/research_worlds.json`](config/research_worlds.json). Sparse cũ trùng hình học Warehouse; Dense 90 vật cản được giữ làm dữ liệu lịch sử, không còn là World 3 đang dùng. Không xóa các SDF/kết quả cũ.

## 1. Terminal và môi trường Python/ROS

Mở Ubuntu Terminal mới, chạy:

```bash
cd /home/phuocdat/Documents/VGU_Project_Drone/LUT_PSO_3D_Recreation
source /opt/ros/jazzy/setup.bash
source /home/phuocdat/ros2_px4_ws/install/setup.bash
source .venv/bin/activate
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages"
python -m pso_flight_demo doctor --px4
```

Planner/Replay dùng `.venv`; chương trình tự chọn `/usr/bin/python3` cho worker ROS/PX4. Không đổi interpreter worker và không kết nối phần cứng. Các lệnh PX4 dưới đây chỉ khởi động SITL riêng của chương trình. Không cần tải Fuel; X500 lấy từ PX4 cục bộ. Doctor báo rõ khi thiếu ROS workspace hoặc không truy cập được GUI.

## 2. Chọn và kiểm tra SDF

```bash
python scripts/research_benchmark.py inspect
python -m pso_flight_demo inspect-world --world worlds/research/random_8_obstacles.sdf
```

| World | Đường dẫn | A → B cho baseline |
|---|---|---|
| Warehouse | `simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf` | `(-6,-4,3.2)` → `(6,4,3.2)` |
| Obstacle | `worlds/external_validated/obstacle_world_validated.sdf` | `(0,-2,2.5)` → `(8,-2,2.5)` |
| Random 8 | `worlds/research/random_8_obstacles.sdf` | `(1.4028292902822455,2.704806909,2.5)` → `(8.331032520557756,-1.295193091,2.5)` |

Tọa độ là **Gazebo world ENU, mét, Z hướng lên**, tham chiếu gốc SDF; không phải tọa độ NED PX4. Bộ điều khiển tự neo origin NED vào vị trí Gazebo bằng odometry. Bán kính kiểm tra 0.60 m + biên an toàn 0.25 m. Box xoay/cylinder được bao bằng AABB bảo thủ; đường an toàn theo AABB có thể dài hơn đường đi theo bề mặt thật. Kích thước ground hiển thị không phải tường/vùng bay vật lý; `--bounds` là miền tìm kiếm tâm drone được khai báo.

### World 3: multi-obstacle pair

Dùng kịch bản multi_obstacle khi muốn xem đường bay đi qua một cụm vật cản:

| Start A (ENU m) | Goal B (ENU m) | Seed | Jitter | Swarm × iteration | Waypoint nội bộ |
|---|---|---:|---:|---:|---:|
| (2.0, 6.0, 2.5) | (-5.0, 0.0, 2.5) | 42 | 3.0 m | 100 × 200 | 8 |

Đoạn thẳng dài 9.220 m và cắt AABB đã inflate của random8_box_001 và random8_box_006. A* độc lập tìm được lối an toàn trên lưới 0.5 m. Cả hai đường PSO thô đều đi gần hai hộp này; Enhanced còn đi gần random8_box_005. Đây là khoảng cách hình học quan sát được, không khẳng định optimizer đã chủ ý tránh riêng từng vật cản. Đường Standard dài 13.581 m (dài hơn 4.361 m; lệch XY/3D tối đa 1.333/1.506 m), Enhanced dài 11.236 m (dài hơn 2.016 m; lệch XY/3D tối đa 0.891/1.127 m). Hai đường đều collision-free ở mức inflate 0.85 m; khoảng cách Euclid nhỏ nhất tới AABB vật cản thật là 1.042 m. Cả spline smoothed hai thuật toán đều va chạm; chạy raw.

Lệnh kiểm tra, lập kế hoạch và Replay đã chạy:

```bash
python scripts/research_benchmark.py check --world random8 --scenario multi_obstacle --output-root runs/multi_obstacle_check_01
python scripts/research_benchmark.py plan --world random8 --scenario multi_obstacle --seeds 42 --output-root runs/multi_obstacle_plan_01
python scripts/research_benchmark.py demo --world random8 --scenario multi_obstacle --mode replay --algorithms both --output-root runs/multi_obstacle_replay_01
```

Replay dùng cả hai đường, waypoint index, vạch A→B hổ phách đứt, vùng va chạm đỏ và camera xiên nhìn đủ khu vực. Ảnh và overlay đã kiểm tra bằng mắt tại runs/random8_20261027T_multi/replay/demo_replay_camera32_random8_multi_obstacle_both_seed42/.

## 3. Kiểm tra hình học và lập kế hoạch trước khi bay

```bash
python scripts/research_benchmark.py check --world random8 --scenario baseline --output-root runs/manual_random8_check
python scripts/research_benchmark.py plan --world random8 --scenario baseline --seeds 43 --output-root runs/manual_random8_plan
python -m pso_flight_demo compare runs/manual_random8_plan/plan_random8_baseline_both_seed43
```

Đường A→B trực tiếp dài 8 m, xuyên cylinder `random8_cylinder_007`. A* 3D độc lập kiểm tra từng đoạn với cùng inflation; đường A* chỉ chứng minh có lối đi, **không khởi tạo PSO**. Hai thuật toán dùng cùng seed 43, swarm 100, 200 iterations, 3 waypoint nội bộ, jitter 2 m. Giữ `--path raw`: spline Standard trong ca này bị va chạm. `selected=None` nghĩa không có đường được chọn an toàn; không phải chuyến bay thành công. Không ép chạy PX4 bằng `--allow-collisions`.

## 4. Replay GUI: từng thuật toán hoặc cả hai

```bash
python scripts/research_benchmark.py demo --world random8 --scenario baseline --mode replay --algorithms standard --output-root runs/manual_random8_standard
python scripts/research_benchmark.py demo --world random8 --scenario baseline --mode replay --algorithms enhanced --output-root runs/manual_random8_enhanced
python scripts/research_benchmark.py demo --world random8 --scenario baseline --mode replay --algorithms both --output-root runs/manual_random8_both
```

Lệnh tương đương trực tiếp, đầy đủ thông số:

```bash
python -m pso_flight_demo demo \
  --world worlds/research/random_8_obstacles.sdf \
  --start 1.4028292902822455 2.704806909 2.5 \
  --goal 8.331032520557756 -1.295193091 2.5 \
  --bounds -9.15 -7.15 1.8 9.15 7.15 3.2 \
  --algorithms both --seed 43 --jitter 2 --swarm 100 --iterations 200 --waypoints 3 \
  --radius .6 --margin .25 --path raw --mode replay --gui --screenshots \
  --show-paths both --show-waypoints --waypoint-indices --show-variants \
  --show-actual-track --show-direct-reference \
  --camera-pose 0 -7 24 0 1.27 1.57079632679 \
  --preview-seconds 3 --final-hold 2 --speed 4 --hold 0
```

Cyan: Standard; magenta: Enhanced; xanh lá A; vàng B; trắng: vệt đo; đỏ: đoạn không an toàn. Vạch đứt màu hổ phách là A→B trực tiếp bị chặn, **chỉ để nhìn, không gửi tới PX4**. Các biến thể raw/smoothed không được chọn là nét mảnh đứt. Số waypoint khớp tọa độ 3D thực; nhãn dùng texture vì Ogre2 không hỗ trợ TEXT marker này.

Chương trình hiện cả hai đường trước chuyển động, rồi Replay lần lượt từng thuật toán. Replay là chuyển động kinematic được xác nhận bằng pose Gazebo, không chứng minh flight physics. Muốn xem lâu hơn dùng `--preview-seconds 30 --final-hold 20`. Camera mặc định của ca này nhìn xiên từ `(0,-7,24)`, hướng vào tâm. Trong Gazebo cuộn chuột để zoom, kéo chuột giữa để pan; giữ A/B và 8 vật cản trong khung. `--no-show-waypoints`, `--no-waypoint-indices`, `--no-show-actual-track`, `--no-show-path-labels`, `--show-paths none` tắt từng lớp. Bỏ `--show-direct-reference` để ẩn đường trực tiếp. `--markers` vẫn là alias cũ.

Hai world còn lại, không sửa source:

```bash
python scripts/research_benchmark.py demo --world warehouse --scenario baseline --mode replay --algorithms both --output-root runs/manual_warehouse_replay
python scripts/research_benchmark.py demo --world obstacle --scenario baseline --mode replay --algorithms both --output-root runs/manual_obstacle_replay
```

## 5. PX4 SITL thực sự

Sau doctor và kiểm tra hình học, chạy riêng từng thuật toán và dual:

```bash
python scripts/research_benchmark.py suite --world random8 --mode px4 --output-root runs/manual_random8_px4
```

`suite` chạy Standard, Enhanced, sau đó dual (hai flight nối tiếp), giữ nguyên A/B và budget. World được mở lại mỗi flight; overlay cả hai đường được dựng lại trong từng session. Nếu chỉ muốn dual:

```bash
python scripts/research_benchmark.py demo --world random8 --scenario baseline --mode px4 --algorithms both --output-root runs/manual_random8_px4_dual
python scripts/research_benchmark.py demo --world warehouse --scenario baseline --mode px4 --algorithms both --output-root runs/manual_warehouse_px4
python scripts/research_benchmark.py demo --world obstacle --scenario baseline --mode px4 --algorithms both --output-root runs/manual_obstacle_px4
```

Sau khi check và plan xác nhận cả hai đường raw an toàn, chạy SITL cho đường nhiều vật cản:

```bash
python scripts/research_benchmark.py demo --world random8 --scenario multi_obstacle --mode px4 --algorithms both --output-root runs/multi_obstacle_px4_01
```

Wrapper chạy lại cả hai PSO và chặn SITL nếu raw path va chạm hoặc cột cất cánh/hạ cánh không hợp lệ. Bằng chứng PX4 hoàn tất nằm tại runs/random8_20261027T_multi/px4_safe_trial/; xem report để biết trạng thái waypoint, goal error, clearance, hạ cánh và disarm. Lần prescreen bị sandbox từ chối spawn worker được giữ trong runs/random8_20261027T_multi/precheck/; dùng Terminal Ubuntu Desktop thông thường để chạy lệnh PX4.

Đối chiếu trạng thái thực tế trong [báo cáo](RANDOM8_AVOIDANCE_VALIDATION_REPORT.md) và `config/research_scenarios.csv`. Planning/Replays không được tự gọi là PX4-validated. Phải có takeoff, đủ waypoint, goal error, landing/disarm từ telemetry. Khi báo sensor/EKF, stale odometry, collision/bounds, arming bị từ chối: giữ logs và dừng; không tắt preflight hoặc hạ biên an toàn.

## 6. Kết quả, ảnh và lỗi

Mỗi output là thư mục mới; nếu đã tồn tại, chọn tên khác hoặc dùng `--label lan2` cho wrapper. Không ghi đè bằng cách xóa kết quả cũ. `summary.json`, `comparison.json/csv`, `standard.json`, `enhanced.json` chứa kết quả planning/flight riêng. `*_raw.csv`, `*_smoothed.csv`, `*_selected.csv` chứa tọa độ. `*/replay/` và `*/px4/gazebo/` chứa `planned_comparison.png`, `overlay_scene.pbtxt`, `overlay.json`, logs và cleanup; `*/px4/telemetry.csv`, `execution.json`, `anchor.json`, `measured_track.jsonl` là bằng chứng chuyển động PX4. Tìm nhanh:

```bash
find runs/manual_random8_px4 -name planned_comparison.png -o -name telemetry.csv -o -name execution.json
```

GUI đen/không có cửa sổ: chạy trên Ubuntu Desktop Terminal đang đăng nhập; kiểm tra DISPLAY/doctor, giữ backend XWayland do chương trình chọn. Không dùng ảnh đen làm bằng chứng. URI không resolve: dùng inspect-world, resource path cục bộ; không đổi URI thiếu tài sản thành free space. Geometry không hỗ trợ: dừng và đọc chẩn đoán.

## 7. Đổi A/B, seed hoặc tạo world mới

Dùng lệnh CLI đầy đủ bên trên, thay `--start`/`--goal`, rồi chạy `plan` trước `demo`. Điểm phải ngoài mọi AABB đã inflate, cao hơn floor, đủ hành lang takeoff/landing. Cần kiểm tra toàn đoạn, không chỉ endpoint. A* finite-grid không tìm được đường không chứng minh bất khả thi tuyệt đối. Không gọi cặp mới PX4-validated trước khi bay thực sự. Đổi `--seed`, `--jitter`, `--path raw|smoothed|auto` đồng thời cho cả hai thuật toán để so sánh công bằng; lưu tham số và cả lần thất bại.

Tái tạo đúng world hiện tại (không ghi đè khác cấu hình):

```bash
python scripts/generate_dense_random_world.py --layout avoidance8 --seed 20261026 --obstacles 8 --dimensions 20 16 8 --height-range 3.6 6.5 --min-separation .8 --output worlds/research/random_8_obstacles.sdf
```

Đổi seed phải dùng đường dẫn output mới, inspect, A* và PSO lại. Script `scripts/select_random8_demo.py` lưu toàn bộ ứng viên và dùng tìm kiếm hữu hạn; A/B không được chọn chỉ vì lần đầu optimizer thành công. Chi tiết seed/budget/ứng viên bị loại trong báo cáo. Không sửa world sau khi lấy evidence/hash.

Tái lập tìm kiếm A/B cuối cùng (chỉ geometry và planning, không arming):

```bash
python scripts/select_random8_demo.py --world worlds/research/random_8_obstacles.sdf --max-candidates 128 --waypoints 3 --seed 43 --output runs/manual_random8_candidate_search
```

Nhãn texture hướng theo camera ban đầu đã cấu hình, không tự xoay liên tục theo thao tác camera sau đó. Có thể trở về pose ban đầu hoặc tắt nhãn nếu xoay camera gây che khuất.
