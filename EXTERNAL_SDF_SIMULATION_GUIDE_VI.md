> **Suite hiện hành (2026-10-27):** Warehouse, Obstacle và **Random 8 Obstacles**. Xem [hướng dẫn ba world](THREE_WORLD_SIMULATION_GUIDE_VI.md), [manifest](config/research_worlds.json) và [bằng chứng tránh vật cản](RANDOM8_AVOIDANCE_VALIDATION_REPORT.md). Nội dung/kết quả dưới đây là tài liệu lịch sử của cấu hình đã ghi nhận; Sparse trùng Warehouse và Dense 90 không còn là World 3 đang dùng. Không suy diễn kết quả cũ sang World 3 mới.

# Chạy hai SDF ngoài bằng PSO, Gazebo và PX4 SITL

Đã chạy thật trên máy hiện tại với Gazebo Harmonic 8.15.0, ROS 2 Jazzy và PX4 trong `/home/phuocdat/PX4-Autopilot`. Dùng **bản đã kiểm chứng trong dự án**, không dùng nhầm hai file gốc vẫn giữ nguyên:

- `worlds/external_validated/obstacle_world_validated.sdf`
- `worlds/external_validated/sparse_world_validated.sdf`

Sun/Ground Plane đã được nhúng từ cache cục bộ, không cần mạng. Các bản world chỉ chứa môi trường; ứng dụng tự spawn đúng một X500 khi chạy PX4. Không cần cắm CubeBlack/Pixhawk hoặc thiết bị bay thật.

## 1. Mở Terminal mới và chuẩn bị môi trường

Nhấn `Ctrl+Alt+T`, chạy lần lượt trong cùng Terminal:

```bash
cd /home/phuocdat/Documents/VGU_Project_Drone/LUT_PSO_3D_Recreation
source /opt/ros/jazzy/setup.bash
source /home/phuocdat/ros2_px4_ws/install/setup.bash
source .venv/bin/activate
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages"
export GZ_SIM_RESOURCE_PATH="/home/phuocdat/PX4-Autopilot/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
python3 -m pso_flight_demo doctor --px4
```

`px4_runtime.ready` phải là `true`; ROS/PX4 worker dùng `/usr/bin/python3`, planner/Replay vẫn dùng `.venv`. Không cần cài thêm package, mở PX4 hoặc MicroXRCEAgent thủ công. Ứng dụng tạo partition Gazebo, ROS domain, namespace và cổng DDS riêng.

## 2. Kiểm tra hai world

```bash
gz sdf -k worlds/external_validated/obstacle_world_validated.sdf
gz sdf -k worlds/external_validated/sparse_world_validated.sdf
python3 -m pso_flight_demo inspect-world \
  --world worlds/external_validated/obstacle_world_validated.sdf
python3 -m pso_flight_demo inspect-world \
  --world worlds/external_validated/sparse_world_validated.sdf
```

Hai lệnh `gz sdf` phải in `Valid.`; inspector phải trả `usable_for_replay: true`, hai danh sách `resource_resolution_errors` và `validation_errors` rỗng. Tên world obstacle là `default`, sparse là `warehouse_world`.

Không chỉnh URI trên các file gốc. `repair_manifest.json` ghi nguồn, SHA256, các model giữ nguyên và từng thay đổi. Script `scripts/prepare_external_worlds.py` dùng để tái tạo bản sao từ nguồn/cache đã review; việc chạy các demo dưới đây **không cần** cache Fuel nữa. Script từ chối ghi đè bản đã sửa khác nội dung hoặc tự ý bỏ một include chưa được review.

## 3. Quy ước tọa độ và clearance

A/B là tọa độ **gốc model drone trong Gazebo world**, mét, ENU: X Đông, Y Bắc, Z hướng lên. Cả hai world có mặt sàn Z=0. Bán kính mặc định `.6 m` cộng margin `.25 m` được giữ nguyên. Z không tự đổi thành độ cao so với mặt đất. Không nhập tọa độ PX4 NED vào `--start`/`--goal`.

Ứng dụng đo anchor giữa estimator NED và Gazebo ENU, giữ nguyên chuyển trục/offset của phiên PX4. `anchor.json`, `telemetry.csv` lưu dữ liệu kiểm chứng. A/B phải ngoài vật cản đã inflation; PX4 còn cần cột takeoff tại A và cột landing tại B không bị chặn.

| World / kịch bản | A | B | Jitter | Bounds tìm kiếm |
|---|---|---|---:|---|
| Obstacle 1 — dễ | `(0,-2,2.5)` | `(8,-2,2.5)` | `.4` | `-3 -4 1 10 8 4.5` |
| Obstacle 2 — tránh cột | `(0,2,2.5)` | `(8,5,2.5)` | `2.5` | `-3 -4 1 10 8 4.5` |
| Sparse 1 — cruise trên tường thấp | `(-6,-4,3.2)` | `(6,4,3.2)` | `.4` | Mặc định của adapter |
| Sparse 2 — vượt tường giữa | `(-3,3.5,2.7)` | `(3,3.5,2.7)` | `.4` | `-6 1 1.1 6 7.5 4.5` |

Các cấu hình này đã qua collision checks và Replay cho cả hai thuật toán. PX4 đã chạy kịch bản **1** của mỗi world, riêng Standard, riêng Enhanced và dual. Kịch bản 2 đã được kiểm tra kế hoạch/Replay; **chưa thử PX4**. Bounds trong bảng là miền tìm kiếm do thí nghiệm chọn, không phải kích thước thế giới do SDF định nghĩa.

## 4. Replay obstacle_world — kịch bản dễ

```bash
python3 -m pso_flight_demo demo \
  --world worlds/external_validated/obstacle_world_validated.sdf \
  --start 0 -2 2.5 --goal 8 -2 2.5 \
  --bounds -3 -4 1 10 8 4.5 \
  --algorithms both --path raw --jitter .4 --seed 42 \
  --mode replay --gui --screenshots --show-paths both --show-waypoints \
  --waypoint-indices --show-actual-track --show-variants \
  --preview-seconds 3 --final-hold 2 --speed 4 --hold 0
```

Standard màu cyan, Enhanced magenta; A xanh lá, B vàng, actual trail trắng, đoạn vi phạm certificate đỏ. Hai reference cùng hiện trước animation và được tạo lại trong phiên của thuật toán tiếp theo. Replay là kinematic animation có xác nhận pose Gazebo, không phải bằng chứng chuyến bay vật lý.

## 5. Replay obstacle_world — tránh hai cột

```bash
python3 -m pso_flight_demo demo \
  --world worlds/external_validated/obstacle_world_validated.sdf \
  --start 0 2 2.5 --goal 8 5 2.5 \
  --bounds -3 -4 1 10 8 4.5 \
  --algorithms both --path raw --jitter 2.5 --seed 42 \
  --mode replay --gui --screenshots --show-paths both --show-waypoints \
  --waypoint-indices --show-actual-track --show-variants \
  --preview-seconds 3 --final-hold 2 --speed 4 --hold 0
```

Đường thẳng A–B bị vật cản inflation chặn, nhưng hai raw path đã kiểm tra đều an toàn. Hai spline bị **vượt bounds tìm kiếm**, được tô đỏ; ở lượt này kiểm tra riêng không phát hiện chúng chạm AABB cột đã inflation. Đỏ không có nghĩa luôn là va vào cột. Không chọn smoothed để bay cho cấu hình này. Đường raw dài và vòng vèo là kết quả PSO thực, không được thay bằng đường vẽ tay.

## 6. Replay sparse_world — kịch bản dễ

```bash
python3 -m pso_flight_demo demo \
  --world worlds/external_validated/sparse_world_validated.sdf \
  --start -6 -4 3.2 --goal 6 4 3.2 \
  --algorithms both --path raw --jitter .4 --seed 42 \
  --mode replay --gui --screenshots --show-paths both --show-waypoints \
  --waypoint-indices --show-actual-track --show-variants \
  --preview-seconds 3 --final-hold 2 --speed 4 --hold 0
```

Tường cao 2 m, cruise 3.2 m; raw path của hai thuật toán an toàn. Spline Standard cắt vùng safety inflation, nên ví dụ chủ ý chọn `--path raw`; spline vẫn được hiển thị để so sánh, không che lỗi.

## 7. Replay sparse_world — vượt tường giữa

```bash
python3 -m pso_flight_demo demo \
  --world worlds/external_validated/sparse_world_validated.sdf \
  --start -3 3.5 2.7 --goal 3 3.5 2.7 \
  --bounds -6 1 1.1 6 7.5 4.5 \
  --algorithms both --path raw --jitter .4 --seed 42 \
  --mode replay --gui --screenshots --show-paths both --show-waypoints \
  --waypoint-indices --show-actual-track --show-variants \
  --preview-seconds 3 --final-hold 2 --speed 4 --hold 0
```

Đường thẳng bị vùng inflation của tường chặn. Hai raw path có thay đổi Z để tránh tường; raw và smoothed đều an toàn ở seed/budget này. Không hạ clearance để có kết quả đó.

## 8. PX4 SITL obstacle_world — cấu hình đã bay thật trong mô phỏng

```bash
python3 -m pso_flight_demo demo \
  --world worlds/external_validated/obstacle_world_validated.sdf \
  --start 0 -2 2.5 --goal 8 -2 2.5 \
  --bounds -3 -4 1 10 8 4.5 \
  --algorithms both --path raw --jitter .4 --seed 42 \
  --mode px4 --gui --screenshots --show-paths both --show-waypoints \
  --waypoint-indices --show-actual-track \
  --preview-seconds 3 --final-hold 2 --px4-timeout 150
```

## 9. PX4 SITL sparse_world — cấu hình đã bay thật trong mô phỏng

```bash
python3 -m pso_flight_demo demo \
  --world worlds/external_validated/sparse_world_validated.sdf \
  --start -6 -4 3.2 --goal 6 4 3.2 \
  --algorithms both --path raw --jitter .4 --seed 42 \
  --mode px4 --gui --screenshots --show-paths both --show-waypoints \
  --waypoint-indices --show-actual-track \
  --preview-seconds 3 --final-hold 2 --px4-timeout 150
```

Hai lệnh trên đã thực thi Offboard, arm, takeoff, đủ 17 waypoint, goal, land và disarm cho từng thuật toán. Để chạy riêng, thay `--algorithms both` bằng `--algorithms standard` hoặc `--algorithms enhanced`; cả bốn lượt riêng cũng đã được thử độc lập. Không tự spawn X500 thứ hai: world đã bỏ execution-vehicle include và ứng dụng tạo một `pso_x500` tại cột A.

Trail PX4 lấy từ estimator đo được, đổi về ENU bằng anchor; telemetry còn có Gazebo ground truth và timestamp odometry. Đường reference không phải actual track. Lệnh không dùng fallback Replay, `--allow-collisions` hoặc thay tham số preflight.

## 10. So sánh và đọc bằng chứng

Mỗi lệnh in `OUTPUT=...`. Nếu không đặt `--output`, ứng dụng tự tạo tên mới. Không ghi đè output cũ. Lượt kiểm chứng của task nằm ở:

`runs/external_sdf_20261026T151324Z/`

```bash
python3 -m pso_flight_demo compare \
  runs/external_sdf_20261026T151324Z/px4_obstacle_easy_both
python3 -m pso_flight_demo compare \
  runs/external_sdf_20261026T151324Z/px4_sparse_easy_both
cat runs/external_sdf_20261026T151324Z/comparison_all.csv
```

- `<run>/comparison.csv`, `standard.json`, `enhanced.json`: path đã chọn, độ dài raw/smoothed, collision, fitness, thời gian, kết quả thực thi.
- `<algorithm>/replay/`: ảnh trước/trong/sau animation và CSV pose đo lại.
- `<algorithm>/px4/`: `execution.json`, `telemetry.csv`, `anchor.json`, `runtime.json`; `gazebo/px4.log`, `offboard.log`, `sensor_preflight.json`, `cleanup.json`.
- `planned_comparison.png`, `final_comparison.png`, `px4_*.png`: mở bằng Files của Ubuntu. Dùng chuột zoom/orbit nếu nhãn bị toolbar che hoặc đường dài làm camera quá rộng.
- `overlay_scene.pbtxt`: Scene đọc lại để so vị trí/rotation/visual geometry. `live_vehicle_scene.pbtxt`, `vehicle_spawn_audit.json`: observer chỉ đọc xác nhận chỉ một X500 trong các phiên đã capture.
- `external_scene_audit.json`: audit reference, geometry trong runtime SDF, ảnh không đen, trail và cleanup. SceneBroadcaster không gửi collision component ở các world này; vật cản vật lý được đối chiếu qua đúng SDF runtime, không giả vờ lấy từ Scene.

Total distance PX4 gồm takeoff/landing; `actual_route_traveled_m` là phần hành trình. Goal error được đo khi hover tại B, không phải vị trí sau khi đã hạ cánh. Một seed/world không chứng minh thuật toán nào luôn vượt trội.

## 11. Đổi A/B an toàn

Chọn một cấu hình đã thử ở bảng, sửa `--start`/`--goal` trên Terminal. Với điểm mới chưa thử, trước hết dùng `plan` và đọc certificate; không chuyển thẳng sang PX4. Ví dụ lệnh lập kế hoạch dưới đây đã được kiểm tra:

```bash
python3 -m pso_flight_demo plan \
  --world worlds/external_validated/obstacle_world_validated.sdf \
  --start 0 2 2.5 --goal 8 5 2.5 --bounds -3 -4 1 10 8 4.5 \
  --algorithms both --path raw --jitter 2.5 --seed 42
```

Xem AABB trong `inspect-world`, clearance ở endpoint và toàn bộ segment. Raw an toàn không bảo đảm smoothed an toàn; `--path auto` có thể chọn khác nhau giữa hai thuật toán. Các ví dụ đã thử đều cố định raw để biết chính xác đường được so sánh/thực thi.

Một thử nghiệm nghiên cứu thật đã thất bại với Standard ở cao độ thấp hơn:

```bash
python3 -m pso_flight_demo plan \
  --world worlds/external_validated/sparse_world_validated.sdf \
  --start -3 3.5 1.6 --goal 3 3.5 1.6 \
  --bounds -6 1 1.1 6 7.5 4.5 \
  --algorithms both --path raw --jitter 2.5 --seed 42
```

Mã trả về 2 là dự kiến: endpoint hợp lệ, nhưng Standard raw collides ở budget này; Enhanced tìm được raw an toàn. Không arm Standard cho cấu hình này. Đây là một cấu hình khác với Scenario 2 Z=2.7 m, không phải kết quả bị sửa để làm đẹp số liệu.

## 12. Chẩn đoán lỗi

**URI Sun/Ground Plane hoặc `/home/vboxuser/...`:** đang dùng file gốc. Đổi `--world` sang bản `_validated.sdf` trong dự án. Không đổi URI tùy tiện, không tự bỏ một obstacle/include lạ.

**Collision/infeasible:** đọc `raw`, `smoothed`, `collision_segments`, `selection_error`. Đỏ có thể là clearance hoặc search bounds. Giữ radius `.6`/margin `.25`, kiểm tra A/B/cột spawn/landing; không giảm margin hoặc chọn collision-tolerant để ép PX4.

**Missing sensors / no heading reference / barometer missing:** xem `sensor_preflight.json`, `px4.log` và `flight_status.json`. Ứng dụng chờ IMU/magnetometer/barometer/GPS tăng timestamp trước khi khởi động PX4, sau đó vẫn đòi estimator, Offboard ACK và preflight hợp lệ. Dừng an toàn nếu thiếu; không ép arm, tắt EKF hoặc sửa sensor values. Runtime gốc từng có lỗi sensor khởi tạo gián đoạn; các lượt trong báo cáo này đều giữ guard bật.

**GUI/ảnh đen:** chạy lệnh trên Ubuntu Desktop Terminal; sandbox có thể chặn X11/transport. Bộ chụp xác thực PID của cửa sổ Gazebo rồi chụp frame Mutter, từ chối ảnh blank. Không coi thành công headless hoặc một PNG tự nó là bằng chứng đường đúng. Không mở nhiều Gazebo thủ công cho cùng bài thử.

**Dọn tiến trình:** ứng dụng tự dọn phiên; xem `cleanup.json`. Không dùng `pkill`/`killall` để đóng Gazebo/PX4 khác. Chỉ chạy SITL, không cắm hoặc arm phần cứng.

## 13. Chạy lại toàn bộ suite

Suite sau tương ứng đúng các kịch bản đã chạy, tạo output mới và lưu từng command/log:

```bash
PSO_EXTERNAL_RUN="$PWD/runs/external_user_$(date +%Y%m%d_%H%M%S)"
python3 scripts/validate_external_worlds.py --phase replay --output-root "$PSO_EXTERNAL_RUN"
python3 scripts/validate_external_worlds.py --phase px4 --output-root "$PSO_EXTERNAL_RUN"
python3 scripts/validate_external_worlds.py --phase regression-after --output-root "$PSO_EXTERNAL_RUN"
python3 scripts/audit_external_evidence.py --output-root "$PSO_EXTERNAL_RUN"
python3 -m unittest discover -s tests -v
PSO_GAZEBO_TEST=1 python3 -m unittest discover -s pso_flight_demo/tests -v
```

`--phase px4` gồm 8 chuyến SITL qua 6 lệnh, cần vài phút. Các test lỗi vẫn được ghi FAIL; suite không tự giảm kiểm tra, sửa thuật toán hoặc giả thành Replay. Báo cáo chi tiết: `EXTERNAL_SDF_VALIDATION_REPORT.md`.
