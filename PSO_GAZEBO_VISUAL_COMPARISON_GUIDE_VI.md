> **Suite hiện hành (2026-10-27):** Warehouse, Obstacle và **Random 8 Obstacles**. Xem [hướng dẫn ba world](THREE_WORLD_SIMULATION_GUIDE_VI.md), [manifest](config/research_worlds.json) và [bằng chứng tránh vật cản](RANDOM8_AVOIDANCE_VALIDATION_REPORT.md). Nội dung/kết quả dưới đây là tài liệu lịch sử của cấu hình đã ghi nhận; Sparse trùng Warehouse và Dense 90 không còn là World 3 đang dùng. Không suy diễn kết quả cũ sang World 3 mới.

# So sánh trực tiếp hai đường PSO trong Gazebo

Đã kiểm tra trên máy Ubuntu hiện tại: Gazebo Sim 8.15.0, ROS 2 Jazzy, Python 3.12 và PX4 SITL. Hai đường kế hoạch xuất hiện **đồng thời, trước khi drone chuyển động** trong mỗi phiên Gazebo. Sau khi Gazebo được mở lại cho thuật toán tiếp theo, ứng dụng tạo lại cả hai đường. Không sửa SDF gốc, thuật toán PSO, seed hay các phương trình fitness.

## 1. Mở Terminal và chuẩn bị môi trường

Mở Ubuntu Terminal bằng `Ctrl+Alt+T`, chạy trong cùng Terminal:

```bash
cd /home/phuocdat/Documents/VGU_Project_Drone/LUT_PSO_3D_Recreation
source /opt/ros/jazzy/setup.bash
source /home/phuocdat/ros2_px4_ws/install/setup.bash
source .venv/bin/activate
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages"
python3 -m pso_flight_demo doctor --px4
```

Planner/Replay dùng `.venv`; ROS/PX4 worker vẫn dùng `/usr/bin/python3`. `px4_runtime.ready` phải là `true`. Không cần cài hoặc nâng cấp dependency. Nhãn dùng Pillow và font DejaVu đã có trên máy; dịch vụ GUI dùng Gazebo Transport đã cài. Không tự mở thêm PX4 hay MicroXRCEAgent cho các lệnh dưới đây.

## 2. Chọn và kiểm tra SDF

Đường dẫn tương đối tính từ thư mục Terminal hiện tại; đường dẫn tuyệt đối cũng được chấp nhận:

```bash
python3 -m pso_flight_demo inspect-world \
  --world simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf
python3 -m pso_flight_demo inspect-world --world "$PWD/worlds/empty.sdf"
```

Kết quả liệt kê tên world, loại collision geometry, các hộp bao vật cản với `lower/upper`, `floor_z`, tài nguyên và hạn chế. `usable_for_replay: true` chỉ xác nhận world được bộ đọc hỗ trợ; chưa chứng minh đường bay hoặc PX4 thực thi được. `physical_world_bounds: null` có nghĩa SDF không định nghĩa giới hạn thế giới.

Muốn thêm môi trường, lưu SDF mới và các model/mesh vào một thư mục riêng; không cần sửa Python. Ví dụ sau là **mẫu cú pháp**, thay đường dẫn bằng tài nguyên thật của bạn:

```bash
python3 -m pso_flight_demo inspect-world \
  --world /absolute/path/to/environment.sdf \
  --resource-path /absolute/path/to/models
```

`--resource-path` có thể lặp nhiều lần. Các model directory cần có `model.sdf`. Tải tài nguyên Fuel về máy trước; chương trình không tự tải qua mạng. Mesh collision chỉ hỗ trợ OBJ/STL, không hỗ trợ submesh. Mesh visual có thể dùng định dạng Gazebo hỗ trợ nhưng file phải tồn tại. Missing model/mesh bị từ chối trước khi mở mô phỏng. Script vật liệu Gazebo Classic còn sót trong x500 được báo riêng; không phải geometry và không được coi là vật cản.

## 3. Hiểu tọa độ và chọn A/B

`--start X Y Z` và `--goal X Y Z` là tọa độ **gốc model drone trong Gazebo world**, đơn vị mét, ENU: X Đông, Y Bắc, Z hướng lên. Gốc `(0,0,0)` là gốc world do SDF quy định; Z là cao độ tuyệt đối trong world, không tự chuyển thành độ cao so với địa hình. Model/link/collision pose và rotation được libsdformat giải theo frame của SDF.

Đọc các AABB trong `inspect-world` rồi chọn A/B ngoài vật cản. Mặc định collision kiểm tra bán kính `.6 m` cộng margin `.25 m`; trên world có floor, A/B phải cao hơn floor cộng `.85 m`. Hộp bao vật cản được nới bảo thủ, chạm biên cũng tính va chạm. Số tọa độ phải hữu hạn, A khác B. Không tự sửa A/B.

Vùng tìm kiếm mặc định là extrema của A/B cộng/trừ 5 m, cắt theo floor và các tường bao được nhận diện từ SDF. Đây là **vùng tìm kiếm của planner**, không phải kích thước vật lý của world. Có thể đặt rõ `--bounds XMIN YMIN ZMIN XMAX YMAX ZMAX`; ZMIN phải vượt clearance của floor. Không có lệnh nào tự suy ra một đường khả thi chỉ từ hai endpoint hợp lệ.

PX4 còn cần floor ngang, cột cất cánh tại A và cột hạ cánh tại B không có vật cản. Worker đo anchor giữa Gazebo ENU và estimator NED, áp dụng đổi trục `(N,E,D)=(Y,X,-Z)` cùng offset đo được; không cộng offset tùy ý vào A/B. Estimator reset làm chuyến bay dừng theo cơ chế hiện có.

## 4. Preview warehouse: chỉ lập kế hoạch, không arm

```bash
python3 -m pso_flight_demo plan \
  --world simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf \
  --start -6 -4 3.2 --goal 6 4 3.2 \
  --algorithms both --path raw --jitter .4 --seed 42 \
  --preview --preview-seconds 10 --markers --show-variants \
  --waypoint-indices --screenshots
```

Đây là cách thử A/B trước khi bay. `plan` không tạo PX4/ROS worker hoặc gửi lệnh arm. Bỏ `--preview` để chỉ tính toán và lưu kết quả, không mở Gazebo.

## 5. Replay warehouse: cả hai đường luôn hiện

```bash
python3 -m pso_flight_demo demo \
  --world simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf \
  --start -6 -4 3.2 --goal 6 4 3.2 \
  --algorithms both --path raw --jitter .4 --seed 42 \
  --mode replay --gui --screenshots \
  --show-actual-track --waypoint-indices --show-variants \
  --preview-seconds 3 --final-hold 2 --hold 0 --speed 4
```

Replay là animation kinematic có đo lại pose Gazebo, không phải chuyến bay PX4. Hai animation vẫn chạy tuần tự; trong **mỗi** animation đều nhìn được cả hai đường. Camera được tính theo toàn bộ hai đường, không chỉ đường đang chạy. Dùng chuột để zoom/orbit; nhãn plane đọc tốt nhất từ phía camera mặc định (phía -Y).

## 6. PX4 SITL warehouse: overlay trước takeoff

```bash
python3 -m pso_flight_demo demo \
  --world simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf \
  --start -6 -4 3.2 --goal 6 4 3.2 \
  --algorithms both --path raw --jitter .4 --seed 42 \
  --mode px4 --gui --screenshots --px4-timeout 150 \
  --show-paths both --show-waypoints --show-actual-track --show-path-labels \
  --preview-seconds 4 --final-hold 3
```

Lệnh này đã hoàn tất cả hai lượt SITL trên máy hiện tại, mỗi lượt đủ 17 waypoint rồi land/disarm. Mỗi lần mở Gazebo mới sẽ tạo lại hai đường trước khi khởi động PX4. Trail trắng lấy từ **VehicleLocalPosition đo được**, đổi sang ENU bằng anchor; VehicleOdometry được theo dõi độ tươi và ghi timestamp. Trail không phải setpoint hoặc đường dự kiến. Telemetry CSV gốc vẫn lưu cả Gazebo ground truth và estimator để đối chiếu.

Giữ `--path raw` cho kịch bản này: Standard raw an toàn, spline Standard của seed 42/jitter .4 cắt vùng clearance. Có thể thêm `--show-variants --waypoint-indices` như ở Replay để thấy spline đó, đoạn đỏ và số waypoint, trong khi drone vẫn đi raw. Lệnh trên dùng overlay gọn để dễ quan sát drone. Các marker không có collision, không tạo vật cản vật lý và không sửa PX4 dynamics. Chỉ chạy SITL cô lập, không nối phần cứng bay.

## 7. World thứ hai đã kiểm thử: empty, A/B khác cao độ

```bash
python3 -m pso_flight_demo demo \
  --world worlds/empty.sdf --start 0 0 2 --goal 3 2 3 \
  --algorithms both --path raw --swarm 12 --iterations 20 --waypoints 4 \
  --mode replay --gui --screenshots --show-actual-track --waypoint-indices \
  --preview-seconds 3 --final-hold 2 --hold 0 --speed 3
```

Budget nhỏ ở ví dụ này nhằm nhìn rõ hai đường khác nhau trong môi trường trống; không dùng kết quả này để đánh giá tối ưu toàn cục. Đường và waypoint giữ đúng Z thay đổi từ 2 lên 3 m, không chiếu xuống mặt đất.

Đổi A/B tiếp, đồng thời thử thực thi smoothed:

```bash
python3 -m pso_flight_demo demo \
  --world worlds/empty.sdf --start -2 1 2 --goal 1 -2 2.5 \
  --algorithms both --path smoothed --swarm 12 --iterations 20 --waypoints 4 \
  --mode replay --gui --screenshots --show-actual-track \
  --preview-seconds 3 --final-hold 2 --hold 0 --speed 5
```

Chỉ thay đối số CLI là A/B, marker và đường đều chuyển vị trí; không sửa source.

## 8. Bật/tắt hiển thị

Thêm các tùy chọn sau vào `demo` hoặc `plan --preview`:

| Tùy chọn | Hiệu lực |
|---|---|
| `--show-paths both` | Mặc định: hiện các thuật toán đã tính đồng thời |
| `--show-paths selected` | Chỉ đường của thuật toán đang chạy |
| `--show-paths standard` / `enhanced` | Chỉ reference của thuật toán được chọn |
| `--show-paths none` | Ẩn reference, A/B và nhãn reference |
| `--show-waypoints` / `--no-show-waypoints` | Bật/tắt sphere waypoint trên đường chính |
| `--waypoint-indices` / `--no-waypoint-indices` | Bật/tắt nhãn S0… hoặc E0…; mặc định tắt |
| `--show-path-labels` / `--no-show-path-labels` | Bật/tắt tên đường, A/B và legend; độc lập với chỉ số |
| `--show-actual-track` / `--no-show-actual-track` | Bật/tắt trail đo được; mặc định tắt |
| `--show-variants` | Thêm đường raw/smoothed không được chọn dưới dạng nét đứt mảnh |
| `--markers` | Tương thích lệnh cũ: bật cả hai reference và waypoint |
| `--preview-seconds N` | Thời gian xem reference trước khi chuyển động; không arm trong khoảng này |
| `--final-hold N` | Giữ hình sau khi xong trước khi cleanup |
| `--screenshots` | Lưu ảnh trước chuyển động, trong quá trình chạy và hình cuối |

Màu cố định: Standard **cyan**, Enhanced **magenta**, A **xanh lá**, B **vàng**, measured trail **trắng**, đoạn vi phạm collision/clearance **đỏ**. Đỏ không chỉ va chạm hình học trực tiếp: nó cũng bao gồm vi phạm bán kính/margin hoặc search bounds.

`--path raw` chọn raw; `--path smoothed` chọn polyline spline đã lấy mẫu; `--path auto` chọn smoothed khi an toàn, nếu không chọn raw. JSON ghi lựa chọn thực tế. Nếu đường được yêu cầu không an toàn, không âm thầm đổi sang đường khác. Dùng `plan --preview --path smoothed` để xem đường bị từ chối mà không arm; kết quả vẫn báo infeasible.

## 9. Thống kê, log và ảnh

Mỗi lượt in `OUTPUT=/.../runs/...`. Thư mục được tạo mới; nếu dùng `--output`, phải chọn tên chưa tồn tại. Đọc các lượt xác minh đã lưu trên máy:

```bash
python3 -m pso_flight_demo compare runs/visual_comparison_px4_sensors
cat runs/visual_comparison_px4_sensors/comparison.csv
cat runs/visual_comparison_replay_rendered/comparison.csv
cat runs/visual_comparison_empty_rendered/comparison.csv
```

`comparison.json/csv` chứa algorithm, selected path, raw/smoothed/selected length, collision, waypoint count, planning time, fitness, measured distance, goal error và trạng thái. Measured distance PX4 bao gồm cả takeoff/landing; trong `execution.json` còn có `actual_route_traveled_m` để so riêng đoạn hành trình. Một seed/world không chứng minh thuật toán nào luôn tốt hơn.

Ảnh nằm trong `<algorithm>/replay/` hoặc `<algorithm>/px4/gazebo/`: `planned_comparison.png` chụp trước chuyển động, `final_comparison.png` chụp cuối. PX4 còn có ảnh `px4_*.png` trong folder px4. Chỉ chụp cửa sổ Gazebo thuộc phiên này, không chụp desktop. Mở PNG bằng ứng dụng Files của Ubuntu.

`overlay.json` mô tả màu/tọa độ/segment collision; `overlay_scene.pbtxt` là dữ liệu Scene đọc lại từ Gazebo để kiểm tra vị trí và rotation thực. `actual_track.jsonl` chứa điểm trail đo được; `actual_marker_list.pbtxt` xác nhận native marker tồn tại trong GUI; `actual_marker_sent.pbtxt` lưu điểm và unit scale gửi đi trong các lượt xác minh mới. Không dùng một ảnh chụp làm bằng chứng duy nhất cho đúng tọa độ.

Trên XWayland, client OpenGL của Gazebo có thể cho ảnh đen dù cửa sổ đang hiển thị. Bộ chụp đã sửa để xác thực PID của client rồi chụp frame Gazebo bao ngoài do Mutter quản lý; ảnh blank bị báo lỗi. Các lượt cũ có hậu tố `_verified`/`_retry` trước sửa ảnh vẫn được giữ để điều tra; dùng PNG của `visual_comparison_empty_rendered`, `visual_comparison_replay_rendered`, `visual_comparison_coordinates_rendered`, `visual_comparison_preview_rendered` và `visual_comparison_px4_sensors` làm bằng chứng hiển thị cuối.

PX4: đọc `runtime.json`, `gazebo/px4.log`, `gazebo/offboard.log`, `telemetry.csv`, `anchor.json`, `execution.json`. `cleanup.json` ghi exit code của các tiến trình ứng dụng sở hữu. Ứng dụng tự dọn phiên; không dùng `pkill`/`killall` để đóng các phiên khác.

## 10. Chẩn đoán cấu hình không hợp lệ

Ví dụ đã kiểm tra: Z quá thấp, phải trả mã lỗi 2 và không mở Gazebo/PX4:

```bash
python3 -m pso_flight_demo demo \
  --world worlds/empty.sdf --start 0 0 .2 --goal 3 2 3 \
  --mode px4 --headless
```

`failure.json` giải thích lỗi. Các lỗi thường gặp: `Expected 3 finite coordinates`, `Start and goal must differ`, A/B chạm inflated obstacle/bounds, không vượt floor clearance, `Unresolved SDF resource`, unsupported collision shape, moving/articulated obstacle, hoặc cột spawn/landing bị chặn. Endpoint hợp lệ không đồng nghĩa planner đã tìm được đường; xem collision certificate cho cả raw và smoothed.

Trong một lượt kiểm tra bổ sung, Gazebo/PX4 không cung cấp magnetometer cho Enhanced, PX4 báo `no heading reference` và hết 45 giây readiness. Phiên đó không arm và đã cleanup; log được giữ ở `runs/visual_comparison_px4_verified/enhanced/px4/`. Nếu gặp lỗi này, xem `gazebo/px4.log`, kiểm tra sensor/estimator rồi chạy lại bằng output mới. Không bỏ preflight, đổi tham số EKF hoặc ép arm. Hai lượt bay thành công trong `visual_comparison_px4_final` không có nghĩa khởi tạo luôn ổn định ở mọi lần chạy.

Bản cuối có thêm `sensor_preflight.json`: trước khi khởi động PX4, ứng dụng subscribe chỉ đọc và đợi ít nhất hai mẫu tăng timestamp của IMU, magnetometer, barometer và GPS. Các subscriber được giữ đến hết phiên. Nếu thiếu sensor, dừng trước khi tạo PX4/agent; không dùng dữ liệu giả hoặc đổi tham số để vượt preflight. Kiểm tra này được thêm sau khi phát hiện cả lỗi `barometer 0 missing` ở các lượt bổ sung. Nó tăng bằng chứng readiness, không cam kết mọi môi trường Gazebo sẽ hết lỗi sensor.

Replay cố ý cho phép đường cắt vật cản chỉ khi thêm **cả** `--mode replay --allow-collisions`; đoạn nguy hiểm vẫn đỏ và không được gọi là chuyến bay an toàn. PX4 từ chối tùy chọn này. SDF có actor, moving obstacle, obstacle model plugin, non-horizontal plane, nhiều floor elevation hoặc non-ENU/heading khác 0 không được bộ collision hiện tại hỗ trợ. Cylinder/sphere/mesh/box xoay dùng AABB bảo thủ, có thể từ chối cả vị trí thực tế còn trống. Custom world plugin làm chuyển động geometry không được mô hình planner hỗ trợ.

Nếu chạy qua sandbox bị chặn X11/Wayland hoặc Gazebo multicast (`Operation not permitted`, `getifaddrs`), chạy các lệnh GUI ở Ubuntu Terminal Desktop. `--headless` kiểm tra transport/server/pose mà không render GUI; kết quả headless không tự chứng minh ảnh đã hiển thị. Native TEXT của Ogre2 không dùng được ở bản này, nên nhãn hiện tại dùng plane texture và trail dùng LINE_STRIP.

## 11. Chạy kiểm thử lại

Sau bước chuẩn bị môi trường:

```bash
python3 -m unittest discover -s tests -v
PSO_GAZEBO_TEST=1 python3 -m unittest discover -s pso_flight_demo/tests -v
```

Lệnh thứ hai cần transport mạng cục bộ và chạy thêm Gazebo server thật. Bộ parity kiểm tra phương trình, RNG, seed, geometry và budget nghiên cứu. Kết quả, lệnh thử và hạn chế cụ thể được ghi trong `PSO_GAZEBO_VISUAL_COMPARISON_VALIDATION.md`.
