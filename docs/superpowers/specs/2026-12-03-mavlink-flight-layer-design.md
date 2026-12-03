# Thiết kế: lớp bay MAVLink cho chương trình bay ảo (hướng B)

Ngày: 2026-12-03 · Trạng thái: **bản nháp, chờ chủ dự án duyệt** · Kích thước: dự án (nhiều bước)
Nhãn: [CONFIRMED] đã đọc trong mã · [OWNER] chủ dự án đã nói · [PROPOSAL] đề xuất mới · [VERIFY] cần kiểm chứng trước khi dựa vào.

## 1. Ý định và lý do
- [OWNER] Mục tiêu chung: tối ưu chương trình bay ảo (Gazebo) và giữ nó sẵn sàng nạp lên drone thật khi có phần cứng.
- [OWNER] Firmware thật sẽ là **ArduPilot** (chắc chắn). Chưa có drone thật; bo mạch, cảm biến, động cơ chưa biết.
- [OWNER] Thứ tự làm: **(1) lớp bay MAVLink trước, (2) tối ưu thuật toán PSO sau**. Tài liệu này chỉ thiết kế bước (1).
- Lý do: lớp bay hiện tại nói chuyện với PX4 qua ROS 2 + XRCE-DDS (`px4_msgs`), nên không điều khiển được ArduPilot. MAVLink là giao thức cả hai đều hiểu, và dùng được cả trong mô phỏng lẫn trên phần cứng (chỉ khác chuỗi kết nối).

## 2. Mục tiêu / không phải mục tiêu / điều phải tránh
Mục tiêu:
1. Chạy được kịch bản `baseline` của 3 world hiện có trong **ArduPilot SITL + Gazebo Harmonic**, với cả Standard và Enhanced PSO, đi qua cùng lớp an toàn như hiện nay.
2. Cùng một lớp MAVLink dùng cho mô phỏng và (sau này) cho drone thật; sự khác biệt chỉ là chuỗi kết nối (UDP trong SITL, cổng serial trên Raspberry Pi).
3. Không cần ROS 2 cho đường bay.
Không phải mục tiêu: sửa PSO hay planner; so sánh nhiều thuật toán; Edge AI/vật cản động; bay thật; hỗ trợ PX4 song song (có thể được, không cam kết); viết lại benchmark ngoài việc thêm chế độ bay mới.
Điều phải tránh (thất bại dù chạy được): nới lỏng cổng an toàn để "cho chạy"; coi kết quả SITL là bằng chứng sẵn sàng bay thật; xóa hay ghi đè `runs/`; thêm đường code bật lệnh arm/cất cánh trên phần cứng mà không có xác nhận rõ ràng.

## 3. Hiện trạng (đã đọc mã)
- [CONFIRMED] Không phụ thuộc PX4/ROS, dùng lại được: planner, `sdf_world`, `geometry`, `research_geometry`, `groundtruth.py` (Gazebo transport), `safety.py` (Observation, Freshness, RouteTracker, check_observation), `frames.py` (cần đổi nhãn nguồn), benchmark.
- [CONFIRMED] Gắn chặt PX4/ROS, phải thay: `integrated_ros.py` (667 dòng), `ros_follower.py`, `dds_observer.py`, `dds_evidence.py`, `px4_worker.py`, `px4_adapter.py`, `px4_runtime.py`, `session_launcher.py` (728), `launch_plan.py`, `runtime_preparation.py`, `runtime_readiness.py`. Khoảng 34/45 file có nhắc PX4/ROS/DDS, nhiều file chỉ là chuỗi cấu hình; mức sửa từng file chưa đo.
- [CONFIRMED] Chi tiết PX4 nằm ngay trong `safety.py`: `matching_ack` cố định sysid 245/compid 191; `topic_name` thêm hậu tố phiên bản message; `check_observation` dùng bộ đếm reset EKF của PX4 (`RESET_FIELDS`).
- [CONFIRMED] `ros_follower.py` cố ý **không có** lệnh arm/cất cánh; cất cánh ở đường chính do `integrated_flight.py` (máy trạng thái) điều khiển.
- [CONFIRMED] `RouteTracker` đang giới hạn tốc độ 0,2 m/s, dung sai 0,10 m, sai lệch bám tối đa 0,25 m, giữ 5 s tại mỗi điểm ("first-demo").

## 4. Các hướng đã cân nhắc
- **A. Thêm lớp MAVLink cạnh lớp PX4.** Giữ được bằng chứng PX4, nhưng hai đường code. Chủ dự án không chọn.
- **B. Thay hẳn lớp PX4 bằng MAVLink (ĐƯỢC CHỌN [OWNER]).** Một đường code, cùng giao thức cho sim và thật. Đổi lại: bỏ bộ kiểm tra thời gian/đối chiếu qua DDS; lớp PX4 chỉ còn trong lịch sử git (commit `7f97ea4`, nhánh `feature/pso-gazebo-end-to-end`).
- C. Dùng DDS riêng của ArduPilot: loại, vì không dùng chung được với đường thật qua serial và không chung giao thức.

## 5. Thiết kế (các phần theo quyết định đã chọn)
1. **Giao diện `FlightLink`** (module mới, tên là lựa chọn của người xây): `connect`, `observe() -> Observation`, `set_mode`, `arm`, `takeoff(độ cao)`, `send_position_target(NED)`, `land`, `send_heartbeat`. Một bản cài đặt `MavlinkLink` dùng `pymavlink` (hoặc MAVSDK, người xây quyết định sau khi thử). Bản giả `FakeLink` dùng cho kiểm thử đơn vị.
2. **Giữ lớp an toàn**, chỉnh tối thiểu: bỏ mã cứng sysid/compid; ACK lấy từ `COMMAND_ACK`; thời gian từ MAVLink (`time_boot_ms`); "xác nhận chế độ" phải khớp cả ACK lẫn chế độ thực tế (đã có ở `mode_confirmed`); mọi cổng cũ (dữ liệu cũ/đứng, tilt >15°, sai lệch bám, failsafe) vẫn hoạt động.
3. **Khung tọa độ:** ArduPilot trả vị trí NED so với gốc EKF; neo `FrameAnchor` đo từ ground truth Gazebo vẫn dùng được, chỉ đổi nhãn nguồn (hiện đang bắt buộc chuỗi `px4_groundtruth_and_local_position`).
4. **Trình khởi động phiên mới** thay `session_launcher`: khởi động Gazebo + ArduPilot SITL do dự án sở hữu (cổng ngẫu nhiên, dọn tiến trình khi kết thúc như hiện nay), không cần ROS/DDS agent.
5. **Mô hình drone và world:** world SDF vẫn được chèn thêm plugin cảm biến; thay mô hình X500 PX4 bằng mô hình ArduPilot (ví dụ `iris` trong `ardupilot_gazebo`) [VERIFY tên mô hình/plugin khi lập kế hoạch].
6. **Chế độ chạy:** thêm một chế độ benchmark cho SITL ArduPilot (tên do người xây chọn). Chế độ `px4` cũ bị gỡ hoặc đánh dấu không còn hỗ trợ; quyết định khi lập kế hoạch, báo lại chủ dự án.
7. **Ranh giới phần cứng:** chuỗi kết nối cho cổng serial có thể cấu hình nhưng mọi đường điều khiển thật yêu cầu cờ xác nhận tường minh (cùng tinh thần `CONTROL_APPROVED` hiện có). Không có đường code bay thật được bật mặc định.

## 6. Tiêu chí hoàn thành
1. Planner cho cùng kết quả như trước (không đổi mã planner; so sánh đầu ra kế hoạch trước/sau).
2. Kiểm thử đơn vị với `FakeLink` cho: dữ liệu cũ, chế độ không xác nhận, ACK bị từ chối, sai lệch bám, mất heartbeat; tất cả phải làm chuyến bay dừng an toàn.
3. Chạy SITL+Gazebo: `baseline` của warehouse, obstacle, random8, cả Standard và Enhanced, ghi vào thư mục `runs/` mới; kết quả (kể cả thất bại) được lưu và báo cáo đúng nhãn, không gọi là bay thật.
4. Cập nhật tài liệu dự án (quyết định D-mới, câu hỏi còn mở, hướng dẫn chạy).

## 7. Thứ tự làm đề xuất [PROPOSAL]
0. Chủ dự án cài ArduPilot SITL + plugin Gazebo và chạy thử thủ công (hướng dẫn trong phần trả lời).
1. Giao diện + `FakeLink` + kiểm thử đơn vị.
2. `MavlinkLink` chạy trên SITL không Gazebo (chỉ ArduPilot SITL).
3. Tích hợp Gazebo + 3 world + trình khởi động phiên.
4. Chế độ benchmark mới, chạy `baseline`, ghi tài liệu.

## 8. Việc để người xây tự xử lý (cần kiểm chứng, không đoán)
- [VERIFY] Cách phát hiện "EKF bị reset/đổi gốc" trên ArduPilot (PX4 có bộ đếm reset trong `vehicle_local_position`, ArduPilot qua MAVLink có thể khác).
- [VERIFY] Quy trình GUIDED của ArduCopter: arm rồi cất cánh bằng lệnh takeoff (tài liệu nói phải bắt đầu trong 15 s sau arm; lệnh đặt vị trí chỉ có tác dụng khi đã bay); thời gian hết hạn của lệnh vị trí/vận tốc.
- [VERIFY] Heartbeat từ máy bay phụ gửi tới flight controller và cấu hình failsafe GCS (`FS_GCS_ENABLE`).
- [VERIFY] Giới hạn tốc độ 0,2 m/s và sai lệch 0,25 m có phù hợp ArduPilot không; chỉ chỉnh khi có số liệu, và ghi lại.
- [VERIFY] Hỗ trợ Ubuntu 24.04: trang chính thức của plugin Gazebo nêu Ubuntu 22.04, một số người dùng báo 24.04 chạy được. Máy chủ dự án đang dùng Ubuntu 24.04.5 + Gazebo Harmonic 8.15.
- Hiệu năng PSO trên Raspberry Pi (100 hạt × 200 vòng) chưa đo; chưa thuộc phạm vi này.

## 9. Hiệu chỉnh sau khi đọc sâu mã (2026-12-03, khi lập kế hoạch) [CONFIRMED]
- Đường bay thật sự của `research_benchmark.py --mode px4` là `e2e.py` → `px4_adapter.execute` → `px4_worker.execute` (một executor ROS 2 khoảng 250 dòng, có sẵn các kiểm tra riêng: dữ liệu cũ, ước lượng hợp lệ, bộ đếm reset EKF, ground truth Gazebo, giao cắt AABB, mắc kẹt). Nó **không** dùng `Mission` trong `integrated_flight.py`, `integrated_ros.py` hay `ros_follower.py`: đó là đường "bay có phê duyệt" riêng (cứng 17 waypoint, xác nhận `PX4_PSO_FLIGHT_APPROVED`), nằm ngoài phạm vi benchmark.
- Hệ quả: mục 5.2 ở trên phải hiểu là "giữ các kiểm tra an toàn của `px4_worker`, viết lại thành hàm thuần có kiểm thử"; `safety.py` chỉ tái dùng `Freshness` và `mode_confirmed`. Mục 5.1 đổi thành: lớp `MavlinkLink` (bọc `pymavlink`) + `ardupilot_worker.py`, không cần interface trừu tượng riêng (YAGNI); kiểm thử dùng kết nối giả.
- `pymavlink` đã được `px4_worker` dùng sẵn cho heartbeat GCS, nên không phải phụ thuộc mới.
- Quyết định của người lập kế hoạch (cần chủ dự án xem): thêm chế độ `ardupilot` **cạnh** `px4`, chưa xóa file PX4 trong kế hoạch này; xóa/đánh dấu ngừng hỗ trợ để làm sau khi SITL ArduPilot chạy ổn. Lý do: xóa không giúp chạy ArduPilot, và lịch sử/bằng chứng PX4 giữ nguyên miễn phí.
- Phần "đường bay có phê duyệt" (`integrated_*`, `ros_follower`) không được chuyển sang MAVLink trong kế hoạch này.
