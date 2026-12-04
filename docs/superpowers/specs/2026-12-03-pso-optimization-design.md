# Thiết kế: tối ưu hóa PSO sau khi có lớp bay MAVLink

Ngày: 2026-12-03 · Trạng thái: **bản nháp, chờ chủ dự án duyệt** · Kích thước: dự án (3 giai đoạn + kiểm chứng bay)
Nhãn: [CONFIRMED] đã đọc trong mã/kết quả · [OWNER] chủ dự án đã nói · [PROPOSAL] đề xuất mới · [UNKNOWN] chưa đo.

## 1. Ý định và lý do
- [OWNER] Sau khi lớp bay MAVLink chạy xong thì tối ưu hóa chương trình bay ảo; chủ dự án đồng ý làm theo thứ tự: **(O1) thống kê nhiều seed trước, (O2) thêm khoảng cách an toàn sau**, rồi thêm **(O3) chất lượng đường bay: độ dài, độ mượt, số điểm rẽ và cách bám đường** (yêu cầu bổ sung 2026-12-03). Việc chuẩn bị cho drone thật ("hướng C") làm **sau** toàn bộ tối ưu hóa [OWNER].
- [CONFIRMED] Cách bám đường hiện tại là gửi lần lượt từng waypoint làm mục tiêu (mục tiêu "nhảy" tới điểm kế tiếp, cách 2–5 m): `max_target_error_m` trong `execution.json` của 6 chuyến baseline cuối là 2,3–5,0 m. Tốc độ, gia tốc và việc dừng giữa đường **chưa được phân tích** [UNKNOWN] (có sẵn `telemetry.csv`).
- [CONFIRMED] Hiện mọi so sánh Standard/Enhanced chỉ dựa trên **một seed** mỗi kịch bản (CSV `config/research_scenarios.csv`), nên chưa thể nói thuật toán nào tốt hơn.
- [CONFIRMED] Hàm mục tiêu = độ dài + 10.000 × va chạm nhị phân, không có khoảng cách an toàn (`planner.py`). Hậu quả đã thấy ở PX4: `cylinders_avoidance` có chuyến vào vùng đệm (0,711 m < 0,85 m) dù đường PSO không va chạm. Trong ArduPilot SITL, độ lệch ngang so với đường PSO đo được là 0,10–0,27 m (6 chuyến baseline cuối) [CONFIRMED trong `execution.json`].

## 2. Mục tiêu / không phải mục tiêu / điều phải tránh
Mục tiêu: (1) có số liệu nhiều seed, có khoảng tin cậy, cho Standard và Enhanced trên 3 world; (2) một biến thể PSO **mới** có khoảng cách an toàn, so sánh công bằng với hai bản cũ; (3) cải thiện chất lượng đường bay (độ dài, độ mượt, số điểm rẽ) mà vẫn được chứng nhận an toàn như cũ; (4) cách bám đường mượt hơn thay cho kiểu nhảy từng điểm, đo được bằng số; (5) kiểm chứng trong ArduPilot SITL, kể cả kịch bản `cylinders_avoidance` từng thất bại.
Không phải mục tiêu: sửa Standard/Enhanced hiện có; so sánh ~5 thuật toán (A*, RRT*, D* Lite...; đang bị D13 chặn, xem lại sau); đo tốc độ trên Raspberry Pi; đẩy việc đi đường lên bộ điều khiển bay (chế độ AUTO với nhiệm vụ nạp sẵn: để giai đoạn phần cứng); Edge AI; bay thật.
Điều phải tránh: làm đường "đẹp" nhưng không còn được chứng nhận va chạm (mục tiêu bám đường phải luôn nằm trên đường đã chứng nhận); thay đổi đầu ra của Standard/Enhanced (phá bản tái hiện luận văn, D1–D3); chọn tham số trên chính dữ liệu dùng để kết luận; kết luận "tốt hơn" từ một seed; coi kết quả SITL là bằng chứng bay thật; nới ngưỡng an toàn để chuyến bay "đạt".

## 3. So sánh hướng cũ và mới
| | Hiện tại (cũ) | Sau tối ưu (mới) |
|---|---|---|
| Số seed mỗi kịch bản | 1 | O1: 50 seed cố định (xem §5), cả hai thuật toán |
| Cách so sánh | độ dài của một lần chạy | trung vị + khoảng tin cậy bootstrap 95%, kiểm định Wilcoxon theo cặp seed |
| Chỉ số | độ dài, thời gian lập kế hoạch | thêm: tỉ lệ khả thi, vòng hội tụ, số lần đánh giá, **độ dư an toàn** `min_slack_m` (khoảng cách nhỏ nhất tới vật cản thật trừ 0,85 m) |
| Hàm mục tiêu | độ dài + 10.000 × va chạm | giữ nguyên cho 2 bản cũ; **biến thể mới** thêm phạt khi độ dư < `d_safe` (O2) |
| Hình dạng đường | 15 waypoint ngẫu nhiên của PSO, giữ nguyên | O3a: bản rút gọn có chứng nhận (bỏ waypoint thừa, ít điểm rẽ, ngắn hơn); không đo hình dạng ở bản cũ |
| Đo độ mượt | chưa có | `turn_count` (số điểm rẽ > 5°), `max_turn_deg`, `total_turn_deg` |
| Cách bám đường | gửi từng waypoint, mục tiêu nhảy 2–5 m, chờ tới điểm rồi mới sang điểm kế | O3b: mục tiêu "cà rốt" trượt dọc đường đã chứng nhận với tốc độ giới hạn, chỉ dừng ở đích; kiểu cũ vẫn giữ (`--follow waypoint`) để so sánh |
| Đo bám đường | độ lệch ngang, độ lệch tới đích | thêm: thời gian hoàn thành, tốc độ/gia tốc lớn nhất, số lần dừng giữa đường (tính từ `telemetry.csv`) |
| Phát hiện lỗi an toàn | sau khi bay (phát hiện ở chuyến PX4) | trước khi bay: lọc đường có độ dư thấp ở bước lập kế hoạch, rồi kiểm chứng SITL |
| Tên thuật toán | `standard`, `enhanced` | giữ nguyên + `enhanced_clearance` (tên tạm; gắn nhãn "mở rộng, không thuộc bản tái hiện luận văn") |
| Kịch bản SITL | `baseline` ×3 world | thêm `cylinders_avoidance` và `multi_obstacle` (random8) chạy cho cả 3 thuật toán |

## 4. Những thay đổi sẽ xuất hiện (dự kiến, chưa viết mã)
- Hàm hình học mới: khoảng cách từ điểm/đoạn tới AABB (vector hóa) trong `geometry.py`; **không** đổi `collision_mask`.
- Script mới `scripts/multi_seed_study.py`: chạy planner trực tiếp (không mở Gazebo), ghi CSV từng lần chạy + báo cáo markdown vào `runs/stats_<giờ>/`.
- Planner: biến thể mới là tùy chọn thêm vào `PlannerConfig`/`inertia` (hoặc hàm riêng); các thuật toán `baseline`/`enhanced` giữ nguyên số học. Bộ kiểm thử hồi quy planner (đã có, 3 world) phải vẫn đạt.
- `research_benchmark.py`/`e2e.py`: thêm tên thuật toán mới vào lựa chọn `--algorithms`.
- `pso_flight_demo/path_metrics.py` (hàm thuần): độ dài, `turn_count`, `max_turn_deg`, `total_turn_deg`, `min_slack_m`; dùng cho O1 trở đi.
- `pso_flight_demo/path_simplify.py` (O3a): rút gọn đường bằng đường nhìn thẳng, mỗi bước kiểm tra lại bằng `collision_mask` (vùng phồng) và độ dư; đầu ra mang nhãn riêng, không ghi đè `raw`.
- `ardupilot_worker.py` (O3b): thêm kiểu bám "cà rốt" chọn bằng cấu hình `follow` (`waypoint` mặc định, `carrot`); mọi cổng an toàn hiện có giữ nguyên; điều kiện "tới điểm" và phát hiện mắc kẹt điều chỉnh cho kiểu mới; telemetry thêm tốc độ mục tiêu. Tham số ArduPilot không bị ghi (D10).
- `scripts/tracking_metrics.py`: tính chỉ số bám đường từ `telemetry.csv` có sẵn.
- Tài liệu: báo cáo kết quả, cập nhật decision log.

## 5. Phương pháp (cố định trước khi chạy, để tránh chọn theo kết quả)
- Seed: 0–49 cho mỗi world. Tinh chỉnh `d_safe` và `λ` chỉ dùng seed **0–19**; kết luận chỉ dùng seed **20–49** (và 42, 43 của manifest được báo riêng). [PROPOSAL]
- Cấu hình mỗi kịch bản (jitter, bounds, 100 hạt × 200 vòng, 15 waypoint) lấy từ `config/research_worlds.json`; không đổi.
- Chỉ số chính (khai báo trước): (a) tỉ lệ đường khả thi (raw không va chạm vùng phồng), (b) độ dài trên các seed mà **cả hai** thuật toán đều khả thi. Các chỉ số còn lại là thăm dò.
- `d_safe` ban đầu [PROPOSAL]: 0,30 m, lấy từ độ lệch ngang lớn nhất đo ở SITL (0,27 m); phải coi là tham số cần quét (ví dụ 0,15/0,30/0,45) rồi chọn trên seed 0–19.
- Tiêu chí chấp nhận biến thể mới [PROPOSAL]: tỉ lệ khả thi không thấp hơn Enhanced; trung vị `min_slack_m` cao hơn có ý nghĩa; độ dài tăng không quá 10% (ngưỡng để chủ dự án quyết định sau khi thấy số liệu).
- Kiểm chứng SITL: `cylinders_avoidance`, `multi_obstacle` với 3 thuật toán, mỗi cái một seed manifest + vài seed khác; dùng kiểm toán AABB phồng nghiêm ngặt như D9. Ghi kết quả thật, kể cả thất bại.

## 5b. Giai đoạn O3: chất lượng đường bay
Thứ tự đề xuất: **O1 → O2 → O3a → O3b**. Vì kiểu bám đường (O3b) làm thay đổi độ lệch ngang, `d_safe` của O2 phải được kiểm tra lại một lần sau O3b trên seed giữ lại.
- **Đo trước (không bay mới):** đưa `path_metrics` vào O1 để có số độ dài/điểm rẽ/độ mượt của cả hai thuật toán cũ; chạy `tracking_metrics` trên `telemetry.csv` của 6 chuyến baseline SITL có sẵn để biết tốc độ, gia tốc, số lần dừng của kiểu bám hiện tại.
- **O3a, các hướng:** (A) rút gọn đường bằng đường nhìn thẳng có chứng nhận **(ĐỀ XUẤT)**: rẻ, xác định, không đổi PSO, an toàn vì mỗi đoạn mới đều kiểm tra lại; (B) thêm phạt góc rẽ vào hàm mục tiêu, gộp với biến thể O2: đẹp hơn nhưng thêm tham số và phải tuning; (C) làm mượt spline: đã có (`--path smoothed`), thường va chạm (D6), chỉ dùng khi chứng nhận cả polyline đã lấy mẫu và vẫn chỉ bay trên polyline đó. Làm A trước, B nếu A chưa đủ.
- **O3b, các hướng:** (A) mục tiêu "cà rốt" trượt dọc polyline đã chứng nhận với tốc độ `v` cố định **(ĐỀ XUẤT)**: giữ mục tiêu luôn nằm trên đường an toàn; `v` chọn bằng quét trong SITL (ví dụ 0,5/1,0/2,0 m/s) chứ không đoán; (B) gửi vận tốc dọc đường: phức tạp hơn, lệnh vận tốc của ArduPilot hết hạn nếu ngừng gửi [cần xác minh], không ưu tiên; (C) nạp nhiệm vụ AUTO cho ArduPilot tự đi: tốt cho failsafe nhưng đổi mô hình giám sát, để giai đoạn phần cứng.
- **Chấp nhận O3 [PROPOSAL]:** (a) đường rút gọn vẫn qua đủ kiểm tra va chạm và độ dư; số điểm rẽ và độ dài không tăng so với đường gốc; (b) kiểu `carrot` rút ngắn thời gian hoàn thành so với kiểu cũ trên cùng seed, độ lệch ngang lớn nhất không xấu hơn, không có chuyến mắc kẹt hay vi phạm cổng an toàn; (c) hai bản cũ vẫn cho đầu ra y hệt (hồi quy planner).

## 6. Ràng buộc
- Không sửa `pso_core.py` và hai thuật toán hiện có; không ghi đè `runs/`; mỗi lần chạy thư mục mới.
- Chạy lâu (nhiều seed) phải ghi kết quả từng lần để tiếp tục được khi bị ngắt.
- Thời gian một lần lập kế hoạch [UNKNOWN] chưa đo; đo ở bước đầu để biết 3 world × 50 seed × 3 thuật toán mất bao lâu.

## 7. Các hướng đã cân nhắc cho O2
- **A. Phạt trực tiếp độ dư an toàn trong hàm mục tiêu (ĐỀ XUẤT).** Đơn giản, cùng khung PSO, so sánh công bằng với hai bản cũ. Đổi lại: thêm tham số `d_safe`, `λ` cần chọn.
- B. Đổi hàm mục tiêu của chính `enhanced`. Loại: phá bản tái hiện, mất mốc so sánh.
- C. Chỉ lọc sau khi lập kế hoạch (chạy nhiều seed, chọn đường độ dư cao nhất). Rẻ, không đổi thuật toán, nhưng không cải thiện được khi mọi seed đều sát vật cản; có thể dùng bổ sung ở O1.

## 8. Việc để người xây tự quyết
Ngưỡng góc rẽ đếm `turn_count` (đề xuất 5°), cách rút gọn (tham lam từ đầu hay từ hai phía), độ dài bước của "cà rốt" và khoảng nhìn trước, cách tính khoảng cách đoạn–AABB (lấy mẫu điểm hay công thức đóng), số mẫu mỗi đoạn, dạng phạt (tuyến tính hay bình phương), cấu trúc thư mục báo cáo, cách chia nhỏ lần chạy để tiếp tục.
