# Tóm tắt tối ưu hóa O1–O3 (2026-12-03/04, nhánh `feature/pso-optimization`)

Mọi số liệu bay là ArduPilot SITL, không phải bay thật. Chi tiết và đường dẫn dữ liệu: `O1_RESULTS.md`, `O2_RESULTS.md`, `O3_RESULTS.md`.

| Mục | Kết quả đo | Trạng thái |
|---|---|---|
| O1 nhiều seed (seed 20–49) | Khả thi 100% cả hai; Enhanced ngắn hơn Standard ở 3 world (rõ ở warehouse/obstacle, ≈0,005 m ở random8) | Xong |
| O2 `enhanced_clearance` (d_safe 0,45, λ 10, chọn trên seed 0–19) | Slack tăng ở random8 (0,081 → 0,450 m) và warehouse; obstacle không đổi; độ dài +2,3% tối đa | Lập kế hoạch: đạt 2/3 world. SITL `cylinders_avoidance`/`multi_obstacle`: 24/24 chuyến bị hủy ở biên lập kế hoạch. Với `--bounds-inset 0.25`: `multi_obstacle` 12/12 hoàn thành (2 chuyến seed 22 vào vùng đệm: 0.781, 0.843 m); `cylinders_avoidance` không lập kế hoạch được (đích cách biên 0,15 m) → **chưa kiểm chứng** |
| O3a rút gọn có chứng nhận | warehouse/obstacle về đường thẳng 2 điểm; random8 bỏ 1–2 điểm | Lập kế hoạch: đạt. SITL + waypoint: warehouse ANCHOR_DRIFT, random8 vào vùng đệm → **không khuyến nghị** với waypoint |
| O3b `carrot` (0,5/1,0/2,0 m/s) | Giảm gia tốc; nhanh hơn ở warehouse/obstacle khi v ≥ 1; lệch ngang lớn hơn trên đường Standard | Không `v` nào đạt quy tắc → giữ `waypoint` |
| Đường rút gọn + `carrot` (v 1,0 / 2,0; d_floor 0,45; 12 chuyến) | 12/12 hoàn thành, `strict` đúng cả 12; lệch ngang 0,106–0,197 m; a max 1,33–2,32 m/s²; warehouse không còn ANCHOR_DRIFT | Mỗi tổ hợp bay một lần; mặc định `--path`/`--follow` **không đổi** |
| Kiểm lại d_safe sau O3b | raw + waypoint lệch ≤ 0,27 m < 0,45; simplified + waypoint lệch tới 0,64 m; cylinders_avoidance lệch tới 0,87 m | d_safe **giữ 0,45** (chủ dự án quyết định 2026-12-04); d_safe không phải chặn trên của sai số bám |

Việc cần chủ dự án quyết định (không tự làm): `cylinders_avoidance` với biên thu hẹp (đích cách biên 0,15 m < M = 0,25 m); có dùng đường rút gọn
+ `carrot` làm mặc định hay không; cập nhật decision log.
