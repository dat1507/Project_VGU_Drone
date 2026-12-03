# O3: chất lượng đường bay và cách bám đường

Nhãn: mọi số đo ở đây là **ArduPilot SITL** (`mode='ardupilot'`, `firmware='ArduPilot SITL'`), không phải bằng chứng bay thật.

## Kiểu bám hiện tại (waypoint)
Đo lại (không bay mới) bằng `python3 scripts/tracking_metrics.py <6 thư mục> --csv docs/optimization/data/tracking_waypoint_baseline.csv`
trên 6 chuyến `baseline` có sẵn:
`runs/ardupilot_{warehouse_20261203_162601,obstacle_20261203_163003,random8_20261203_163248}/demo_ardupilot_<world>_baseline_both_seed<42|43>/<standard|enhanced>/ardupilot`.

Cách tính (`scripts/tracking_metrics.py`): thời gian hoàn thành = sim-time từ dòng `follow` đầu tiên tới dòng `hover` đầu tiên;
tốc độ/gia tốc = sai phân hữu hạn trên `x/y/z_enu_m` trong cùng cửa sổ đó; dừng = đoạn `follow` liên tục có tốc độ < 0,15 m/s kéo dài ≥ 0,5 s;
khoảng cách vật cản = nhỏ nhất trên mọi dòng telemetry tới AABB thật trong `flight_config.json`; `strict_envelope_ok` = khoảng cách ≥ radius + margin (0,85 m).
`max_target_error_m` và `route_cross_track_max_m` chép từ `execution.json`.

| world | thuật toán | seed | trạng thái | hoàn thành (s) | v max (m/s) | a max (m/s²) | số lần dừng | k/c vật cản nhỏ nhất (m) | strict_envelope_ok | max_target_error_m | route_cross_track_max_m |
|---|---|---|---|---|---|---|---|---|---|---|---|
| warehouse | standard | 42 | LANDED_AFTER_ROUTE | 24.601 | 1.780 | 3.102 | 0 | 1.241 | True | 3.005 | 0.188 |
| warehouse | enhanced | 42 | LANDED_AFTER_ROUTE | 24.873 | 1.755 | 3.057 | 0 | 1.346 | True | 3.005 | 0.103 |
| obstacle | standard | 42 | LANDED_AFTER_ROUTE | 20.708 | 1.023 | 2.026 | 0 | 3.531 | True | 2.305 | 0.126 |
| obstacle | enhanced | 42 | LANDED_AFTER_ROUTE | 18.923 | 1.201 | 2.147 | 0 | 3.501 | True | 2.305 | 0.123 |
| random8 | standard | 43 | LANDED_AFTER_ROUTE | 7.600 | 3.598 | 3.975 | 0 | 0.920 | True | 5.042 | 0.271 |
| random8 | enhanced | 43 | LANDED_AFTER_ROUTE | 7.990 | 3.533 | 4.086 | 0 | 0.910 | True | 5.000 | 0.131 |

Nhận xét chỉ theo số: với ngưỡng đã khai báo (0,15 m/s trong ≥ 0,5 s), không chuyến nào có lần dừng giữa đường;
mục tiêu nhảy xa 2,3–5,0 m; độ lệch ngang lớn nhất 0,10–0,27 m; mọi chuyến giữ khoảng cách ≥ 0,85 m tới AABB thật.
Mỗi ô là **một** chuyến (một seed), không phải thống kê.

## O3a: đường rút gọn có chứng nhận (lập kế hoạch, chưa bay)
Mã: `pso_flight_demo/path_simplify.py` (commit `6c62ffb`). Tham lam từ đầu: từ đỉnh `i` nối tới đỉnh xa nhất `j` mà đoạn thẳng
không chạm vùng phồng (`collision_mask`) và `path_clearance ≥ min(slack của cả đường gốc, d_floor)`; trả đường gốc nếu kết quả
va chạm, dài hơn, hoặc nhiều điểm rẽ hơn. Đường gốc va chạm thì không rút gọn.

Lệnh: `python3 scripts/multi_seed_study.py --worlds all --algorithms standard enhanced enhanced_clearance --seeds 0-49 --d-safe 0.45 --lam 10 --simplify --output-root runs --label O3a_run`
→ `runs/stats_20261203T163945Z_O3a_run/` (450 dòng; `d_floor = 0,45 m` cho mọi thuật toán). Cột `length_m` của đường gốc trùng
390/390 dòng với O1/O2_eval. Kiểm tra trên mọi dòng khả thi: 0 vi phạm (độ dài không tăng, `turn_count` không tăng,
`min_slack_m ≥ min(gốc, 0,45)`). (Lần chạy đầu `runs/stats_20261203T163932Z_O3a` bị dừng sau 2 dòng vì ghi commit cũ; không dùng.)

Seed 20–49, trung vị [CI 95%] trước → sau (mọi đường gốc đều khả thi, n = 30):

| world | thuật toán | changed | length_m | waypoints | turn_count | total_turn_deg | min_slack_m |
|---|---|---|---|---|---|---|---|
| warehouse | standard | 30/30 | 14.961 [14.893, 15.027] → 14.422 | 17 → 2 | 14 → 0 | 331.4 → 0 | 0.449 [0.406, 0.483] → 0.581 |
| warehouse | enhanced | 30/30 | 14.585 [14.543, 14.620] → 14.422 | 17 → 2 | 12 → 0 | 152.0 → 0 | 0.523 [0.450, 0.606] → 0.581 |
| warehouse | enhanced_clearance | 30/30 | 14.545 [14.523, 14.571] → 14.422 | 17 → 2 | 12.5 → 0 | 136.6 → 0 | 0.593 [0.537, 0.642] → 0.581 |
| obstacle | standard | 30/30 | 9.053 [8.971, 9.123] → 8.000 | 17 → 2 | 15 → 0 | 629.7 → 0 | 2.614 [2.529, 2.703] → 2.750 |
| obstacle | enhanced | 30/30 | 8.259 [8.199, 8.321] → 8.000 | 17 → 2 | 14 → 0 | 263.4 → 0 | 2.666 [2.642, 2.736] → 2.750 |
| obstacle | enhanced_clearance | 30/30 | 8.259 [8.199, 8.321] → 8.000 | 17 → 2 | 14 → 0 | 263.4 → 0 | 2.666 [2.642, 2.736] → 2.750 |
| random8 | standard | 27/30 | 9.125 [9.123, 9.129] → 9.123 [9.085, 9.125] | 5 → 4 [3, 4] | 2 → 1 | 64.2 → 58.1 | 0.087 → 0.087 |
| random8 | enhanced | 30/30 | 9.120 [9.013, 9.122] → 9.120 [9.013, 9.122] | 5 → 3 [3, 4] | 1 → 1 | 59.4 → 57.8 | 0.081 → 0.081 |
| random8 | enhanced_clearance | 3/30 | 9.332 [9.326, 9.340] → 9.332 [9.326, 9.340] | 5 → 5 | 3 → 3 [2.5, 3] | 67.6 → 67.5 | 0.450 → 0.450 |

(Các ô không ghi CI ở cột "sau" có CI suy biến: cùng một giá trị trên cả 30 seed.)

Nêu thẳng theo số:
- Ở **warehouse** và **obstacle**, kịch bản `baseline` có đường thẳng A→B không chạm vùng phồng, nên mọi đường PSO bị rút về
  **đúng 2 điểm** (đoạn thẳng A→B: 14.422 m và 8.000 m, 0 điểm rẽ) trên 30/30 seed, bất kể thuật toán. Khác biệt độ dài giữa
  ba thuật toán ở hai world này biến mất sau rút gọn. Kết quả này cũng cho thấy `baseline` ở hai world này không cần né vật cản.
- Ở **warehouse**, đường thẳng có slack 0.581 m: cao hơn trung vị của Standard/Enhanced nhưng **thấp hơn** trung vị 0.593 m của
  `enhanced_clearance`; quy tắc chỉ bảo đảm sàn `min(slack gốc, d_floor=0,45)`, không bảo đảm giữ nguyên slack.
- Ở **random8**, rút gọn bỏ 1–2 waypoint ở Standard/Enhanced nhưng độ dài gần như không đổi và slack không đổi (đoạn sát vật cản
  nhất vẫn giữ). Với `enhanced_clearance`, chỉ 3/30 đường đổi vì lối tắt sẽ làm slack xuống dưới 0,45 m.
- Seed manifest: warehouse 42 và obstacle 42 về đường thẳng như trên; random8 43: Standard 5 → 3 điểm (9.132 → 9.126 m),
  Enhanced 5 → 3 (9.018 → 9.016 m), `enhanced_clearance` không đổi (5 điểm, 9.344 m, slack 0.450).

Chưa có số đo bay của đường rút gọn; mục "O3a bay thật trong SITL" làm ở Task 9 Step 1b.
