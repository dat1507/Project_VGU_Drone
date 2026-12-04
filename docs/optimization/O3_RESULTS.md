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

## O3b: quét `v` trong ArduPilot SITL (Task 9 Step 1)
Nhãn: `mode='ardupilot'`, `firmware='ArduPilot SITL'` — không phải bằng chứng bay thật. Mỗi ô là **một** chuyến (một seed manifest), không phải thống kê.

Lệnh (mỗi lần một `--output-root` mới, môi trường như `docs/ARDUPILOT_SITL_GUIDE_VI.md`: `.venv` + `PYTHONPATH=/usr/lib/python3/dist-packages`):
`python scripts/research_benchmark.py demo --mode ardupilot --headless --world W --scenario baseline --algorithms both --follow waypoint|carrot [--carrot-speed V] --output-root runs/ardupilot_O3b_<UTC>_<kiểu>_<W>`
với kiểu ∈ {waypoint, carrot0.5, carrot1.0, carrot2.0}; 12 thư mục `runs/ardupilot_O3b_20261204T0159..0222*`; lead = 1,5 m (mặc định).
Đo: `python3 scripts/tracking_metrics.py <24 thư mục> --csv docs/optimization/data/tracking_O3b_sweep.csv`. Code tại commit `1203de9`.
Chuyến waypoint so sánh là chuyến **mới** cùng lần quét (không dùng 6 chuyến cũ).

| world | thuật toán | kiểu | thành công | hoàn thành (s) | cross_track_max (m) | v max (m/s) | a max (m/s²) | dừng | k/c vật cản nhỏ nhất (m) | strict |
|---|---|---|---|---|---|---|---|---|---|---|
| warehouse | standard | waypoint | True | 24.59 | 0.190 | 1.78 | 3.09 | 0 | 1.241 | True |
| warehouse | standard | carrot 0.5 | True | 31.20 | 0.165 | 0.54 | 1.15 | 0 | 1.230 | True |
| warehouse | standard | carrot 1.0 | True | 16.29 | 0.233 | 1.13 | 1.45 | 0 | 1.254 | True |
| warehouse | standard | carrot 2.0 | True | 11.29 | 0.281 | 1.61 | 2.28 | 0 | 1.330 | True |
| warehouse | enhanced | waypoint | True | 24.91 | 0.119 | 1.76 | 3.02 | 0 | 1.348 | True |
| warehouse | enhanced | carrot 0.5 | True | 29.72 | 0.126 | 0.57 | 1.19 | 0 | 1.328 | True |
| warehouse | enhanced | carrot 1.0 | True | 15.61 | 0.114 | 1.05 | 1.45 | 0 | 1.336 | True |
| warehouse | enhanced | carrot 2.0 | True | 10.79 | 0.127 | 1.64 | 2.25 | 0 | 1.342 | True |
| obstacle | standard | waypoint | True | 20.60 | 0.124 | 1.02 | 1.99 | 0 | 3.530 | True |
| obstacle | standard | carrot 0.5 | True | 18.70 | 0.154 | 0.54 | 1.21 | 0 | 3.524 | True |
| obstacle | standard | carrot 1.0 | True | 10.01 | 0.205 | 1.05 | 1.42 | 0 | 3.540 | True |
| obstacle | standard | carrot 2.0 | True | 7.10 | 0.225 | 1.60 | 2.25 | 0 | 3.586 | True |
| obstacle | enhanced | waypoint | True | 19.09 | 0.153 | 1.20 | 2.15 | 0 | 3.487 | True |
| obstacle | enhanced | carrot 0.5 | True | 17.10 | 0.108 | 0.53 | 1.22 | 0 | 3.497 | True |
| obstacle | enhanced | carrot 1.0 | True | 9.19 | 0.135 | 1.06 | 1.44 | 0 | 3.496 | True |
| obstacle | enhanced | carrot 2.0 | True | 6.43 | 0.150 | 1.59 | 2.32 | 0 | 3.505 | True |
| random8 | standard | waypoint | True | 7.62 | 0.269 | 3.60 | 4.00 | 0 | 0.916 | True |
| random8 | standard | carrot 0.5 | True | 19.11 | 0.112 | 0.54 | 1.16 | 0 | 0.919 | True |
| random8 | standard | carrot 1.0 | True | 10.20 | 0.121 | 1.06 | 1.43 | 0 | 0.919 | True |
| random8 | standard | carrot 2.0 | True | 7.01 | 0.183 | 1.65 | 2.25 | 0 | 0.909 | True |
| random8 | enhanced | waypoint | True | 8.00 | 0.138 | 3.54 | 4.08 | 0 | 0.911 | True |
| random8 | enhanced | carrot 0.5 | True | 18.82 | 0.122 | 0.56 | 1.27 | 0 | 0.912 | True |
| random8 | enhanced | carrot 1.0 | True | 10.10 | 0.120 | 1.06 | 1.39 | 0 | 0.912 | True |
| random8 | enhanced | carrot 2.0 | True | 7.11 | 0.168 | 1.63 | 2.23 | 0 | 0.902 | True |

Áp quy tắc khai báo trước (đạt khi, so với waypoint cùng world/thuật toán/seed: hoàn thành nhanh hơn **và** `route_cross_track_max_m`
không lớn hơn **và** không chuyến nào dừng vì cổng an toàn; chọn `v` lớn nhất đạt trên **mọi** chuyến):
- 0,5 m/s: **không đạt** (chậm hơn ở warehouse ×2, random8 ×2; obstacle standard lệch ngang 0.154 > 0.124).
- 1,0 m/s: **không đạt** (lệch ngang lớn hơn: warehouse standard 0.233 > 0.190, obstacle standard 0.205 > 0.124; random8 chậm hơn ×2: 10.2/10.1 s so với 7.6/8.0 s).
- 2,0 m/s: **không đạt** (lệch ngang lớn hơn: warehouse standard/enhanced, obstacle standard, random8 enhanced 0.168 > 0.138).
- Không chạy 3,0 m/s (chỉ chạy khi cả ba đạt).

**Kết luận theo quy tắc: không `v` nào đạt → giữ `--follow waypoint` làm mặc định.** Nhận xét chỉ theo số: mọi 24 chuyến thành công, không dừng
giữa đường, mọi chuyến giữ ≥ 0,85 m tới AABB thật; `carrot` giảm gia tốc lớn nhất (≈1,2–2,3 so với 2,0–4,1 m/s²) và rút ngắn thời gian ở
warehouse/obstacle với v ≥ 1,0, nhưng làm tăng lệch ngang ở đường Standard (nhiều góc rẽ) và chậm hơn ở random8 (kiểu waypoint ở random8
đạt ~3,6 m/s vì chỉ có 5 điểm).

## O3a bay thật trong SITL: đường rút gọn (Task 9 Step 1b)
Vì không `v` nào đạt, dùng `--follow waypoint`. Lệnh:
`python scripts/research_benchmark.py demo --mode ardupilot --headless --world W --scenario baseline --algorithms both --path simplified --follow waypoint --output-root runs/ardupilot_O3a_<UTC>_simplified_waypoint_<W>`
→ `runs/ardupilot_O3a_20261204T022442Z_simplified_waypoint_warehouse`, `..._20261204T022616Z_..._obstacle`, `..._20261204T022751Z_..._random8`.
Đo: `docs/optimization/data/tracking_O3a_simplified_flight.csv`. So với chuyến `raw` waypoint của Step 1 (cùng world/thuật toán/seed).

**Sàn khoảng hở của các đường đã bay:** lệnh trên không truyền `--d-safe`, nên cả 6 đường rút gọn dùng `d_floor = 0` (`simplification.d_floor_m = 0.0` trong `standard.json`/`enhanced.json`), khác nghiên cứu O3a ở trên (`d_floor = 0,45`). Với `d_floor = 0` quy tắc chỉ bảo đảm không va chạm, không bảo đảm giữ slack. Tính lại sau đó bằng `path_clearance` (32 mẫu/đoạn) trên `raw_waypoints` và `simplified_waypoints` đã lưu: slack không giảm ở chuyến nào — warehouse standard 0.363 → 0.581, enhanced 0.462 → 0.581; obstacle standard 2.700 → 2.750, enhanced 2.646 → 2.750; random8 standard 0.089 → 0.089, enhanced 0.082 → 0.082 (m).

| world | thuật toán | điểm | kết quả | hoàn thành (s) simplified / raw | cross_track_max (m) simplified / raw | a max (m/s²) simplified / raw | v max (m/s) | k/c vật cản nhỏ nhất (m) | strict |
|---|---|---|---|---|---|---|---|---|---|
| warehouse | standard | 2 | **FAILED** | — / 24.59 | 0.108 / 0.190 | 3.49 / 3.09 | 5.33 | 1.568 | True |
| warehouse | enhanced | 2 | **FAILED** | — / 24.91 | 0.122 / 0.119 | 3.55 / 3.02 | 5.77 | 1.420 | True |
| obstacle | standard | 2 | LANDED_AFTER_ROUTE | 3.39 / 20.60 | 0.098 / 0.124 | 4.03 / 1.99 | 4.39 | 3.594 | True |
| obstacle | enhanced | 2 | LANDED_AFTER_ROUTE | 3.30 / 19.09 | 0.111 / 0.153 | 3.96 / 2.15 | 4.40 | 3.595 | True |
| random8 | standard | 3 | LANDED_AFTER_ROUTE | 5.18 / 7.62 | **0.639** / 0.269 | 4.06 / 4.00 | 3.60 | 0.861 | True |
| random8 | enhanced | 3 | LANDED_AFTER_ROUTE | 5.19 / 8.00 | **0.487** / 0.138 | 4.11 / 4.08 | 3.54 | **0.835** | **False** |

Lỗi nguyên văn (warehouse, cả hai): `ValueError: ANCHOR_DRIFT: EKF differs from Gazebo ground truth by 0.510 m (limit 0.500 m)` (standard),
`... by 0.518 m (limit 0.500 m)` (enhanced), xảy ra ngay sau khi chuyển sang `follow` với một mục tiêu cách 14,4 m; xe tăng tốc tới 5,3–5,8 m/s.
Cổng an toàn hoạt động đúng; không nới ngưỡng.

Nêu thẳng: đường rút gọn bay bằng kiểu waypoint **không an toàn hơn**: (1) mục tiêu nhảy xa làm xe tăng tốc mạnh (warehouse thất bại ở cổng
ANCHOR_DRIFT); (2) ở random8 xe cắt góc ở 3,5 m/s, lệch ngang 0,49–0,64 m (gấp 2–4 lần đường raw) và chuyến Enhanced **vào vùng đệm**
(0,835 m < 0,85 m; worker không dừng vì cổng va chạm của worker chỉ dùng `radius`, không gồm `margin`). Đường rút gọn được chứng nhận ở bước
lập kế hoạch, nhưng kiểu bám waypoint không giữ xe trên đường đó khi đoạn dài và góc rẽ gắt.

## Kiểm lại `d_safe` sau O3b (Task 9 Step 3)
`d_safe` đã đóng băng = 0,45 m. Kiểu bám đã chọn = `waypoint`.
- Đường `raw`, waypoint (Step 1, 6 chuyến): `route_cross_track_max_m` 0.119–0.269 m < 0,45 m.
- Đường `simplified`, waypoint (Step 1b, 4 chuyến hoàn thành): 0.098–0.639 m; random8 **0.639 m và 0.487 m > 0,45 m**.
- Các chuyến `carrot` (không được chọn): 0.108–0.281 m < 0,45 m.

**Khuyến nghị (không tự đổi `d_safe`, chờ chủ dự án):** với đường `raw` + waypoint, `d_safe = 0,45 m` lớn hơn độ lệch ngang đo được.
Với đường rút gọn + waypoint, độ lệch ngang ở random8 vượt `d_safe` và đã có một chuyến vào vùng đệm, nên **không** nên dùng
`--path simplified` với `--follow waypoint` khi có vật cản gần; nếu muốn dùng đường rút gọn thì cần kiểu bám giữ xe trên đường
(ví dụ `carrot`, chưa thử với đường rút gọn) hoặc tăng `d_safe` cho đường rút gọn — cả hai cần chủ dự án quyết định và đo lại.

**Quyết định của chủ dự án (2026-12-04): giữ `d_safe = 0,45 m`, không chạy thêm gì cho mục này.** Ghi rõ: với `--follow waypoint` ở random8
`cylinders_avoidance` (đường raw, ArduPilot SITL, các chuyến bị hủy ở biên — số đo tới lúc hủy), `route_cross_track_max_m` lên tới **0.868 m**
(Enhanced seed 29) và **0.867 m** (`enhanced_clearance` seed 26), vượt `d_safe` 0,45 m (nguồn `docs/optimization/data/tracking_O2_check_flights.csv`,
`runs/ardupilot_O2check_20261204T023400Z_cylinders_avoidance`). Vì vậy `d_safe` **không phải chặn trên của sai số bám**: nó là khoảng hở
mong muốn khi lập kế hoạch, không bảo đảm xe thật/SITL ở trong `d_safe` quanh đường.

## Đường rút gọn + carrot (chủ dự án yêu cầu 2026-12-04; tổ hợp chưa đo trước đây)

ArduPilot SITL, không phải bay thật. Baseline, seed manifest (warehouse/obstacle 42, random8 43), `--algorithms both`, mỗi lần một `--output-root` mới:
`python scripts/research_benchmark.py demo --mode ardupilot --headless --world W --scenario baseline --algorithms both --path simplified --follow carrot --carrot-speed V --d-safe 0.45 --clearance-weight 10 --output-root runs/ardupilot_O3c_<UTC>_simplified_carrot<V>_<W>`
→ `runs/ardupilot_O3c_20261204T090515Z_simplified_carrot1.0_warehouse`, `..._20261204T090718Z_simplified_carrot2.0_warehouse`,
`..._20261204T090912Z_simplified_carrot1.0_obstacle`, `..._20261204T091057Z_simplified_carrot2.0_obstacle`,
`..._20261204T091237Z_simplified_carrot1.0_random8`, `..._20261204T091424Z_simplified_carrot2.0_random8`.
Kiểm tra: cả 12 `<thuật toán>.json` có `selected_path = simplified`, `simplification.d_floor_m = 0.45`; `flight_config.json` có `follow = carrot` và
`carrot_speed_mps` đúng v. Đường rút gọn **trùng hệt** đường đã bay ở Step 1b (d_floor 0): warehouse/obstacle 17 → 2 điểm, random8 5 → 3 điểm
(so `simplified_waypoints`), nên khác biệt dưới đây chỉ do kiểu bám.

Đo: `docs/optimization/data/tracking_O3c_simplified_carrot.csv`. So với: raw + waypoint (bước quét v, `docs/optimization/data/tracking_O3b_sweep.csv`,
các dòng `waypoint`) và simplified + waypoint (Step 1b, `docs/optimization/data/tracking_O3a_simplified_flight.csv`), cùng world/thuật toán/seed.
Mỗi tổ hợp bay một lần.

| world | thuật toán | v | kết quả | hoàn thành (s): mới / raw+wp / simp+wp | cross_track_max (m): mới / raw+wp / simp+wp | a max (m/s²): mới / raw+wp / simp+wp | k/c vật cản nhỏ nhất (m): mới / raw+wp / simp+wp | strict: mới / raw+wp / simp+wp |
|---|---|---|---|---|---|---|---|---|
| warehouse | standard | 1.0 | LANDED_AFTER_ROUTE | 15.50 / 24.59 / FAILED | 0.106 / 0.190 / 0.108 | 1.33 / 3.09 / 3.49 | 1.419 / 1.241 / 1.568 | True / True / True |
| warehouse | standard | 2.0 | LANDED_AFTER_ROUTE | 10.73 / 24.59 / FAILED | 0.126 / 0.190 / 0.108 | 2.31 / 3.09 / 3.49 | 1.427 / 1.241 / 1.568 | True / True / True |
| warehouse | enhanced | 1.0 | LANDED_AFTER_ROUTE | 15.50 / 24.91 / FAILED | 0.117 / 0.119 / 0.122 | 1.35 / 3.02 / 3.55 | 1.419 / 1.348 / 1.420 | True / True / True |
| warehouse | enhanced | 2.0 | LANDED_AFTER_ROUTE | 10.69 / 24.91 / FAILED | 0.113 / 0.119 / 0.122 | 2.32 / 3.02 / 3.55 | 1.427 / 1.348 / 1.420 | True / True / True |
| obstacle | standard | 1.0 | LANDED_AFTER_ROUTE | 9.11 / 20.60 / 3.39 | 0.109 / 0.124 / 0.098 | 1.32 / 1.99 / 4.03 | 3.600 / 3.530 / 3.594 | True / True / True |
| obstacle | standard | 2.0 | LANDED_AFTER_ROUTE | 6.41 / 20.60 / 3.39 | 0.117 / 0.124 / 0.098 | 2.30 / 1.99 / 4.03 | 3.601 / 3.530 / 3.594 | True / True / True |
| obstacle | enhanced | 1.0 | LANDED_AFTER_ROUTE | 9.09 / 19.09 / 3.30 | 0.112 / 0.153 / 0.111 | 1.36 / 2.15 / 3.96 | 3.598 / 3.487 / 3.595 | True / True / True |
| obstacle | enhanced | 2.0 | LANDED_AFTER_ROUTE | 6.41 / 19.09 / 3.30 | 0.121 / 0.153 / 0.111 | 2.30 / 2.15 / 3.96 | 3.597 / 3.487 / 3.595 | True / True / True |
| random8 | standard | 1.0 | LANDED_AFTER_ROUTE | 10.20 / 7.62 / 5.18 | 0.137 / 0.269 / 0.639 | 1.46 / 4.00 / 4.06 | 0.919 / 0.916 / 0.861 | True / True / True |
| random8 | standard | 2.0 | LANDED_AFTER_ROUTE | 7.00 / 7.62 / 5.18 | 0.197 / 0.269 / 0.639 | 2.32 / 4.00 / 4.06 | 0.907 / 0.916 / 0.861 | True / True / True |
| random8 | enhanced | 1.0 | LANDED_AFTER_ROUTE | 10.10 / 8.00 / 5.19 | 0.116 / 0.138 / 0.487 | 1.37 / 4.08 / 4.11 | 0.912 / 0.911 / 0.835 | True / True / False |
| random8 | enhanced | 2.0 | LANDED_AFTER_ROUTE | 7.11 / 8.00 / 5.19 | 0.163 / 0.138 / 0.487 | 2.25 / 4.08 / 4.11 | 0.902 / 0.911 / 0.835 | True / True / False |

**12/12 chuyến LANDED_AFTER_ROUTE, không lỗi, `strict = True` ở cả 12.** So với simplified + waypoint: warehouse không còn ANCHOR_DRIFT;
lệch ngang ở random8 giảm từ 0.639/0.487 m xuống 0.116–0.197 m (dưới `d_safe` 0,45); `enhanced` random8 không còn vào vùng đệm (0.835 → 0.901–0.912 m);
a max 1.33–2.32 m/s² thay vì 3.49–4.11. Ở obstacle/random8 chậm hơn simplified + waypoint (vận tốc bị giới hạn bởi v), warehouse/obstacle
nhanh hơn raw + waypoint. Chỉ là số đo một lần mỗi tổ hợp; **không đổi mặc định** `--path auto` / `--follow waypoint` của dự án.
