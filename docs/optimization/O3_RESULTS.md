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
