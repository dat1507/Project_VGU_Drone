# O2: biến thể `enhanced_clearance` (mở rộng, không thuộc bản tái hiện luận văn)

Fitness = độ dài + 10.000 × va chạm + λ · max(0, d_safe − `path_clearance`) (phạt tuyến tính; `path_clearance` lấy mẫu 32 điểm/đoạn,
khoảng cách tới AABB thật − 0,85 m). Lịch quán tính như `enhanced`. Standard/Enhanced không đổi (hồi quy planner đạt).

## Tinh chỉnh (seed 0–19) — Step 1
Lệnh, với mỗi cặp D ∈ {0.15, 0.30, 0.45}, L ∈ {1, 10, 100}:
`python3 scripts/multi_seed_study.py --worlds all --algorithms standard enhanced enhanced_clearance --seeds 0-19 --d-safe D --lam L --output-root runs --label O2_tune_dD_lL`
→ 9 thư mục `runs/stats_20261203T1557..1624*_O2_tune_d*_l*/` (mỗi thư mục 180 dòng).
Cách làm với hai bản cũ: **chạy lại** trong mỗi study thay vì dùng lại `results.csv` của O1; đã kiểm tra 1080/1080 dòng
Standard/Enhanced trùng `length_m` với O1 (`runs/stats_20261203T154850Z_O1`). Thời gian: ≈ 3,3 phút/cấu hình
(`enhanced_clearance` warehouse ≈ 6,5 s/lần so với 0,52 s của Enhanced).

## Áp quy tắc khai báo trước — Step 2 (ghi trước khi chạy seed 20–49)
Script: `python3 docs/optimization/data/o2_select.py runs/stats_*_O2_tune_* --csv docs/optimization/data/O2_tuning_table.csv`.
Đủ điều kiện = ở **từng** world: tỉ lệ khả thi ≥ Enhanced và trung vị độ dài (seed cả hai cùng khả thi) ≤ 1,10 × Enhanced.
Chọn trung bình-theo-world của trung vị `min_slack_m` (của `enhanced_clearance`, trên seed nó khả thi) cao nhất; chênh < 0,01 m → λ nhỏ hơn rồi d_safe nhỏ hơn.

| d_safe | λ | đủ ĐK | warehouse: tỉ số độ dài / slack | obstacle: tỉ số / slack | random8: tỉ số / slack | TB slack |
|---|---|---|---|---|---|---|
| 0.15 | 1 | có | 1.0000 / 0.507 | 1.0000 / 2.680 | 1.0071 / 0.150 | 1.1124 |
| 0.15 | 10 | có | 1.0005 / 0.507 | 1.0000 / 2.680 | 1.0065 / 0.151 | 1.1127 |
| 0.15 | 100 | có | 1.0000 / 0.539 | 1.0000 / 2.680 | 1.0068 / 0.150 | 1.1234 |
| 0.30 | 1 | có | 1.0001 / 0.531 | 1.0000 / 2.680 | 1.0120 / 0.300 | 1.1703 |
| 0.30 | 10 | có | 1.0020 / 0.565 | 1.0000 / 2.680 | 1.0124 / 0.301 | 1.1819 |
| 0.30 | 100 | có | 1.0007 / 0.492 | 1.0000 / 2.680 | 1.0134 / 0.301 | 1.1578 |
| 0.45 | 1 | có | 0.9985 / 0.559 | 1.0000 / 2.680 | 1.0164 / 0.355 | 1.1982 |
| 0.45 | 10 | có | 0.9982 / 0.571 | 1.0000 / 2.680 | 1.0296 / 0.450 | 1.2339 |
| 0.45 | 100 | có | 0.9975 / 0.600 | 1.0000 / 2.680 | 1.0553 / 0.450 | 1.2434 |

Tham chiếu Enhanced (seed 0–19): tỉ lệ khả thi 100% ở cả 3 world; trung vị slack warehouse 0.507, obstacle 2.680, random8 0.081 m;
tỉ lệ khả thi của `enhanced_clearance` cũng 100% ở mọi cấu hình.

**Cấu hình được chọn (đóng băng): d_safe = 0,45 m, λ = 10.** Cao nhất là (0,45; 100) với 1,2434, nhưng (0,45; 10) kém 0,0095 m < 0,01 m
nên coi là hòa và chọn λ nhỏ hơn theo quy tắc.

Ghi chú theo số (không đổi quy tắc): ở obstacle mọi đường đã có slack > 0,45 m nên phạt bằng 0 và `enhanced_clearance` cho
đường giống hệt Enhanced. Trung bình-theo-world bị world obstacle (slack ≈ 2,68 m) chi phối về độ lớn, nhưng thứ hạng chỉ đến từ warehouse và random8.

## Đánh giá cấu hình đóng băng (seed 20–49, chạy một lần) — Step 3
Lệnh: `python3 scripts/multi_seed_study.py --worlds all --algorithms standard enhanced enhanced_clearance --seeds 20-49 --d-safe 0.45 --lam 10 --output-root runs --label O2_eval`
→ `runs/stats_20261203T162822Z_O2_eval/` (270 dòng; git `b6e165c`; seed manifest 42/43 nằm trong tập). Standard/Enhanced ở đây giống O1.
Trung vị [CI 95% bootstrap]; Wilcoxon theo cặp hai phía, `enhanced_clearance` so với Enhanced, n = 30 seed (cả hai cùng khả thi).

| world | khả thi Enh / Clr | độ dài Enhanced (m) | độ dài Clr (m) | tỉ số | Wilcoxon độ dài | slack Enhanced (m) | slack Clr (m) | Wilcoxon slack |
|---|---|---|---|---|---|---|---|---|
| warehouse | 30/30 / 30/30 | 14.585 [14.543, 14.620] | 14.545 [14.523, 14.571] | 0.997 | p=0.080 | 0.523 [0.450, 0.606] | 0.593 [0.537, 0.642] | p=0.026 |
| obstacle | 30/30 / 30/30 | 8.259 [8.199, 8.321] | 8.259 [8.199, 8.321] | 1.000 | mọi hiệu = 0 | 2.666 [2.642, 2.736] | 2.666 [2.642, 2.736] | mọi hiệu = 0 |
| random8 | 30/30 / 30/30 | 9.120 [9.013, 9.122] | 9.332 [9.326, 9.340] | 1.023 | p=1.9e-09 | 0.081 [0.081, 0.082] | 0.450 [0.450, 0.450] | p=1.9e-09 |

Slack nhỏ nhất trên 30 seed: warehouse Enhanced 0.301 → Clr 0.459 m; random8 0.061 → 0.449 m (4/30 seed random8 dưới 0,45 m một chút, ≈ 0,449);
obstacle không đổi (2.375 m).

Đối chiếu tiêu chí chấp nhận đề xuất ở spec §5 (ngưỡng để chủ dự án quyết định):
- Tỉ lệ khả thi không thấp hơn Enhanced: **đạt** ở cả 3 world (100%).
- Trung vị `min_slack_m` cao hơn có ý nghĩa: **đạt** ở random8 (0.081 → 0.450, p=1.9e-09) và warehouse (0.523 → 0.593, p=0.026);
  **không đạt ở obstacle**: đường giống hệt Enhanced trên 30/30 seed vì mọi đường Enhanced đã dư > 0,45 m (phạt luôn bằng 0).
- Độ dài tăng ≤ 10%: **đạt** (warehouse −0,3%, obstacle 0%, random8 +2,3%).

Thăm dò: thời gian lập kế hoạch tăng mạnh (trung vị warehouse 0,55 → 7,4 s; obstacle 0,105 → 1,35 s; random8 0,090 → 0,94 s)
do tính `path_clearance` cho cả bầy mỗi vòng. `turn_count` random8 tăng 1 → 3; warehouse 12 → 12,5.

Seed manifest (báo riêng): warehouse 42: Enhanced 14.490 m / slack 0.462 → Clr 14.714 m / 0.505 (dài hơn 1,5%);
obstacle 42: giống hệt (8.146 m / 2.646); random8 43: 9.018 m / 0.082 → 9.344 m / 0.450.

Nhắc lại: đây là số liệu lập kế hoạch, chưa bay. `d_safe` phải được kiểm tra lại sau O3b (Task 9 Step 3).

## Kiểm chứng trong ArduPilot SITL (Task 9 Step 2)
Nhãn: ArduPilot SITL, không phải bay thật. Kiểu bám `waypoint` (không `v` nào của `carrot` đạt, xem `O3_RESULTS.md`).

**Chọn seed (cách A, chủ dự án quyết định 2026-12-04).** Quy tắc trong kế hoạch tham chiếu `results.csv` của O1/O2, nhưng hai study đó chỉ có
kịch bản `baseline`. Vì vậy chạy thêm study lập kế hoạch cho đúng hai kịch bản (3 thuật toán, d_safe 0,45, λ 10, seed 20–49):
`python3 scripts/multi_seed_study.py --worlds random8 --scenario <S> --algorithms standard enhanced enhanced_clearance --seeds 20-49 --d-safe 0.45 --lam 10 --output-root runs --label O2_check_<S>`
→ `runs/stats_20261204T023118Z_O2_check_cylinders_avoidance`, `runs/stats_20261204T023210Z_O2_check_multi_obstacle`.

| kịch bản | khả thi standard | enhanced | enhanced_clearance | ba seed nhỏ nhất ≥ 20 cả ba khả thi |
|---|---|---|---|---|
| cylinders_avoidance | 7/30 | 29/30 | 30/30 | 26, 29, 30 |
| multi_obstacle | 26/30 | 26/30 | 30/30 | 20, 21, 22 |

(Thăm dò, lập kế hoạch: ở cylinders_avoidance trung vị `min_slack_m` Enhanced 0.208 → Clr 0.450 m trên 29 seed cùng khả thi, p=3.7e-09; độ dài 16.039 → 16.536 m.
Ở multi_obstacle slack 0.153 → 0.192 m, p=2.7e-05; độ dài 11.047 → 11.208 m, p=0.82. Xem `report.md` của hai thư mục.)

**Bay.** Lệnh (mỗi kịch bản một `--output-root` mới):
`python scripts/research_benchmark.py demo --mode ardupilot --headless --world random8 --scenario <S> --algorithms all --d-safe 0.45 --clearance-weight 10 --follow waypoint --seeds 42 <3 seed> --output-root runs/ardupilot_O2check_<UTC>_<S>`
→ `runs/ardupilot_O2check_20261204T023400Z_cylinders_avoidance`, `runs/ardupilot_O2check_20261204T024343Z_multi_obstacle` (24 chuyến; preflight PASS ở cả hai).
Đo: `docs/optimization/data/tracking_O2_check_flights.csv`; phân loại lỗi: `docs/optimization/data/O2_check_failure_classification.txt`.

**Kết quả: 24/24 chuyến FAILED**, cùng lỗi nguyên văn `RuntimeError: Measured vehicle envelope intersects obstacle AABB/bounds`, đều trong trạng thái `follow`.
Nguyên nhân theo phân loại (điểm telemetry cuối trước khi hủy): **không chuyến nào chạm vật cản phồng theo `radius`**; 20 chuyến ở sát **trần biên
lập kế hoạch z = 3,2 m** (cách < 0,01 m, đang đi lên) và 4 chuyến sát **biên ngang** (x = 9,15 m hoặc y = 7,15 m, cách < 0,02 m). 23/24 đường PSO
đã bay có 1–5 waypoint nằm **đúng ở z = 3,2 m** (hạt bị kẹp vào biên khi jitter 3,0 m), nên xe vượt biên vài mm là cổng an toàn hủy chuyến.
Cổng hoạt động đúng như thiết kế; không nới ngưỡng. Biên `[-9.15,-7.15,1.8]–[9.15,7.15,3.2]` của manifest là biên tâm xe, không phải tường.

| kịch bản | seed | thuật toán | k/c vật cản nhỏ nhất (m) | strict (≥ 0,85) | cross_track_max (m) |
|---|---|---|---|---|---|
| cylinders_avoidance | 42 | standard | 1.003 | True | 0.351 |
| cylinders_avoidance | 42 | enhanced | **0.739** | **False** | 0.508 |
| cylinders_avoidance | 42 | enhanced_clearance | 0.868 | True | 0.474 |
| cylinders_avoidance | 26 | standard | 1.038 | True | 0.423 |
| cylinders_avoidance | 26 | enhanced | 1.220 | True | 0.379 |
| cylinders_avoidance | 26 | enhanced_clearance | 0.881 | True | 0.867 |
| cylinders_avoidance | 29 | standard | 1.099 | True | 0.274 |
| cylinders_avoidance | 29 | enhanced | **0.783** | **False** | 0.868 |
| cylinders_avoidance | 29 | enhanced_clearance | 0.888 | True | 0.414 |
| cylinders_avoidance | 30 | standard | 1.201 | True | 0.450 |
| cylinders_avoidance | 30 | enhanced | 1.192 | True | 0.451 |
| cylinders_avoidance | 30 | enhanced_clearance | 1.307 | True | 0.460 |
| multi_obstacle | 42 | standard | 1.271 | True | 0.432 |
| multi_obstacle | 42 | enhanced | 1.196 | True | 0.400 |
| multi_obstacle | 42 | enhanced_clearance | 1.277 | True | 0.302 |
| multi_obstacle | 20 | standard | 1.277 | True | 0.336 |
| multi_obstacle | 20 | enhanced | 1.276 | True | 0.105 |
| multi_obstacle | 20 | enhanced_clearance | 1.276 | True | 0.229 |
| multi_obstacle | 21 | standard | 1.234 | True | 0.233 |
| multi_obstacle | 21 | enhanced | 1.272 | True | 0.373 |
| multi_obstacle | 21 | enhanced_clearance | 1.275 | True | 0.164 |
| multi_obstacle | 22 | standard | 1.277 | True | 0.226 |
| multi_obstacle | 22 | enhanced | 1.190 | True | 0.149 |
| multi_obstacle | 22 | enhanced_clearance | 1.243 | True | 0.155 |

Nêu thẳng: số đo chỉ tính **đến lúc hủy** (chuyến chưa hết đường), nên không phải kết quả trọn chuyến.
Trong phần đã bay: 2 chuyến **Enhanced** ở cylinders_avoidance vào vùng đệm 0,85 m (0.739 m, 0.783 m); **không chuyến `enhanced_clearance` nào** vào
vùng đệm (nhỏ nhất 0.868 m); Standard không chuyến nào. Lệch ngang ở cylinders_avoidance lên tới 0.87 m (Enhanced seed 29, Clr seed 26), **vượt d_safe 0,45 m**.
**O2 chưa được kiểm chứng trọn chuyến trong SITL** cho hai kịch bản này: muốn bay hết đường cần chủ dự án quyết định về biên (ví dụ đường PSO không
nằm trên biên, hoặc biên bay của worker khác biên lập kế hoạch) — việc này đổi ngưỡng/thiết kế nên không tự làm.

## Biên random8: thu hẹp biên lập kế hoạch (`--bounds-inset`, quyết định của chủ dự án 2026-12-04)

Quyết định: xử lý ở phía lập kế hoạch; **không** nới cổng `Measured vehicle envelope intersects obstacle AABB/bounds` của worker, **không** sửa
`config/research_worlds.json`. Cờ mới `--bounds-inset M` (e2e, `research_benchmark.py`, `multi_seed_study.py`; mặc định 0 = như cũ): planner,
chứng nhận và rút gọn dùng biên tâm xe thu hẹp M mét ở mọi phía; `<thuật toán>.json` ghi `bounds` (biên gốc, là biên truyền cho worker),
`planning_bounds`, `bounds_inset_m`.

### (a) Độ vượt biên đo được ở 24 chuyến hủy

Nguồn: `docs/optimization/data/O2_check_bounds_overshoot.csv` (từ `telemetry.csv` và `measured_track.jsonl` của `runs/ardupilot_O2check_20261204T023400Z_cylinders_avoidance` và
`runs/ardupilot_O2check_20261204T024343Z_multi_obstacle`). Biên so sánh = hộp của cổng worker: x, y, z trên lấy từ biên manifest
`[-9.15, -7.15, 1.8] – [9.15, 7.15, 3.2]`, z dưới = `floor_z − 0,5` (như `ardupilot_worker.py`). Giá trị có dấu: > 0 là ra ngoài, < 0 là còn trong (m).

| kịch bản | seed | thuật toán | truth (telemetry) | trục | estimator (telemetry) | measured_track | vượt biên (m) |
|---|---|---|---|---|---|---|---|
| cylinders_avoidance | 26 | enhanced | -0.0001 | z | -0.0050 | -0.0050 | 0.000 |
| cylinders_avoidance | 26 | enhanced_clearance | -0.0032 | z | -0.0150 | -0.0550 | 0.000 |
| cylinders_avoidance | 26 | standard | -0.0059 | z | -0.0050 | -0.0050 | 0.000 |
| cylinders_avoidance | 29 | enhanced | -0.0216 | x | -0.0350 | -0.0147 | 0.000 |
| cylinders_avoidance | 29 | enhanced_clearance | -0.0176 | x | -0.0147 | -0.1871 | 0.000 |
| cylinders_avoidance | 29 | standard | -0.0002 | z | -0.0050 | -0.0050 | 0.000 |
| cylinders_avoidance | 30 | enhanced | -0.0026 | z | -0.0050 | -0.0050 | 0.000 |
| cylinders_avoidance | 30 | enhanced_clearance | -0.0001 | z | -0.0150 | -0.0350 | 0.000 |
| cylinders_avoidance | 30 | standard | -0.0015 | z | -0.0050 | 0.0050 | 0.005 |
| cylinders_avoidance | 42 | enhanced | -0.0001 | z | -0.0050 | -0.0050 | 0.000 |
| cylinders_avoidance | 42 | enhanced_clearance | -0.0002 | z | -0.0050 | -0.0050 | 0.000 |
| cylinders_avoidance | 42 | standard | -0.0003 | z | -0.0050 | -0.0050 | 0.000 |
| multi_obstacle | 20 | enhanced | -0.0039 | z | -0.0050 | -0.0650 | 0.000 |
| multi_obstacle | 20 | enhanced_clearance | -0.0000 | z | -0.0050 | -0.0050 | 0.000 |
| multi_obstacle | 20 | standard | -0.0006 | z | -0.0050 | -0.0350 | 0.000 |
| multi_obstacle | 21 | enhanced | -0.0072 | z | -0.0150 | -0.1050 | 0.000 |
| multi_obstacle | 21 | enhanced_clearance | -0.0018 | z | -0.0150 | -0.0350 | 0.000 |
| multi_obstacle | 21 | standard | -0.0042 | z | -0.0350 | -0.0350 | 0.000 |
| multi_obstacle | 22 | enhanced | -0.0001 | z | -0.0150 | -0.1250 | 0.000 |
| multi_obstacle | 22 | enhanced_clearance | -0.0007 | z | -0.0150 | -0.0950 | 0.000 |
| multi_obstacle | 22 | standard | -0.0032 | y | -0.0145 | -0.0925 | 0.000 |
| multi_obstacle | 42 | enhanced | -0.0019 | z | -0.0050 | -0.0250 | 0.000 |
| multi_obstacle | 42 | enhanced_clearance | -0.0002 | z | -0.0050 | -0.0050 | 0.000 |
| multi_obstacle | 42 | standard | -0.0027 | z | -0.0050 | -0.0450 | 0.000 |

**Độ vượt biên lớn nhất đo được: 0.005 m** (`measured_track`, cylinders_avoidance seed 30 standard). Giới hạn của phép đo: worker hủy chuyến *trước*
khi ghi mẫu truth vi phạm (kiểm tra va chạm đứng trước `records.append`), nên `telemetry.csv` không chứa mẫu vượt biên; mẫu truth cuối cùng nằm
trong biên 0,0000–0,0216 m. Con số trên là cận dưới của độ vượt thật, không phải độ vượt thật.

### (c) Khai báo trước M (ghi trước mọi chuyến bay với biên thu hẹp)

Quy tắc của chủ dự án: M = max(0,25 m; độ vượt biên ở (a) làm tròn lên bội 0,05 m) = max(0,25; 0,05) = **M = 0,25 m**. Không đổi M sau khi thấy kết quả bay.

### Không làm được đúng như viết: cylinders_avoidance với M = 0,25 m

Đích của `cylinders_avoidance` là `(6, 7, 2.5)`, chỉ cách biên y trên `7.15` có 0,15 m < M. Với biên thu hẹp, đích nằm ngoài thể tích lập kế hoạch:
e2e dừng với `FAILED: ['goal'] intersects inflated obstacle or leaves planner bounds (radius=0.6, margin=0.25)` (có test
`test_bounds_inset.E2EInsetTests.test_endpoint_inside_inset_band_is_rejected`), planner gọi trực tiếp báo `Invalid bounds/endpoints`. Vì vậy bước (d)
(chọn lại seed và bay lại) **chưa chạy** cho cả hai kịch bản; dừng để chủ dự án quyết định. `multi_obstacle` (start `(2, 6, 2.5)`, goal `(-5, 0, 2.5)`)
nằm trong biên thu hẹp và chạy được.

### (d) Chọn lại seed và bay lại `multi_obstacle` với M = 0,25 m (chủ dự án chọn: chỉ `multi_obstacle`, 2026-12-04)

Study lập kế hoạch (như lần trước, thêm biên thu hẹp):
`python3 scripts/multi_seed_study.py --worlds random8 --scenario multi_obstacle --algorithms standard enhanced enhanced_clearance --seeds 20-49 --d-safe 0.45 --lam 10 --bounds-inset 0.25 --output-root runs --label O2_inset_multi_obstacle`
→ `runs/stats_20261204T085142Z_O2_inset_multi_obstacle`. Khả thi (trong biên thu hẹp): standard 27/30, enhanced 29/30, enhanced_clearance 30/30.
Quy tắc cách A (ba seed nhỏ nhất ≥ 20 mà cả ba thuật toán khả thi) → **20, 21, 22**.

Bay (ArduPilot SITL, không phải bay thật):
`python scripts/research_benchmark.py demo --mode ardupilot --headless --world random8 --scenario multi_obstacle --algorithms all --follow waypoint --d-safe 0.45 --clearance-weight 10 --bounds-inset 0.25 --seeds 42 20 21 22 --output-root runs/ardupilot_O2inset_20261204T085304Z_multi_obstacle`
Cả 12 `flight_config.json` có `bounds` = biên gốc `[-9.15, -7.15, 1.8] – [9.15, 7.15, 3.2]`; `planning_bounds` = `[-8.9, -6.9, 2.05] – [8.9, 6.9, 2.95]`.

### (e) Kết quả từng chuyến

Nguồn: `docs/optimization/data/tracking_O2_inset_flights.csv` (`scripts/tracking_metrics.py`). Cột "cũ" = chuyến cùng seed/thuật toán không thu hẹp biên
(`docs/optimization/data/tracking_O2_check_flights.csv`, tất cả FAILED ở biên). `strict` = k/c vật cản nhỏ nhất ≥ 0,85 m (bán kính + margin).

| seed | thuật toán | kết quả | lỗi | hoàn thành (s) | cross_track_max (m) | a max (m/s²) | v max (m/s) | k/c vật cản nhỏ nhất (m) | strict | cũ |
|---|---|---|---|---|---|---|---|---|---|---|
| 20 | standard | LANDED_AFTER_ROUTE | — | 12.80 | 0.401 | 3.82 | 2.33 | 0.931 | True | FAILED |
| 20 | enhanced | LANDED_AFTER_ROUTE | — | 12.90 | 0.334 | 3.71 | 2.46 | 0.895 | True | FAILED |
| 20 | enhanced_clearance | LANDED_AFTER_ROUTE | — | 14.62 | 0.193 | 3.90 | 2.56 | 0.981 | True | FAILED |
| 21 | standard | LANDED_AFTER_ROUTE | — | 14.11 | 0.256 | 4.03 | 2.67 | 1.040 | True | FAILED |
| 21 | enhanced | LANDED_AFTER_ROUTE | — | 13.00 | 0.345 | 4.06 | 2.68 | 1.039 | True | FAILED |
| 21 | enhanced_clearance | LANDED_AFTER_ROUTE | — | 13.89 | 0.446 | 3.78 | 2.34 | 1.040 | True | FAILED |
| 22 | standard | LANDED_AFTER_ROUTE | — | 15.81 | 0.331 | 3.97 | 2.85 | 0.781 | False | FAILED |
| 22 | enhanced | LANDED_AFTER_ROUTE | — | 12.99 | 0.434 | 4.08 | 2.58 | 0.971 | True | FAILED |
| 22 | enhanced_clearance | LANDED_AFTER_ROUTE | — | 16.10 | 0.426 | 3.87 | 2.87 | 0.843 | False | FAILED |
| 42 | standard | LANDED_AFTER_ROUTE | — | 14.26 | 0.403 | 4.09 | 2.30 | 1.017 | True | FAILED |
| 42 | enhanced | LANDED_AFTER_ROUTE | — | 12.50 | 0.229 | 3.75 | 2.25 | 0.989 | True | FAILED |
| 42 | enhanced_clearance | LANDED_AFTER_ROUTE | — | 12.90 | 0.232 | 3.99 | 2.67 | 1.040 | True | FAILED |

**12/12 chuyến LANDED_AFTER_ROUTE, không chuyến nào bị hủy vì biên.** Hai chuyến seed 22 vào vùng đệm 0,85 m dù hoàn thành: standard
**0.781 m** và `enhanced_clearance` **0.843 m** (`strict = False`). Cổng worker kiểm tra truth với bán kính 0,6 m không margin, nên hai chuyến này
không bị hủy; đây là vi phạm vùng đệm kế hoạch, không phải va chạm. Lệch ngang lớn nhất 0.446 m (`enhanced_clearance` seed 21), dưới `d_safe` 0,45 m
ở tất cả chuyến của kịch bản này. Chỉ 4 seed × 3 thuật toán, mỗi cặp bay một lần: không đủ để kết luận thống kê giữa các thuật toán.
`cylinders_avoidance` không bay lại (đích cách biên 0,15 m < M, xem trên).
