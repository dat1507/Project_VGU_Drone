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
