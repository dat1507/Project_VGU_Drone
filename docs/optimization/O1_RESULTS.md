# O1: thống kê nhiều seed (Standard vs Enhanced)

Nhãn: SITL/planner trực tiếp, không phải bay thật. Mọi số dưới đây lấy từ file kết quả có đường dẫn.

## Mốc kiểm thử
Nhánh `feature/pso-optimization` tách từ `feature/mavlink-flight-layer@cae91e9` (2026-12-03).
Lệnh: `python3 -m unittest discover -s pso_flight_demo/tests` (python3 = `/home/phuocdat/venv-ardupilot/bin/python3`, Python 3.12.3).

- Lần chạy 1: `Ran 512 tests` → `FAILED (failures=1, skipped=1)`. Ca thất bại:
  `test_px4_runtime.OwnershipTests.test_saved_identity_cannot_match_reused_pid_or_another_partition`
  (`AssertionError: False is not true` ở `matches(entry, part)`), không liên quan planner.
- Lần chạy 2 (ngay sau, không đổi mã, `-v`): `OK (skipped=1)`. Ca trên đạt → **không ổn định** (flaky) ở mốc.
- Ca bỏ qua: `test_end_to_end.RealGazeboTests.test_two_pso_routes_and_colliding_replay_measured`
  (`Set PSO_GAZEBO_TEST=1 for real Gazebo integration`).
- Mốc so sánh cho các task sau: 512 ca, 511 đạt + 1 bỏ qua; ca `OwnershipTests` ở trên có thể thất bại ngẫu nhiên.

## Đo thời gian (Step 1)
Lệnh: `python3 scripts/multi_seed_study.py --worlds all --algorithms standard enhanced --seeds 0-2 --output-root runs --label O1_probe`
→ `runs/stats_20261203T154840Z_O1_probe/` (18 dòng, tổng 5,2 s wall). Thời gian một lần lập kế hoạch (`planning_time_s`):
warehouse ≈ 0,51–0,52 s; obstacle ≈ 0,10 s; random8 ≈ 0,09 s (random8 dùng 3 waypoint nội theo manifest).
Ước tính cho 3 world × 50 seed × 2 thuật toán: 100 × (0,52 + 0,10 + 0,09) ≈ 71 s.
Thực tế lần chạy đầy đủ: 72,5 s wall.

## Kết quả O1 (Step 2–3)
Lệnh: `python3 scripts/multi_seed_study.py --worlds all --algorithms standard enhanced --seeds 0-49 --output-root runs --label O1`
→ `runs/stats_20261203T154850Z_O1/` (`results.csv` 300 dòng, `report.md`, `config.json`; git `e396b82`,
ngân sách manifest, `non_manifest_budget: false`). Kịch bản `baseline` của `config/research_worlds.json`.
Kiểm tra chéo: seed 42 warehouse cho độ dài giống hệt `research_benchmark.py plan` (15.213087462688282 / 14.489620624943406).

### Chỉ số chính, seed 20–49 (kết luận; n = 30 mỗi world)
Trung vị [CI 95% bootstrap]; Wilcoxon theo cặp hai phía trên seed cả hai cùng khả thi.

| world | tỉ lệ khả thi standard | tỉ lệ khả thi enhanced | độ dài standard (m) | độ dài enhanced (m) | Wilcoxon độ dài |
|---|---|---|---|---|---|
| warehouse | 30/30 | 30/30 | 14.961 [14.893, 15.027] | 14.585 [14.543, 14.620] | W=0, p=1.86e-09 |
| obstacle | 30/30 | 30/30 | 9.053 [8.971, 9.123] | 8.259 [8.199, 8.321] | W=0, p=1.86e-09 |
| random8 | 30/30 | 30/30 | 9.125 [9.123, 9.129] | 9.120 [9.013, 9.122] | W=51, p=6.29e-05 |

Nêu thẳng theo số liệu:
- (a) Tỉ lệ khả thi: **không phân biệt được** — cả hai thuật toán 100% ở cả 3 world (seed 0–49 cũng 100%).
- (b) Độ dài: **Enhanced ngắn hơn Standard** ở cả 3 world trên seed 20–49. Ở warehouse và obstacle chênh lệch rõ
  (CI không chồng nhau; Enhanced ngắn hơn trên cả 30/30 cặp, W=0). Ở random8 chênh lệch trung vị rất nhỏ (9.125 vs 9.120 m, ≈0,005 m)
  dù p nhỏ; hai CI sát nhau (9.122 vs 9.123 m) và CI của Enhanced rộng [9.013, 9.122]. Trên seed 0–19 (tinh chỉnh) random8 không có ý nghĩa (p=0.26).

### Thăm dò: `min_slack_m` thực của hai bản cũ (cơ sở chọn `d_safe`)
`min_slack_m` = khoảng cách nhỏ nhất (lấy mẫu 32/đoạn) tới AABB thật − 0,85 m. Seed 20–49, trung vị [CI 95%], và min/max:

| world | standard | enhanced | min–max standard | min–max enhanced | Wilcoxon |
|---|---|---|---|---|---|
| warehouse | 0.449 [0.406, 0.483] | 0.523 [0.450, 0.606] | 0.252–0.681 | 0.301–0.832 | p=0.0010 |
| obstacle | 2.614 [2.529, 2.703] | 2.666 [2.642, 2.736] | 2.204–2.858 | 2.375–3.003 | p=0.0054 |
| random8 | 0.087 [0.082, 0.091] | 0.081 [0.081, 0.082] | 0.065–0.122 | 0.061–0.087 | p=0.0035 |

Seed 0–49 (cả 50): min warehouse 0.225 (standard) / 0.301 (enhanced); random8 0.065 / 0.061.
Như vậy ở **random8**, mọi đường của cả hai bản cũ chỉ dư 0,06–0,13 m ngoài vùng phồng 0,85 m — nhỏ hơn độ lệch ngang
0,13–0,27 m đo ở SITL (xem `O3_RESULTS.md`). Ở warehouse độ dư nhỏ nhất 0,23–0,30 m; obstacle > 2 m.

Các chỉ số thăm dò khác (seed 20–49, trung vị): `turn_count` warehouse 14 vs 12, obstacle 15 vs 14, random8 2 vs 1 (standard vs enhanced);
`total_turn_deg` Enhanced thấp hơn rõ ở warehouse (331 vs 152) và obstacle (630 vs 263); `convergence_iteration` Enhanced ≈ 199–200
(lịch quán tính giảm dần nên gbest còn cải thiện tới cuối), Standard 155–196; thời gian lập kế hoạch như nhau. Xem `report.md` để có CI.

### Seed manifest (báo riêng): vị trí trong phân phối 50 seed
Thứ hạng = số seed (trong 50) có giá trị ≤ giá trị của seed manifest.

| world (seed) | thuật toán | length_m | hạng độ dài | min_slack_m | hạng slack |
|---|---|---|---|---|---|
| warehouse (42) | standard | 15.213 | 49/50 (gần dài nhất) | 0.363 | 9/50 (thấp) |
| warehouse (42) | enhanced | 14.490 | 4/50 (gần ngắn nhất) | 0.462 | 16/50 |
| obstacle (42) | standard | 8.987 | 17/50 | 2.700 | 35/50 |
| obstacle (42) | enhanced | 8.146 | 7/50 | 2.646 | 19/50 |
| random8 (43) | standard | 9.132 | 41/50 | 0.089 | 32/50 |
| random8 (43) | enhanced | 9.018 | 23/50 | 0.082 | 32/50 |

Ở warehouse, seed manifest 42 thuận lợi cho Enhanced (hạng 4/50) và bất lợi cho Standard (49/50), nên chênh lệch một seed cũ
(15.213 vs 14.490 m) lớn hơn chênh lệch trung vị nhiều seed (14.961 vs 14.585 m).
