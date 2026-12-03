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
