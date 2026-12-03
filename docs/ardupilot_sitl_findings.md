# ArduPilot SITL findings (MAVLink flight layer)

Plan: `docs/superpowers/plans/2026-12-03-mavlink-flight-layer.md`. Every value below is a measured value; nothing is assumed.

## Baseline tests (2026-12-03, before MAVLink work)
- Branch `feature/mavlink-flight-layer` cut from `feature/pso-gazebo-end-to-end` @ `7f97ea4`.
- Command: `python3 -m unittest discover -s pso_flight_demo/tests`
- Result: `Ran 462 tests ... OK (skipped=1)` — 461 passed, 0 failures, 0 errors, 1 skipped.
- This is the comparison baseline for Task 7.

## Planner regression fixtures
- Generated with `python scripts/research_benchmark.py plan --world <id> --scenario baseline --seeds <42|42|43>` (`.venv` + `PYTHONPATH=/usr/lib/python3/dist-packages`), output roots `runs/plan_regression_<id>_20261203_154545`.
- Fixtures: `tests/fixtures/planner_regression/{warehouse,obstacle,random8}.json`; test `pso_flight_demo/tests/test_planner_regression.py` passes under `/usr/bin/python3` (same hashes).
- Note: `.venv/bin/python` without that `PYTHONPATH` cannot import `sdformat14`, so the regression test must run with `python3` or the venv plus the `PYTHONPATH` above.

## pymavlink
- `python3 -c "import pymavlink"` works: version 2.4.50 from `~/.local/lib/python3.12/site-packages` (ArduPilot prereqs). Not installed in `.venv`.
