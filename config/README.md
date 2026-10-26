# Active and historical experiments

`research_worlds.json` is the active three-world manifest: Warehouse, Obstacle,
Random 8 Obstacles. Its relative SDF paths, fair per-scenario budgets, safety
parameters, initial camera and evidence paths drive `scripts/research_benchmark.py`.
`random8_demo.json` stores the accepted geometry-first selection and measurements;
`research_scenarios.csv` records per-algorithm planning/execution classifications.
All coordinates use Gazebo ENU metres. A successful planning row is not a
PX4 validation unless the execution evidence explicitly records a real flight.

`three_world_evidence_root.txt` and `random8_evidence_root.txt` point to the
current run collection. Evidence itself is retained locally under ignored runs/.

Historical only: `legacy_external_suite.json` preserves the original external
Obstacle/Sparse scenarios; `research_worlds_dense90_legacy.json` preserves the
previous dense benchmark; `dense90_evidence_root_legacy.txt` points to its old
runs. These archives are not active manifest inputs. Do not infer new-world
flight success from old results or overwrite historical runs.

Reproduction and current status: [Vietnamese guide](../THREE_WORLD_SIMULATION_GUIDE_VI.md)
and [validation report](../RANDOM8_AVOIDANCE_VALIDATION_REPORT.md).
