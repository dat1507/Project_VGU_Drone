# World 3: Random 8 Obstacles

Active file: `random_8_obstacles.sdf`; full-precision geometry and generation
parameters: `random_8_obstacles.json`. Four boxes and four cylinders, 20 × 16 m
ground, declared analysis height 8 m (no physical ceiling). Seed 20261026,
height range 3.6–6.5 m, AABB separation 0.8 m. No reserved flight corridor,
Fuel assets, dynamic obstacles, or embedded aircraft. Collision and visual
shapes/poses match. Planner uses conservative world AABBs inflated by 0.85 m.

From the project root:

```bash
python scripts/generate_dense_random_world.py --layout avoidance8 --seed 20261026 --obstacles 8 --dimensions 20 16 8 --height-range 3.6 6.5 --min-separation .8 --output worlds/research/random_8_obstacles.sdf
```

Same configuration reproduces identical bytes. Different configuration cannot
overwrite existing SDF/sidecar; use a new output. Changing seed requires new
resource, geometry, reachability, planning and flight validation.

See [tested A/B and GUI/PX4 commands](../../THREE_WORLD_SIMULATION_GUIDE_VI.md)
and [validation](../../RANDOM8_AVOIDANCE_VALIDATION_REPORT.md).

## Historical Dense 90

`dense_random_world.sdf/json` and
`../../config/research_worlds_dense90_legacy.json` are retained historical
fixtures, superseded because the crowded layout obscured the avoidance demo.
They are excluded from the active three-world manifest. Exact reproduction:

```bash
python scripts/generate_dense_random_world.py --layout dense --seed 20261026 --obstacles 90 --dimensions 24 20 8 --height-range .7 6.8 --min-separation .15 --output worlds/research/dense_random_world.sdf
```

The legacy dense generator deliberately reserved a baseline calibration strip;
that historical feature is absent from the new eight-obstacle layout.
