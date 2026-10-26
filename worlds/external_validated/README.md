# Reviewed external environment copies

Environment-only copies of the external obstacle_world.sdf and sparse_world.sdf;
the originals remain intact. No source static obstacle was removed, resized,
rotated or relocated. Reviewed execution-vehicle includes were removed so the
application can spawn one installed PX4 X500 at user A.

Obstacle's native Sun and 100x100 Ground Plane, including friction, are copied
unchanged from the installed OpenRobotics Fuel cache Sun/3 and Ground Plane/5.
Their model.config credits Nate Koenig. No Fuel download is needed to load the
validated environments.

repair_manifest.json records source/cache SHA256, static-model hashes and every
correction. scenarios.json stores four main validated parameter sets and a
retained low-altitude research failure; the latter is not a safe flight.

See [validation](../../EXTERNAL_SDF_VALIDATION_REPORT.md) and
[Vietnamese commands](../../EXTERNAL_SDF_SIMULATION_GUIDE_VI.md).
SITL still requires installed PX4 assets and a passing doctor --px4.
