# Project notes for agents

## Build, test, and run

```bash
cmake -S . -B build -DMFE_BUILD_EXAMPLES=ON -DMFE_BUILD_TESTS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Graphical FR3 example:

```bash
./build/fr3_gravcomp
```

Display-free checks:

```bash
./build/fr3_gravcomp --smoke 3
./build/fr3_gravcomp --render-smoke /tmp/fr3-force.ppm
```

## Architecture

- `mujoco_force_exertion` is the robot-agnostic reusable library:
  camera-projection mouse mapping, geometry picking, Drag/Push/Kick/Hold/Twist
  interaction state machine, stored-force recall (world-absolute or
  surface-relative reference frames), runtime mass-sphere attachment, and
  force/moment visualization.
- `pinocchio_gravity` is the robot-agnostic Pinocchio gravity-compensation
  wrapper; interaction-only consumers do not need to link it.
- `fr3_pinocchio` is example-specific Pinocchio support for the Franka FR3.
- `examples/fr3_gravcomp.cpp` owns only the GLFW/ImGui viewer adapter and the
  FR3 gravity-compensation loop. It has both a detailed control panel and a
  compact click-through in-viewport HUD (toggle with H) showing mode, phase,
  applied/preview state, force magnitude/vector, moment, body, and command.
- Mouse x/y is perspective-unprojected onto the camera plane at the picked
  depth; the mouse wheel during capture adds the third coordinate along the
  camera-forward axis. Framebuffer/window scaling is handled for high-DPI.
- Mode semantics: Drag = transient damped spring target, Push = sustained
  stroke-proportional force, Kick = release-triggered finite half-sine impulse,
  Hold = configurable latch of either the final sustained force vector (default)
  or the final damped spring target, Twist = tangential turning force from a
  virtual twist angle about a cylinder axis. Push/Twist expose programmatic
  travel clamps (pushMaxDistance/twistMaxAngle) and distance/angle-variable
  force-law callbacks. Mass spheres recompose body inertia exactly (including
  principal-frame re-diagonalization) and refresh via mj_setConst; removal
  restores the original model bit-for-bit.

## Dependencies

Pinocchio is expected at `/opt/openrobots` by default and can be overridden
with `-DPINOCCHIO_ROOT=...` or standard `CMAKE_PREFIX_PATH`/`pinocchio_DIR`
settings. If no installation is found, `MFE_FETCH_PINOCCHIO=ON` (default)
fetches a minimal source build of Pinocchio 4.1.0; this fallback intentionally
disables parsers, collision, Python, examples, tests, and template
instantiation because the project only needs scalar rigid-body dynamics. The
fallback requires Ubuntu packages `libboost-filesystem-dev` and
`libboost-serialization-dev`. Use `-DMFE_FORCE_FETCH_PINOCCHIO=ON` to test the
fallback even on machines with Pinocchio installed.

MuJoCo, GLFW, ImGui, and Eigen are fetched or found by CMake. The FR3 meshes
are the compact collision STLs from MuJoCo Menagerie; their Apache-2.0 license
is in `assets/franka_fr3/LICENSE`.
