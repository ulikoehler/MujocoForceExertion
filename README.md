# MujocoForceExertion

A reusable, viewer-independent C++ toolkit for **mouse-actuated force exertion**
in [MuJoCo](https://github.com/google-deepmind/mujoco) 4.x, with a graphical
Franka FR3 gravity-compensation example built on GLFW, ImGui, and
[Pinocchio](https://github.com/stack-of-tasks/pinocchio).

You can click any visible surface point of any robot body and:

- **Drag** it around with a virtual spring,
- **Push** it with a sustained, mouse-proportional force,
- **Kick** it with a finite impulse,
- **Hold** a latched force or position target,
- **Twist** cylindrical surfaces as if gripping and turning them by hand,
- **store & recall** point-and-force vectors in world *or* surface-relative
  reference frames,
- **glue virtual mass spheres** onto the robot (and remove them again),
- and **see everything** as rendered force/moment vectors, twist axes, stored
  force arrows, mass spheres, plus a compact in-viewport HUD.

All of this works at **arbitrary material points** of arbitrary bodies, using
the exact point Jacobians (`mj_applyFT`), so the induced moments about the
body centers of mass are physically correct.

---

## Contents

- [Building](#building)
- [Running the example](#running-the-example)
- [The mouse-to-force mapping](#the-mouse-to-force-mapping)
- [Force exertion modes](#force-exertion-modes)
  - [Drag](#1-drag--virtual-spring-pull)
  - [Push](#2-push--sustained-stroke-proportional-force)
  - [Kick](#3-kick--finite-half-sine-impulse)
  - [Hold](#4-hold--latched-force-or-position-target)
  - [Twist](#5-twist--gripping-and-turning-cylindrical-surfaces)
- [Distance/angle limits and variable force laws](#distanceangle-limits-and-variable-force-laws)
- [Stored forces: recall in world or surface-relative frames](#stored-forces-recall-in-world-or-surface-relative-frames)
- [Mass spheres: gluing payloads onto the robot](#mass-spheres-gluing-payloads-onto-the-robot)
- [Visualization and HUD](#visualization-and-hud)
- [Programmatic usage](#programmatic-usage)
- [Keyboard/mouse reference](#keyboardmouse-reference)
- [Repository layout](#repository-layout)
- [Testing](#testing)
- [Physical correctness notes](#physical-correctness-notes)
- [Limitations](#limitations)

---

## Building

Requirements: CMake ≥ 3.22, a C++20 compiler, OpenGL, and — only if the
Pinocchio source fallback is used — `libboost-filesystem-dev` and
`libboost-serialization-dev`.

```bash
cmake -S . -B build
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

CMake resolves dependencies as follows:

- **MuJoCo**: requires the **4.x** C API (enforced by parsing
  `mjVERSION_HEADER` from the headers). A compatible system installation is
  preferred; otherwise a pinned prebuilt MuJoCo 4.0.1 is fetched
  automatically. An incompatible system MuJoCo (e.g. 3.x) is ignored with a
  status message.
- **Pinocchio**: prefers an installed package (`/opt/openrobots` by default;
  override with `-DPINOCCHIO_ROOT=...`, `CMAKE_PREFIX_PATH` or
  `pinocchio_DIR`). If none is found, a minimal, hash-pinned Pinocchio 4.1.0
  source build is fetched (`-DMFE_FETCH_PINOCCHIO=OFF` disables this,
  `-DMFE_FORCE_FETCH_PINOCCHIO=ON` forces it).
- **GLFW, ImGui, Eigen**: fetched or found automatically.

## Running the example

```bash
./build/fr3_gravcomp
```

A Franka FR3 arm floats in gravity-compensation mode: the Pinocchio-computed
generalized gravity torque is fed back as motor command, so the arm weightlessly
keeps its pose until you perturb it. This makes force exertion easy to study:
every motion you see is caused by *your* interaction (or by attached payloads
the compensator does not know about).

Display-free smoke checks:

```bash
./build/fr3_gravcomp --smoke 3                      # gravity-comp drift test
./build/fr3_gravcomp --render-smoke /tmp/fr3.ppm    # EGL offscreen render test
```

---

## The mouse-to-force mapping

All modes share the same 2D→3D mapping, which is the heart of the library:

1. **Picking.** `mjv_select` raycasts the exact surface point under the cursor
   (visual meshes only — decorative force arrows are temporarily excluded, so
   you can never "click an arrow"). The point is stored in the *body frame* as
   a material point: it moves with the body.
2. **Screen plane.** Mouse x/y motion is perspective-correctly unprojected
   onto the plane parallel to the screen at the depth of the picked point
   (`CameraProjection`). High-DPI framebuffer scaling is handled.
3. **Depth axis.** While captured, the **mouse wheel** moves the commanded
   point along the camera-forward axis, supplying the third force coordinate.
   The wheel step scales with camera distance.
4. **Consequence:** the camera orientation determines the orientation of your
   force-control plane. Orbit the camera *before* picking to choose which
   plane you exert force in — e.g. top view for horizontal XY forces.

The resulting 3D command displacement `u` (stroke) is what every mode maps to
a force or torque in its own way.

---

## Force exertion modes

### 1. Drag — virtual spring pull

> *A damped spring connects the picked material point to your mouse target,
> but only while you hold the button.*

```
F = k_drag · (target − x_point) − c_drag · v_point
```

- `target = grab point + u` follows your mouse in 3D.
- Force is capped by `maxForce` like in all modes.
- Release: the spring detaches instantly; nothing is latched.
- Use it to *move* the robot: pulling the wrist of a gravity-compensated arm
  reconfigures the whole arm through the spring coupling.
- Parameters: `dragStiffness` (N/m), `dragDamping` (N/(m/s)).

Drag is the only mode besides *position-target Hold* that is robust to large
displacements, because the spring force grows with distance rather than being
injected unconditionally.

### 2. Push — sustained stroke-proportional force

> *The stroke vector itself is the force, scaled by a gain — as long as you
> hold the button.*

```
F = pushGain · u          (optionally clamped/scaled, see below)
```

- Zero stroke → zero force. Push is a pure feedforward force: it does not
  depend on where the point actually is, so it keeps pushing even as the robot
  moves away (unlike Drag).
- Release: force stops immediately.
- Use it for applying controlled sustained disturbances, e.g. testing torque
  limits or controller robustness.
- Parameter: `pushGain` (N per metre of stroke), plus optional
  `pushMaxDistance` clamp and `pushDistanceScale` force law (see
  [below](#distanceangle-limits-and-variable-force-laws)).

### 3. Kick — finite half-sine impulse

> *Aim without touching; release fires one finite impulse.*

- While dragging you see a **preview** arrow of the peak force (dimmed — no
  force is applied to the robot while aiming).
- On release, a half-sine force pulse injects the impulse
  `J = kickImpulseGain · u` over `kickDuration` seconds:

```
F(t) = F_peak · sin(π t / T),   F_peak = |J| · π / (2T)   in the direction of J
```

  so that `∫₀ᵀ F dt = J` exactly. The half-sine shape avoids the infinite
  acceleration spikes of a Dirac impulse while remaining analytically exact.
- Use it for impact-like excitation: vibrations, transient response, impact
  robustness.
- Parameters: `kickImpulseGain` (N·s per metre), `kickDuration` (s).
- A zero-length stroke cancels instead of kicking.

### 4. Hold — latched force or position target

> *Like a Push or Drag, except releasing the button **latches** the final
> command — the force/target persists until you cancel it (C/Esc).*

Two behaviors (`holdBehavior`):

- **`LatchedForce`** (default): while held, behaves like Push with
  `holdForceGain`; on release the *final force vector is frozen* and applied
  indefinitely. Clicking without dragging latches zero force.
- **`PositionTarget`**: while held, behaves like Drag with
  `holdStiffness`/`holdDamping`; on release the *final spring target position
  is frozen* — the point is held in space by the virtual spring, world-fixed.

Use it for pinning a link in space, applying constant process forces, or
simulating a sustained load without keeping the mouse held.

### 5. Twist — gripping and turning cylindrical surfaces

> *Virtually grip a cylindrical surface and turn it, like twisting a valve or
> a door handle.*

The kinematics:

1. At grab time, the **cylinder axis** is estimated as the z axis of the
   picked geom's frame in body coordinates (correct for MuJoCo cylinders and
   capsules; a sensible approximation for roughly cylindrical meshes).
   Programmatic users can instead override the axis explicitly in the body
   frame (`twistAxisOverrideEnabled` + `twistAxisLocalOverride`).
2. The axis and reference point are **body-fixed**, so they rotate with the
   body.
3. The tangential component of your mouse stroke — tangential meaning
   perpendicular to both the axis and the radial lever arm — is converted into
   a **virtual twist angle** `θ = u_tangent / r`, where `r` is the surface
   radius at the gripped point.
4. A **tangential force** `F = twistGain · θ` is applied at the surface point,
   producing the torque `τ = r × F` about the cylinder axis — exactly what
   your hand would do.

```
stroke ──project──▶ u_tangent ──/ r──▶ θ ──× twistGain──▶ F_tangent at point
```

- Because `mj_applyFT` embeds the lever arm in the point Jacobian, the torque
  about the body arises automatically and correctly.
- Release: the grip detaches; nothing is latched.
- The violet axis line and the lever-arm connector are rendered so you can see
  which axis you are turning about, and the HUD shows the live twist angle and
  radius.
- Parameters: `twistGain` (N/rad), optional `twistMaxAngle` clamp and
  `twistAngleScale` force law (see below).

---

## Distance/angle limits and variable force laws

The programmatic interface exposes saturation limits and arbitrary nonlinear
force laws for Push and Twist:

```cpp
ForceInteractor interactor;

// Push saturation: force stops growing beyond 10 cm of stroke.
interactor.settings.pushMaxDistance = 0.10;          // metres (default: inf)

// Arbitrary distance-variable force law: scale factor as a function of the
// clamped stroke length in metres. Example — stiffening push:
interactor.settings.pushDistanceScale = [](double s) {
    return 1.0 + 4.0 * s;     // force per unit stroke grows with distance
};

// Twist saturation: the turning angle is clamped to ±90°.
interactor.settings.twistMaxAngle = M_PI / 2.0;      // radians (default: inf)

// Angle-variable twist law, e.g. a slipping grip that fades past 30°:
interactor.settings.twistAngleScale = [](double theta) {
    const double slip = 0.5;
    return std::abs(theta) < slip ? 1.0 : 0.3;
};
```

The scale callbacks receive the **clamped** value (metres for Push, signed
radians for Twist) and multiply the final force before the global `maxForce`
cap. In the GUI, the limits are exposed as checkboxes with sliders; the
formula callbacks are a programmatic-only feature.

---

## Stored forces: recall in world or surface-relative frames

`ForceRecall` stores **point-and-force-vector definitions** and recalls them
later — any number of them, simultaneously. Each entry binds:

- a **body-fixed application point** (always follows the body), and
- a **force vector** in one of two reference frames:

| Frame | Meaning |
|---|---|
| `WorldAbsolute` | The force direction is fixed in world space, regardless of how the body moves or rotates — like a gravity-like or externally imposed load. |
| `SurfaceRelative` | At store time the force is decomposed in the local **surface frame** (outward normal + two orthogonal tangents) at the force point. That frame is anchored to the body, so on recall the force direction **rotates with the surface** — like a real contact interaction, e.g. friction or a pulling hand that moves with the surface. |

```cpp
ForceRecall recall;

// Store 15 N at a body-fixed point, relative to the surface orientation:
int id = recall.store(model, data, body, geom, localPoint,
                      Eigen::Vector3d(15.0, 0.0, 0.0),
                      ForceReferenceFrame::SurfaceRelative);
recall.setActive(id, true);

// Every simulation step, after the interactive wrench has been applied:
for (const InteractionWrench& w : recall.computeWrenches(model, data))
    accumulateWrenchInMuJoCo(model, data, w);
```

In the GUI: press **B** (or the panel button) while a force interaction is
visible to *capture the live force vector* as a stored force in the reference
frame selected in the panel. Entries can be toggled active/inactive
(individually — active ones are bright yellow, inactive ones ghosted) and
deleted. `entry.scale` can rescale a stored force programmatically.

Note: surface normals for arbitrary mesh points are not exposed by MuJoCo, so
the normal is estimated as the direction from the geom centre to the point —
exact for spheres, radially exact on cylinder/capsule barrels, and a smooth
approximation on convex meshes (see [Limitations](#limitations)).

---

## Mass spheres: gluing payloads onto the robot

`MassAttachmentManager` virtually **glues solid spheres** onto arbitrary
surface points at runtime — and removes them later, exactly restoring the
original model:

```cpp
MassAttachmentManager masses;
int id = masses.attach(model, data, body,
                       localPoint,        // glue point, body frame
                       normalLocal,       // offset sphere outward by its radius
                       0.5 /* kg */, 0.03 /* m */);
// ...simulate...
masses.remove(model, data, id);          // or masses.clear(model, data);
```

- When a surface normal is supplied, the sphere centre is offset outward by
  its radius so the sphere visually *touches* the surface; without a normal it
  is centred on the point.
- The sphere is rendered as a dark-red ball with a bright centre marker.
- In the GUI: set mass/radius, arm with **M** or the checkbox, then click a
  robot surface. Removal is per-sphere in the panel list (or *remove all*);
  `R` (reset) also removes all spheres.

**This is not a visual trick or an external force hack.** Attaching recomputes
the exact rigid-body inertial properties of the body:

```
m₁ = m₀ + mₛ
c₁ = (mₛ / m₁) · p                                 (new COM, inertia frame)
I₁ = I₀ + m₀·S(c₁) + mₛ·(2/5 r² E + S(p − c₁))     S(d) = |d|²E − ddᵀ
```

Because the off-centre point mass generally introduces **off-diagonal**
inertia terms, the composed tensor is re-diagonalized and the body's principal
frame (`body_iquat`) is rotated accordingly — MuJoCo requires diagonal inertia
in the principal frame. `body_mass`, `body_ipos`, `body_iquat` and
`body_inertia` are written back and `mj_setConst` refreshes all derived
quantities (subtree masses, composite rigid-body layout, …). The original
values are memorized per body, so removal — even of multiple stacked spheres —
restores the model bit-for-bit.

Consequences:

- gravity, inertia, and Coriolis effects act on the payload exactly as if it
  were part of the link;
- the Pinocchio gravity compensator in the example is built from the
  *original* model and does **not** know about the added mass — so attaching
  a sphere makes the arm sag/rotate under the payload. This is deliberate:
  it turns the example into a payload-robustness testbed.

## Visualization and HUD

Every force-bearing quantity is rendered in the MuJoCo scene as decorative
geometry (`mjCAT_DECOR`, appended after `mjv_updateScene`):

- **mode-colored force arrow** at the attach point (scaled `meterPerNewton`,
  dimmed when preview-only), plus optional translucent **X/Y/Z component
  arrows**;
- **induced moment** about the body CoM as a magenta double arrow at the CoM;
- **command line** (grab point → commanded end) and **target marker** with a
  spring connector for spring modes;
- **twist axis** (violet) and lever-arm connector in Twist mode;
- **stored forces** as yellow arrows (bright when active, ghosted when not);
- **mass spheres** as dark-red shadow-casting balls.

The click-through **HUD** (top-right, toggle **H**) shows the mode
(color-coded), phase, applied/preview state, a force bar relative to
`maxForce`, the full force vector, induced moment, body name, command/depth
magnitudes, twist angle and radius while twisting, and counts of active/total
stored forces and attached masses.

---

## Programmatic usage

The library is viewer-independent: `ForceInteractor` never sees GLFW or ImGui.
A viewer adapter supplies world-space plane points; the interactor owns mode
semantics and wrench generation.

```cpp
#include <mujoco_force_exertion/force_interactor.hpp>
#include <mujoco_force_exertion/force_recall.hpp>
#include <mujoco_force_exertion/mass_attachment.hpp>

using namespace mujoco_force_exertion;

ForceInteractor interactor;
interactor.setMode(InteractionMode::Twist);
interactor.settings.maxForce = 120.0;

// 1. Pick: use pickBodyAtWindow() with a CameraProjection in your viewer,
//    or construct PickResult programmatically.
PickResult pick = pickBodyAtWindow(model, data, option, scene, projection, x, y);

// 2. Begin / update / end the capture:
interactor.begin(pick, planePoint, cameraForward, data.time);
interactor.updatePointerOnPlane(worldPointOnCameraPlane);   // per mouse move
interactor.adjustDepth(wheelSteps);                          // per wheel tick
interactor.end(data.time);        // on release (or interactor.cancel())

// 3. Every simulation step: clears xfrc/qfrc channels, computes the mode
//    force and accumulates J(p)ᵀF into qfrc_applied through mj_applyFT.
interactor.applyToMuJoCo(model, data, data.time, model.opt.timestep);
mj_step(&model, &data);
```

`InteractionSnapshot` (via `interactor.snapshot()`) exports everything needed
for rendering or logging: attach point in world and body frame, force/moment
vectors, command displacement, twist axis/angle/radius, phase, mode.

If you manage several force sources, use `computeWrench` plus the non-clearing
`accumulateWrenchInMuJoCo` helper to compose them additively — this is how the
example combines the interactive capture with recalled forces.

## Keyboard/mouse reference

| Input | Action |
|---|---|
| `1` `2` `3` `4` `5` | Drag / Push / Kick / Hold / Twist mode |
| left-click robot + drag | exert force (mode-dependent) |
| mouse wheel *while captured* | depth component along camera forward |
| `B` | store the live force as a recallable force |
| `M` | arm mass-sphere attach (next click glues it on) |
| `C` / `Esc` | cancel interaction/latch |
| `Space` | run/pause |
| `R` | reset (also removes all mass spheres) |
| `F` | toggle force vectors |
| `H` | toggle compact HUD |
| `Alt`+left drag or empty-space drag | orbit camera |
| right drag | pan (`Shift` = horizontal) |
| middle drag / wheel | zoom |

## Repository layout

```
include/mujoco_force_exertion/
    camera_projection.hpp      perspective-correct mouse↔world mapping + picking
    force_interactor.hpp       Drag/Push/Kick/Hold/Twist state machine
    force_recall.hpp           stored point forces, world/surface-relative recall
    mass_attachment.hpp        runtime mass-sphere gluing with inertia recomposition
    force_visualizer.hpp       decorative mjvGeom generation for all of the above
    surface_utils.hpp          surface-normal estimation, frame conversions
    pinocchio_gravity_compensator.hpp / fr3_pinocchio.hpp
src/                           implementations of the above
examples/fr3_gravcomp.cpp      GLFW/ImGui FR3 gravity-compensation viewer
tests/                         unit/dynamics tests for all components
models/fr3_torque.xml          torque-actuated FR3 model
assets/franka_fr3/             low-poly FR3 meshes (MuJoCo Menagerie, Apache-2.0)
cmake/                         dependency resolution (Eigen/Pinocchio)
```

## Testing

```bash
ctest --test-dir build --output-on-failure
```

The suite (8 tests) covers: camera-projection round-trips and agreement with
`mjv_select`; every interaction mode's force law including twist tangentiality,
angle clamping, and force-law callbacks; recall frame semantics under body
rotation; mass-sphere inertia composition, `mj_setConst` propagation, and
bit-exact removal; Jacobian-transpose consistency of the applied generalized
force (`J(p)ᵀF`); dynamic Push/Hold trajectories; Pinocchio↔MuJoCo gravity
agreement (~5e-14 Nm over 12 poses); a 1 s gravity-only drift test; and an EGL
offscreen render test that also validates the HUD.

## Physical correctness notes

- Forces are applied at **arbitrary material points** via `mj_applyFT`; the
  induced moment is embedded in the point Jacobian — there is no separate
  torque channel to get wrong.
- The moment visualized in the HUD/scene is the moment *about the body centre
  of mass*, not the body origin.
- Mass-sphere composition uses the full parallel-axis theorem in the body
  inertia frame and re-diagonalizes the resulting tensor, so principal-axis
  rotation is handled exactly rather than approximately.

## Limitations

- **Surface normals are estimated** as point-minus-geom-centre (MuJoCo does
  not expose mesh surface normals at arbitrary points): exact for spheres and
  cylinder/capsule barrels, approximate elsewhere. `SurfaceRelative` recall
  and the visual sphere offset inherit this approximation.
- **Twist axis estimation** uses the picked geom's local z axis; for strongly
  non-cylindrical meshes use the programmatic `twistAxisLocalOverride`.
- The interactive modes are not contact physics: they apply forces but do not
  constrain motion, so nothing prevents "pulling through" the surface.
- Changing the model at runtime (mass spheres) is safe for kinematic/dynamic
  quantities refreshed by `mj_setConst`, but external objects built from a
  model *copy* (like the Pinocchio compensator) intentionally do not see the
  change.

## License

See [LICENSE](LICENSE). The FR3 meshes are from MuJoCo Menagerie (Apache-2.0,
`assets/franka_fr3/LICENSE`).
