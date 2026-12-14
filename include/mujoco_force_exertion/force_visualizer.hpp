#pragma once

#include "mujoco_force_exertion/force_interactor.hpp"

#include <Eigen/Core>
#include <mujoco/mujoco.h>

#include <array>
#include <vector>

namespace mujoco_force_exertion {

struct ForceVisualizationSettings {
    bool enabled = true;
    bool showCommandVector = true;
    bool showTarget = true;
    bool showWorldComponents = true;
    bool showTorque = true;
    bool showTwistAxis = true;
    bool showStoredForces = true;
    bool showMassSpheres = true;

    double meterPerNewton = 0.004;
    double meterPerNewtonMeter = 0.012;
    double maxArrowLength = 0.65;
    double attachMarkerRadius = 0.012;
    double targetMarkerRadius = 0.018;
    double arrowWidth = 0.008;
    double twistAxisHalfLength = 0.25;
};

/// World-space render state of one stored (recallable) force.
struct StoredForceVisual {
    Eigen::Vector3d pointWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d forceWorld = Eigen::Vector3d::Zero();
    bool active = false;
};

/// World-space render state of one attached mass sphere.
struct MassSphereVisual {
    Eigen::Vector3d centerWorld = Eigen::Vector3d::Zero();
    double radius = 0.02;
};

[[nodiscard]] std::array<float, 4> interactionModeColor(InteractionMode mode);

[[nodiscard]] std::vector<mjvGeom> makeForceVisualizationGeoms(
    const InteractionSnapshot& snapshot,
    const ForceVisualizationSettings& settings);

/// Render stored forces as yellow arrows: full opacity while active, dimmed
/// while inactive so recalled-but-disabled entries remain visible as ghosts.
[[nodiscard]] std::vector<mjvGeom> makeStoredForceGeoms(
    const std::vector<StoredForceVisual>& storedForces,
    const ForceVisualizationSettings& settings);

/// Render attached mass spheres as heavy dark-red spheres with a bright rim
/// marker at their centre.
[[nodiscard]] std::vector<mjvGeom> makeMassSphereGeoms(
    const std::vector<MassSphereVisual>& spheres,
    const ForceVisualizationSettings& settings);

/// Append decorative geoms to an already-updated mjvScene. Returns the number
/// of geoms that did not fit because scene.maxgeom was reached.
int appendGeomsToScene(mjvScene& scene, const std::vector<mjvGeom>& geoms);

} // namespace mujoco_force_exertion
