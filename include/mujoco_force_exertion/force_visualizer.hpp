#pragma once

#include "mujoco_force_exertion/force_interactor.hpp"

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

    double meterPerNewton = 0.004;
    double meterPerNewtonMeter = 0.012;
    double maxArrowLength = 0.65;
    double attachMarkerRadius = 0.012;
    double targetMarkerRadius = 0.018;
    double arrowWidth = 0.008;
};

[[nodiscard]] std::array<float, 4> interactionModeColor(InteractionMode mode);

[[nodiscard]] std::vector<mjvGeom> makeForceVisualizationGeoms(
    const InteractionSnapshot& snapshot,
    const ForceVisualizationSettings& settings);

/// Append decorative geoms to an already-updated mjvScene. Returns the number
/// of geoms that did not fit because scene.maxgeom was reached.
int appendGeomsToScene(mjvScene& scene, const std::vector<mjvGeom>& geoms);

} // namespace mujoco_force_exertion
