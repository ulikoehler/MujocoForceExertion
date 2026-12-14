#include "mujoco_force_exertion/force_visualizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <optional>

namespace mujoco_force_exertion {
namespace {


mjvGeom makeSphere(const Eigen::Vector3d& center,
                   double radius,
                   const std::array<float, 4>& rgba) {
    mjvGeom geom{};
    const mjtNum size[3] = {radius, 0.0, 0.0};
    const mjtNum pos[3] = {center.x(), center.y(), center.z()};
    mjv_initGeom(&geom, mjGEOM_SPHERE, size, pos, nullptr, rgba.data());
    geom.objtype = mjOBJ_UNKNOWN;
    geom.objid = -1;
    geom.category = mjCAT_DECOR;
    geom.segid = -1;
    geom.emission = 0.25f;
    geom.castshadow = 0;
    return geom;
}

std::optional<mjvGeom> makeConnector(const Eigen::Vector3d& from,
                                     const Eigen::Vector3d& to,
                                     int type,
                                     double width,
                                     const std::array<float, 4>& rgba) {
    if ((to - from).norm() < 1e-7)
        return std::nullopt;
    mjvGeom geom{};
    mjv_initGeom(&geom, type, nullptr, nullptr, nullptr, rgba.data());
    const mjtNum f[3] = {from.x(), from.y(), from.z()};
    const mjtNum t[3] = {to.x(), to.y(), to.z()};
    mjv_connector(&geom, type, width, f, t);
    geom.objtype = mjOBJ_UNKNOWN;
    geom.objid = -1;
    geom.category = mjCAT_DECOR;
    geom.segid = -1;
    geom.emission = 0.45f;
    geom.castshadow = 0;
    return geom;
}

void pushIfPresent(std::vector<mjvGeom>& out, const std::optional<mjvGeom>& geom) {
    if (geom) out.push_back(*geom);
}

Eigen::Vector3d scaledVector(const Eigen::Vector3d& vector,
                             double scale,
                             double maxLength) {
    const double length = vector.norm() * scale;
    if (length <= maxLength || length < 1e-12)
        return vector * scale;
    return vector.normalized() * maxLength;
}

} // namespace

std::array<float, 4> interactionModeColor(InteractionMode mode) {
    switch (mode) {
    case InteractionMode::Drag: return {0.10f, 0.90f, 0.25f, 0.95f};
    case InteractionMode::Push: return {1.00f, 0.48f, 0.04f, 0.95f};
    case InteractionMode::Kick: return {1.00f, 0.06f, 0.08f, 0.95f};
    case InteractionMode::Hold: return {0.05f, 0.72f, 1.00f, 0.95f};
    case InteractionMode::Twist: return {0.70f, 0.25f, 1.00f, 0.95f};
    }
    return {1.0f, 1.0f, 1.0f, 1.0f};
}

std::vector<mjvGeom> makeForceVisualizationGeoms(
    const InteractionSnapshot& snapshot,
    const ForceVisualizationSettings& settings) {
    std::vector<mjvGeom> out;
    if (!settings.enabled || !snapshot.visible)
        return out;

    std::array<float, 4> color = interactionModeColor(snapshot.mode);
    if (!snapshot.wrenchActive)
        color[3] = 0.48f;

    out.push_back(makeSphere(snapshot.attachWorld,
                             settings.attachMarkerRadius,
                             {1.0f, 1.0f, 1.0f, 0.90f}));

    const double forceNorm = snapshot.forceWorld.norm();
    if (forceNorm > 1e-8) {
        const Eigen::Vector3d visualForce = scaledVector(
            snapshot.forceWorld, settings.meterPerNewton, settings.maxArrowLength);
        pushIfPresent(out, makeConnector(snapshot.attachWorld,
                                         snapshot.attachWorld + visualForce,
                                         mjGEOM_ARROW,
                                         settings.arrowWidth,
                                         color));
    }

    if (settings.showWorldComponents && forceNorm > 1e-8) {
        const std::array<Eigen::Vector3d, 3> axes = {
            Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ()};
        const std::array<std::array<float, 4>, 3> componentColors = {{
            {1.0f, 0.15f, 0.15f, 0.34f},
            {0.15f, 1.0f, 0.15f, 0.34f},
            {0.20f, 0.40f, 1.0f, 0.34f},
        }};
        for (int i = 0; i < 3; ++i) {
            const Eigen::Vector3d component = axes[i] * snapshot.forceWorld[i];
            if (component.norm() < 1e-8)
                continue;
            const Eigen::Vector3d visual = scaledVector(
                component, settings.meterPerNewton, settings.maxArrowLength);
            pushIfPresent(out, makeConnector(snapshot.attachWorld,
                                             snapshot.attachWorld + visual,
                                             mjGEOM_ARROW1,
                                             settings.arrowWidth * 0.38,
                                             componentColors[i]));
        }
    }

    if (settings.showTorque && snapshot.torqueWorld.norm() > 1e-8) {
        const Eigen::Vector3d visualTorque = scaledVector(
            snapshot.torqueWorld, settings.meterPerNewtonMeter, settings.maxArrowLength);
        pushIfPresent(out, makeConnector(snapshot.bodyComWorld,
                                         snapshot.bodyComWorld + visualTorque,
                                         mjGEOM_ARROW2,
                                         settings.arrowWidth * 0.55,
                                         {1.0f, 0.05f, 1.0f, 0.55f}));
    }

    if (settings.showCommandVector &&
        (snapshot.commandEndWorld - snapshot.grabWorld).norm() > 1e-7) {
        pushIfPresent(out, makeConnector(snapshot.grabWorld,
                                         snapshot.commandEndWorld,
                                         mjGEOM_LINE,
                                         2.0,
                                         {1.0f, 1.0f, 1.0f, 0.62f}));
        out.push_back(makeSphere(snapshot.grabWorld,
                                 settings.attachMarkerRadius * 0.8,
                                 {1.0f, 1.0f, 1.0f, 0.55f}));
    }

    if (settings.showTarget && snapshot.hasTarget) {
        pushIfPresent(out, makeConnector(snapshot.attachWorld,
                                         snapshot.targetWorld,
                                         mjGEOM_LINE,
                                         1.5,
                                         {color[0], color[1], color[2], 0.34f}));
        out.push_back(makeSphere(snapshot.targetWorld,
                                 settings.targetMarkerRadius,
                                 {color[0], color[1], color[2], 0.72f}));
    }

    // Twist visualization: the gripped cylinder axis as a violet line through
    // the reference point, plus a ring around the attach point whose radius
    // matches the leveraged surface radius.
    if (settings.showTwistAxis && snapshot.mode == InteractionMode::Twist &&
        snapshot.twistAxisWorld.norm() > 1e-9) {
        const Eigen::Vector3d axisHalf =
            snapshot.twistAxisWorld * settings.twistAxisHalfLength;
        pushIfPresent(out, makeConnector(snapshot.twistAxisRefWorld - axisHalf,
                                         snapshot.twistAxisRefWorld + axisHalf,
                                         mjGEOM_LINE,
                                         3.0,
                                         {0.75f, 0.30f, 1.0f, 0.60f}));
        // Lever-arm connector from the axis to the gripped surface point.
        Eigen::Vector3d radial = snapshot.attachWorld - snapshot.twistAxisRefWorld;
        radial -= snapshot.twistAxisWorld * snapshot.twistAxisWorld.dot(radial);
        const Eigen::Vector3d axisFoot = snapshot.attachWorld - radial;
        pushIfPresent(out, makeConnector(axisFoot,
                                         snapshot.attachWorld,
                                         mjGEOM_LINE,
                                         1.5,
                                         {0.75f, 0.30f, 1.0f, 0.45f}));
    }

    return out;
}

std::vector<mjvGeom> makeStoredForceGeoms(
    const std::vector<StoredForceVisual>& storedForces,
    const ForceVisualizationSettings& settings) {
    std::vector<mjvGeom> out;
    if (!settings.enabled || !settings.showStoredForces)
        return out;

    for (const StoredForceVisual& stored : storedForces) {
        const float alpha = stored.active ? 0.95f : 0.30f;
        const std::array<float, 4> color = {1.0f, 0.85f, 0.05f, alpha};
        out.push_back(makeSphere(stored.pointWorld,
                                 settings.attachMarkerRadius * 0.9,
                                 {1.0f, 0.85f, 0.05f, alpha}));
        if (stored.forceWorld.norm() > 1e-8) {
            const Eigen::Vector3d visualForce = scaledVector(
                stored.forceWorld, settings.meterPerNewton, settings.maxArrowLength);
            pushIfPresent(out, makeConnector(stored.pointWorld,
                                             stored.pointWorld + visualForce,
                                             mjGEOM_ARROW,
                                             settings.arrowWidth * 0.85,
                                             color));
        }
    }
    return out;
}

std::vector<mjvGeom> makeMassSphereGeoms(
    const std::vector<MassSphereVisual>& spheres,
    const ForceVisualizationSettings& settings) {
    std::vector<mjvGeom> out;
    if (!settings.enabled || !settings.showMassSpheres)
        return out;

    for (const MassSphereVisual& sphere : spheres) {
        mjvGeom geom = makeSphere(sphere.centerWorld, sphere.radius,
                                  {0.55f, 0.05f, 0.05f, 0.96f});
        geom.emission = 0.12f;
        geom.castshadow = 1;
        out.push_back(geom);
        out.push_back(makeSphere(sphere.centerWorld,
                                 settings.attachMarkerRadius * 0.55,
                                 {1.0f, 0.55f, 0.10f, 0.95f}));
    }
    return out;
}

int appendGeomsToScene(mjvScene& scene, const std::vector<mjvGeom>& geoms) {
    const int capacity = scene.maxgeom - scene.ngeom;
    const int count = std::min<int>(capacity, static_cast<int>(geoms.size()));
    if (count > 0) {
        std::memcpy(scene.geoms + scene.ngeom, geoms.data(),
                    static_cast<size_t>(count) * sizeof(mjvGeom));
        scene.ngeom += count;
    }
    return static_cast<int>(geoms.size()) - count;
}

} // namespace mujoco_force_exertion
