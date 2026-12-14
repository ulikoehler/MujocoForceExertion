#include "mujoco_force_exertion/force_recall.hpp"

#include "mujoco_force_exertion/surface_utils.hpp"

#include <algorithm>

namespace mujoco_force_exertion {

const char* forceReferenceFrameName(ForceReferenceFrame frame) {
    switch (frame) {
    case ForceReferenceFrame::WorldAbsolute: return "world absolute";
    case ForceReferenceFrame::SurfaceRelative: return "surface relative";
    }
    return "Unknown";
}

namespace {

Eigen::Vector3d bodyComWorld(const mjData& data, int body) {
    return {data.xipos[3 * body], data.xipos[3 * body + 1], data.xipos[3 * body + 2]};
}

} // namespace

int ForceRecall::store(const mjModel& model,
                       const mjData& data,
                       int body,
                       int geom,
                       const Eigen::Vector3d& localPoint,
                       const Eigen::Vector3d& forceWorld,
                       ForceReferenceFrame frame) {
    StoredForceEntry entry;
    entry.id = nextId_++;
    entry.body = body;
    entry.geom = geom;
    entry.localPoint = localPoint;
    entry.frame = frame;

    if (frame == ForceReferenceFrame::SurfaceRelative) {
        // Build a right-handed surface frame (normal, tangent1, tangent2) in
        // world coordinates at the capture configuration, convert the force
        // into it, and anchor the frame axes to the body so the recalled
        // force follows the surface orientation.
        const Eigen::Vector3d worldPoint = bodyToWorldPoint(data, body, localPoint);
        const Eigen::Vector3d normal =
            estimateSurfaceNormalWorld(model, data, geom, worldPoint);
        const Eigen::Vector3d seed =
            std::abs(normal.z()) < 0.9 ? Eigen::Vector3d::UnitZ()
                                       : Eigen::Vector3d::UnitX();
        const Eigen::Vector3d tangent1 = normal.cross(seed).normalized();
        const Eigen::Vector3d tangent2 = normal.cross(tangent1).normalized();

        Eigen::Matrix3d worldFrame;
        worldFrame.col(0) = normal;
        worldFrame.col(1) = tangent1;
        worldFrame.col(2) = tangent2;
        entry.forceComponents = worldFrame.transpose() * forceWorld;

        for (int axis = 0; axis < 3; ++axis)
            entry.surfaceFrameLocal.col(axis) =
                worldToBodyVector(data, body, worldFrame.col(axis));
    } else {
        entry.forceComponents = forceWorld;
    }

    entries_.push_back(entry);
    return entry.id;
}

int ForceRecall::captureInteraction(const mjModel& model,
                                    const mjData& data,
                                    const ForceInteractor& interactor,
                                    ForceReferenceFrame frame) {
    const InteractionSnapshot& snapshot = interactor.snapshot();
    if (!snapshot.visible || snapshot.body <= 0 ||
        snapshot.forceWorld.norm() < 1e-9)
        return -1;
    return store(model, data, snapshot.body, snapshot.geom, snapshot.attachLocal,
                 snapshot.forceWorld, frame);
}

bool ForceRecall::setActive(int id, bool active) {
    for (StoredForceEntry& entry : entries_) {
        if (entry.id == id) {
            entry.active = active;
            return true;
        }
    }
    return false;
}

bool ForceRecall::erase(int id) {
    const auto it = std::find_if(entries_.begin(), entries_.end(),
                                 [id](const StoredForceEntry& e) { return e.id == id; });
    if (it == entries_.end())
        return false;
    entries_.erase(it);
    return true;
}

void ForceRecall::clear() {
    entries_.clear();
}

Eigen::Vector3d ForceRecall::forceWorld(const mjModel& /*model*/,
                                        const mjData& data,
                                        const StoredForceEntry& entry) const {
    if (entry.frame == ForceReferenceFrame::SurfaceRelative) {
        // Rotate the captured surface frame into the current body pose and
        // re-expand the stored surface-frame force coordinates.
        Eigen::Matrix3d worldFrame;
        for (int axis = 0; axis < 3; ++axis)
            worldFrame.col(axis) =
                bodyToWorldVector(data, entry.body, entry.surfaceFrameLocal.col(axis));
        return entry.scale * worldFrame * entry.forceComponents;
    }
    return entry.scale * entry.forceComponents;
}

Eigen::Vector3d ForceRecall::pointWorld(const mjData& data,
                                        const StoredForceEntry& entry) const {
    return bodyToWorldPoint(data, entry.body, entry.localPoint);
}

std::vector<InteractionWrench> ForceRecall::computeWrenches(
    const mjModel& model, const mjData& data) const {
    std::vector<InteractionWrench> wrenches;
    for (const StoredForceEntry& entry : entries_) {
        if (!entry.active || entry.body <= 0 || entry.body >= model.nbody)
            continue;
        InteractionWrench wrench;
        wrench.body = entry.body;
        wrench.pointWorld = pointWorld(data, entry);
        wrench.forceWorld = forceWorld(model, data, entry);
        wrench.torqueWorld =
            (wrench.pointWorld - bodyComWorld(data, entry.body)).cross(wrench.forceWorld);
        wrenches.push_back(wrench);
    }
    return wrenches;
}

} // namespace mujoco_force_exertion
