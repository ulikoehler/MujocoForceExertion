#pragma once

#include "mujoco_force_exertion/force_interactor.hpp"

#include <Eigen/Core>
#include <mujoco/mujoco.h>

#include <vector>

namespace mujoco_force_exertion {

/// Reference frame in which a stored force vector is interpreted when it is
/// recalled later.
enum class ForceReferenceFrame {
    /// The force vector is fixed in world coordinates: recalling it applies
    /// the same world-space direction regardless of how the body has moved.
    WorldAbsolute = 0,
    /// The force vector is expressed in the surface frame at the application
    /// point (normal + two orthogonal tangents) captured when the force is
    /// stored. Because that frame is anchored to the body, the recalled force
    /// direction rotates together with the surface, like a real contact
    /// interaction would.
    SurfaceRelative,
};

[[nodiscard]] const char* forceReferenceFrameName(ForceReferenceFrame frame);

struct StoredForceEntry {
    int id = -1;
    int body = -1;
    int geom = -1;
    ForceReferenceFrame frame = ForceReferenceFrame::WorldAbsolute;

    /// Application point in the body frame; it moves with the body.
    Eigen::Vector3d localPoint = Eigen::Vector3d::Zero();
    /// World-frame force vector (WorldAbsolute) or force coordinates in the
    /// captured surface frame (SurfaceRelative: x = normal, y/z = tangents).
    Eigen::Vector3d forceComponents = Eigen::Vector3d::Zero();
    /// Surface frame axes (columns: normal, tangent1, tangent2) expressed in
    /// the body frame at capture time. Only used for SurfaceRelative entries.
    Eigen::Matrix3d surfaceFrameLocal = Eigen::Matrix3d::Identity();

    /// Multiplicative gain applied on recall; useful for scaling a captured
    /// force up or down without re-capturing it.
    double scale = 1.0;
    bool active = false;
};

/// Stores point-and-force-vector definitions and recalls them later. Each
/// entry binds a body-fixed application point to a force vector expressed
/// either in the absolute world frame or relative to the surface orientation
/// at the point. Any number of entries can be active simultaneously; their
/// wrenches are independent of (and additive with) the ForceInteractor
/// wrench.
///
/// Typical GUI-free usage:
///   ForceRecall recall;
///   int id = recall.store(model, data, body, geom, localPoint,
///                         forceWorld, ForceReferenceFrame::SurfaceRelative);
///   recall.setActive(id, true);
///   for (const InteractionWrench& w : recall.computeWrenches(model, data))
///       accumulateWrenchInMuJoCo(model, data, w);
class ForceRecall {
public:
    /// Store a force vector at a body-fixed point. For SurfaceRelative entries
    /// the surface frame is estimated from the geom at the current
    /// configuration. Returns the entry id.
    int store(const mjModel& model,
              const mjData& data,
              int body,
              int geom,
              const Eigen::Vector3d& localPoint,
              const Eigen::Vector3d& forceWorld,
              ForceReferenceFrame frame);

    /// Capture the force vector the interactor is currently displaying
    /// (snapshot.forceWorld) together with its application point. Returns -1
    /// when no interaction is visible or the force is zero.
    int captureInteraction(const mjModel& model,
                           const mjData& data,
                           const ForceInteractor& interactor,
                           ForceReferenceFrame frame);

    bool setActive(int id, bool active);
    bool erase(int id);
    void clear();

    /// World-frame wrenches of all active entries in the current
    /// configuration. Inactive entries contribute nothing.
    [[nodiscard]] std::vector<InteractionWrench> computeWrenches(
        const mjModel& model, const mjData& data) const;

    /// Current world-space force of a single entry, independent of its active
    /// flag; useful for visualization and inspection.
    [[nodiscard]] Eigen::Vector3d forceWorld(const mjModel& model,
                                             const mjData& data,
                                             const StoredForceEntry& entry) const;

    [[nodiscard]] Eigen::Vector3d pointWorld(const mjData& data,
                                             const StoredForceEntry& entry) const;

    [[nodiscard]] const std::vector<StoredForceEntry>& entries() const { return entries_; }

private:
    std::vector<StoredForceEntry> entries_;
    int nextId_ = 1;
};

} // namespace mujoco_force_exertion
