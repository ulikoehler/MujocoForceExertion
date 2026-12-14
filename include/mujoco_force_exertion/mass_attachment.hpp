#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <mujoco/mujoco.h>

#include <unordered_map>
#include <vector>

namespace mujoco_force_exertion {

struct MassAttachment {
    int id = -1;
    int body = -1;
    /// Glue/surface point in the body frame.
    Eigen::Vector3d localPoint = Eigen::Vector3d::Zero();
    /// Sphere centre in the body frame (the point where the mass is added).
    Eigen::Vector3d localCenter = Eigen::Vector3d::Zero();
    double mass = 0.0;
    double radius = 0.0;
};

/// Virtually glues mass spheres onto body points at runtime. Attaching
/// recomputes the rigid-body mass, centre of mass and full inertia tensor of
/// the affected body (including off-diagonal terms introduced by the added
/// point mass, re-diagonalized into a new principal frame), writes the result
/// into mjModel and refreshes derived quantities through mj_setConst. Because
/// the mass becomes part of the model, gravity, inertia and Coriolis effects
/// act on it exactly as if the sphere were part of the body.
///
/// The original inertial properties of every touched body are remembered, so
/// removing attachments restores the model exactly. Note that controllers
/// built from a fixed model copy (e.g. the Pinocchio gravity compensator)
/// will not know about the added payload — which is usually the desired
/// behaviour when testing robustness against unknown loads.
class MassAttachmentManager {
public:
    /// Attach a uniform solid sphere glued onto localPoint (body frame). When
    /// normalLocal is non-zero the sphere centre is offset along that
    /// normalized body-frame direction by the sphere radius, so the sphere
    /// visually touches the surface; otherwise the centre coincides with the
    /// point. mass is in kg, radius in metres. Returns the attachment id, or
    /// -1 for invalid input.
    int attach(mjModel& model,
               mjData& data,
               int body,
               const Eigen::Vector3d& localPoint,
               const Eigen::Vector3d& normalLocal,
               double mass,
               double radius);

    bool remove(mjModel& model, mjData& data, int id);
    void clear(mjModel& model, mjData& data);

    [[nodiscard]] const std::vector<MassAttachment>& attachments() const {
        return attachments_;
    }
    [[nodiscard]] double totalAttachedMass() const;

    /// Current world-space sphere centre for rendering.
    [[nodiscard]] Eigen::Vector3d centerWorld(const mjData& data,
                                              const MassAttachment& attachment) const;

private:
    struct BodyBaseline {
        double mass = 0.0;
        Eigen::Vector3d ipos = Eigen::Vector3d::Zero();
        Eigen::Quaterniond iquat = Eigen::Quaterniond::Identity();
        Eigen::Vector3d inertia = Eigen::Vector3d::Zero();
    };

    void recomposeBody(mjModel& model, mjData& data, int body);

    std::vector<MassAttachment> attachments_;
    std::unordered_map<int, BodyBaseline> baselines_;
    int nextId_ = 1;
};

} // namespace mujoco_force_exertion
