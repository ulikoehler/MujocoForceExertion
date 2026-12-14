#pragma once

#include <Eigen/Core>
#include <mujoco/mujoco.h>

namespace mujoco_force_exertion {

/// Estimate the outward surface normal at a world-space point on a geom.
/// MuJoCo does not expose mesh surface normals for arbitrary surface points,
/// so the direction from the geom centre to the point is used: exact for
/// spheres, radially exact on the cylindrical part of cylinders/capsules, and
/// a smooth approximation for convex meshes. Returns +Z when the estimate is
/// degenerate (point at the geom centre).
[[nodiscard]] Eigen::Vector3d estimateSurfaceNormalWorld(
    const mjModel& model,
    const mjData& data,
    int geom,
    const Eigen::Vector3d& worldPoint);

/// Rotate a world-space vector into the local frame of a body.
[[nodiscard]] Eigen::Vector3d worldToBodyVector(const mjData& data,
                                                int body,
                                                const Eigen::Vector3d& worldVector);

/// Rotate a body-frame vector into world coordinates.
[[nodiscard]] Eigen::Vector3d bodyToWorldVector(const mjData& data,
                                                int body,
                                                const Eigen::Vector3d& localVector);

/// Transform a body-frame point into world coordinates.
[[nodiscard]] Eigen::Vector3d bodyToWorldPoint(const mjData& data,
                                               int body,
                                               const Eigen::Vector3d& localPoint);

} // namespace mujoco_force_exertion
