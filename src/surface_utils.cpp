#include "mujoco_force_exertion/surface_utils.hpp"

namespace mujoco_force_exertion {

Eigen::Vector3d estimateSurfaceNormalWorld(const mjModel& model,
                                           const mjData& data,
                                           int geom,
                                           const Eigen::Vector3d& worldPoint) {
    if (geom >= 0 && geom < model.ngeom) {
        const Eigen::Vector3d geomCenter(data.geom_xpos[3 * geom],
                                         data.geom_xpos[3 * geom + 1],
                                         data.geom_xpos[3 * geom + 2]);
        const Eigen::Vector3d outward = worldPoint - geomCenter;
        if (outward.norm() > 1e-12)
            return outward.normalized();
    }
    return Eigen::Vector3d::UnitZ();
}

Eigen::Vector3d worldToBodyVector(const mjData& data,
                                  int body,
                                  const Eigen::Vector3d& worldVector) {
    // xmat is the world-from-body rotation, so its transpose maps back.
    mjtNum rotated[3];
    mju_mulMatTVec(rotated, data.xmat + 9 * body, worldVector.data(), 3, 3);
    return {rotated[0], rotated[1], rotated[2]};
}

Eigen::Vector3d bodyToWorldVector(const mjData& data,
                                  int body,
                                  const Eigen::Vector3d& localVector) {
    mjtNum rotated[3];
    mju_mulMatVec(rotated, data.xmat + 9 * body, localVector.data(), 3, 3);
    return {rotated[0], rotated[1], rotated[2]};
}

Eigen::Vector3d bodyToWorldPoint(const mjData& data,
                                 int body,
                                 const Eigen::Vector3d& localPoint) {
    const Eigen::Vector3d rotated = bodyToWorldVector(data, body, localPoint);
    return {data.xpos[3 * body] + rotated.x(),
            data.xpos[3 * body + 1] + rotated.y(),
            data.xpos[3 * body + 2] + rotated.z()};
}

} // namespace mujoco_force_exertion
