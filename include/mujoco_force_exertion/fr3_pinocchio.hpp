#pragma once

#include <pinocchio/multibody/model.hpp>

#include <array>

namespace mujoco_force_exertion {

inline constexpr std::array<double, 7> kFr3Home = {
    0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853};
inline constexpr std::array<double, 7> kFr3JointLo = {
    -2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508};
inline constexpr std::array<double, 7> kFr3JointHi = {
    2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508};
inline constexpr std::array<double, 7> kFr3TorqueLimit = {
    87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};

/// Build a Pinocchio rigid-body model matching the MuJoCo Menagerie FR3 body
/// tree used by models/fr3_torque.xml. The joint placements and inertial
/// parameters are the MJCF values rather than a DH approximation.
[[nodiscard]] pinocchio::Model makeFr3PinocchioModel();

} // namespace mujoco_force_exertion
