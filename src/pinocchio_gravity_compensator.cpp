#include "mujoco_force_exertion/pinocchio_gravity_compensator.hpp"

#include <pinocchio/algorithm/rnea.hpp>

#include <stdexcept>

namespace mujoco_force_exertion {

PinocchioGravityCompensator::PinocchioGravityCompensator()
    : model_(), data_(model_) {}

PinocchioGravityCompensator::PinocchioGravityCompensator(pinocchio::Model model)
    : model_(std::move(model)), data_(model_) {}

const Eigen::VectorXd& PinocchioGravityCompensator::generalizedGravity(const Eigen::VectorXd& q) {
    if (!valid())
        throw std::runtime_error("PinocchioGravityCompensator: invalid or empty model");
    if (q.size() != model_.nq)
        throw std::runtime_error("PinocchioGravityCompensator: configuration size mismatch");
    pinocchio::computeGeneralizedGravity(model_, data_, q);
    return data_.g;
}

} // namespace mujoco_force_exertion
