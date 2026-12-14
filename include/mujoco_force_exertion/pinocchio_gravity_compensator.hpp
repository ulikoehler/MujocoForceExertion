#pragma once

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

#include <Eigen/Core>

namespace mujoco_force_exertion {

/// Thin reusable wrapper around Pinocchio generalized-gravity evaluation.
/// The model can originate from a URDF/MJCF parser or be programmatically
/// constructed, as in the FR3 example.
class PinocchioGravityCompensator {
public:
    PinocchioGravityCompensator();
    explicit PinocchioGravityCompensator(pinocchio::Model model);

    [[nodiscard]] bool valid() const { return model_.nq > 0 && model_.nq == model_.nv; }
    [[nodiscard]] int dof() const { return model_.nv; }
    [[nodiscard]] const pinocchio::Model& model() const { return model_; }
    [[nodiscard]] pinocchio::Model& model() { return model_; }

    [[nodiscard]] const Eigen::VectorXd& generalizedGravity(const Eigen::VectorXd& q);

private:
    pinocchio::Model model_;
    pinocchio::Data data_;
};

} // namespace mujoco_force_exertion
