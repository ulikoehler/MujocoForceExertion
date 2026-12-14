#include "mujoco_force_exertion/fr3_pinocchio.hpp"
#include "mujoco_force_exertion/pinocchio_gravity_compensator.hpp"

#include <mujoco/mujoco.h>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/multibody/data.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>

namespace {
using namespace mujoco_force_exertion;

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}
} // namespace

int main() {
    char error[1000] = {0};
    mjModel* model = mj_loadXML(MFE_FR3_MODEL_PATH, nullptr, error, sizeof(error));
    if (!model) {
        std::cerr << "mj_loadXML failed: " << error << '\n';
        return 1;
    }
    mjData* data = mj_makeData(model);
    mj_resetDataKeyframe(model, data, 0);
    mj_forward(model, data);

    if (model->nq != 7 || model->nv != 7 || model->nu != 7) {
        mj_deleteData(data);
        mj_deleteModel(model);
        return fail("FR3 torque model does not expose exactly seven joints/actuators");
    }

    pinocchio::Model pinocchioModel = makeFr3PinocchioModel();
    pinocchio::Data pinocchioData(pinocchioModel);
    PinocchioGravityCompensator compensator(pinocchioModel);
    if (!compensator.valid() || compensator.dof() != 7)
        return fail("Pinocchio FR3 model is invalid");

    Eigen::VectorXd q(7);
    double worstTorqueError = 0.0;
    double worstMassError = 0.0;
    // Validate at the home keyframe and deterministic spread-out in-range
    // configurations. At zero velocity qfrc_bias is exactly generalized
    // gravity in MuJoCo's dynamics convention; checking several poses catches
    // joint-placement/inertia-frame mistakes that can remain hidden at home.
    for (int sample = 0; sample < 12; ++sample) {
        if (sample == 0) {
            mj_resetDataKeyframe(model, data, 0);
        } else {
            for (int i = 0; i < 7; ++i) {
                const double lo = kFr3JointLo[static_cast<size_t>(i)];
                const double hi = kFr3JointHi[static_cast<size_t>(i)];
                const double u = 0.15 + 0.70 *
                    (0.5 + 0.5 * std::sin(1.61803398875 * sample + 0.73 * i));
                data->qpos[i] = lo + u * (hi - lo);
                data->qvel[i] = 0.0;
            }
        }
        mj_forward(model, data);
        for (int i = 0; i < 7; ++i) q[i] = data->qpos[i];
        const Eigen::VectorXd pinocchioGravity = compensator.generalizedGravity(q);
        Eigen::VectorXd mujocoGravity(7);
        for (int i = 0; i < 7; ++i) mujocoGravity[i] = data->qfrc_bias[i];
        const double torqueError =
            (pinocchioGravity - mujocoGravity).cwiseAbs().maxCoeff();
        worstTorqueError = std::max(worstTorqueError, torqueError);

        pinocchio::crba(pinocchioModel, pinocchioData, q);
        Eigen::MatrixXd pinocchioM = pinocchioData.M;
        pinocchioM.triangularView<Eigen::StrictlyLower>() =
            pinocchioM.transpose().triangularView<Eigen::StrictlyLower>();
        Eigen::VectorXd mujocoMDense(49);
        mj_fullM(model, data, mujocoMDense.data());
        Eigen::Map<Eigen::Matrix<double, 7, 7, Eigen::RowMajor>> mujocoM(
            mujocoMDense.data());
        const double massError = (pinocchioM - mujocoM).cwiseAbs().maxCoeff();
        worstMassError = std::max(worstMassError, massError);
        if (sample == 0) {
            std::cout << "home pinocchio: " << pinocchioGravity.transpose() << '\n';
            std::cout << "home mujoco:    " << mujocoGravity.transpose() << '\n';
        }
    }
    std::cout << "gravity torque max error over 12 poses: "
              << worstTorqueError << " Nm\n";
    std::cout << "mass matrix max error over 12 poses: "
              << worstMassError << " kg m^2\n";
    if (worstTorqueError > 2e-8)
        return fail("Pinocchio generalized gravity does not match MuJoCo qfrc_bias");
    if (worstMassError > 2e-8)
        return fail("Pinocchio mass matrix does not match MuJoCo mj_fullM");

    mj_resetDataKeyframe(model, data, 0);
    mj_forward(model, data);

    // Run the actual compensation loop. Because this is gravity-only (no
    // position feedback), a correct model should keep the arm almost stationary
    // from rest. The small residual is integration/passive-joint dynamics.
    double maxQError = 0.0;
    for (int i = 0; i < 7; ++i) q[i] = data->qpos[i];
    const Eigen::VectorXd q0 = q;
    for (int step = 0; step < 1000; ++step) {
        for (int i = 0; i < 7; ++i) q[i] = data->qpos[i];
        const Eigen::VectorXd tau = compensator.generalizedGravity(q);
        for (int i = 0; i < 7; ++i) data->ctrl[i] = tau[i];
        mj_step(model, data);
        for (int i = 0; i < 7; ++i)
            maxQError = std::max(maxQError, std::abs(data->qpos[i] - q0[i]));
    }
    std::cout << "1 s gravcomp max joint drift: " << maxQError << " rad\n";
    if (maxQError > 5e-4)
        return fail("gravity-only compensation drifted too much in one second");

    mj_deleteData(data);
    mj_deleteModel(model);
    std::cout << "gravity compensation: ok\n";
    return 0;
}
