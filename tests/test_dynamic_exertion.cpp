#include "mujoco_force_exertion/force_interactor.hpp"
#include "mujoco_force_exertion/fr3_pinocchio.hpp"
#include "mujoco_force_exertion/pinocchio_gravity_compensator.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <iostream>

namespace {
using namespace mujoco_force_exertion;

struct Fixture {
    mjModel* model = nullptr;
    mjData* data = nullptr;
    PinocchioGravityCompensator compensator{makeFr3PinocchioModel()};
    int body = -1;
    PickResult pick;

    Fixture() {
        char error[1000] = {0};
        model = mj_loadXML(MFE_FR3_MODEL_PATH, nullptr, error, sizeof(error));
        if (!model)
            throw std::runtime_error(error);
        data = mj_makeData(model);
        mj_resetDataKeyframe(model, data, 0);
        mj_forward(model, data);
        body = mj_name2id(model, mjOBJ_BODY, "fr3_link7");
        if (body < 0)
            throw std::runtime_error("fr3_link7 missing");
        pick.body = body;
        pick.geom = 0;
        pick.localPoint = Eigen::Vector3d(0.0, 0.0, 0.04);
        updatePickWorld();
    }

    ~Fixture() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }

    void updatePickWorld() {
        mjtNum rotated[3];
        mju_mulMatVec(rotated, data->xmat + 9 * body, pick.localPoint.data(), 3, 3);
        pick.worldPoint = Eigen::Vector3d(
            data->xpos[3 * body] + rotated[0],
            data->xpos[3 * body + 1] + rotated[1],
            data->xpos[3 * body + 2] + rotated[2]);
    }

    void stepWith(ForceInteractor& interactor) {
        Eigen::VectorXd q(7);
        for (int i = 0; i < 7; ++i) q[i] = data->qpos[i];
        const Eigen::VectorXd& tau = compensator.generalizedGravity(q);
        for (int i = 0; i < 7; ++i) data->ctrl[i] = tau[i];
        interactor.applyToMuJoCo(*model, *data, data->time, model->opt.timestep);
        mj_step(model, data);
    }
};

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}
} // namespace

int main() {
    try {
        {
            Fixture fixture;
            const Eigen::Vector3d start = fixture.pick.worldPoint;
            ForceInteractor interactor;
            interactor.setMode(InteractionMode::Push);
            if (!interactor.begin(fixture.pick, start, Eigen::Vector3d::UnitX(), 0.0))
                return fail("dynamic Push begin failed");
            interactor.updatePointerOnPlane(start + Eigen::Vector3d(0.0, 0.12, 0.0));
            for (int step = 0; step < 150; ++step)
                fixture.stepWith(interactor);
            interactor.end(fixture.data->time);
            fixture.updatePickWorld();
            const double alongPush = (fixture.pick.worldPoint - start).y();
            std::cout << "push displacement y: " << alongPush << " m\n";
            if (alongPush < 2e-4)
                return fail("Push force did not move the picked point along the commanded direction");
        }

        {
            Fixture fixture;
            const Eigen::Vector3d start = fixture.pick.worldPoint;
            ForceInteractor interactor;
            interactor.setMode(InteractionMode::Hold);
            interactor.settings.holdBehavior = HoldBehavior::PositionTarget;
            if (!interactor.begin(fixture.pick, start, Eigen::Vector3d::UnitX(), 0.0))
                return fail("dynamic Hold begin failed");
            const Eigen::Vector3d stroke(0.0, 0.08, 0.02);
            interactor.updatePointerOnPlane(start + stroke);
            interactor.end(0.0);
            const double initialError = stroke.norm();
            for (int step = 0; step < 500; ++step)
                fixture.stepWith(interactor);
            fixture.updatePickWorld();
            const Eigen::Vector3d target = start + stroke;
            const double finalError = (target - fixture.pick.worldPoint).norm();
            std::cout << "hold target error initial/final: " << initialError
                      << " / " << finalError << " m\n";
            if (finalError > 0.65 * initialError)
                return fail("latched Hold did not pull the picked point toward its target");
        }
    } catch (const std::exception& e) {
        std::cerr << "FAIL: exception: " << e.what() << '\n';
        return 1;
    }

    std::cout << "dynamic force exertion: ok\n";
    return 0;
}
