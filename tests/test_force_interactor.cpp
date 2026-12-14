#include "mujoco_force_exertion/force_interactor.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <vector>
#include <iostream>

namespace {
using namespace mujoco_force_exertion;

constexpr double kPi = 3.14159265358979323846;

struct Fixture {
    mjModel* model = nullptr;
    mjData* data = nullptr;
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
            throw std::runtime_error("fr3_link7 not found");

        pick.body = body;
        pick.geom = 0;
        pick.localPoint = Eigen::Vector3d(0.0, 0.0, 0.04);
        mjtNum rotated[3];
        mju_mulMatVec(rotated, data->xmat + 9 * body, pick.localPoint.data(), 3, 3);
        pick.worldPoint = Eigen::Vector3d(
            data->xpos[3 * body] + rotated[0],
            data->xpos[3 * body + 1] + rotated[1],
            data->xpos[3 * body + 2] + rotated[2]);
    }

    ~Fixture() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
};

bool near(double a, double b, double tol) {
    return std::abs(a - b) <= tol;
}

bool vectorNear(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double tol) {
    return (a - b).norm() <= tol;
}

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}
} // namespace

int main() {
    try {
        Fixture fixture;
        const Eigen::Vector3d planeReference = fixture.pick.worldPoint;
        const Eigen::Vector3d viewForward = Eigen::Vector3d::UnitX();
        const Eigen::Vector3d stroke(0.0, 0.12, -0.03);
        InteractionWrench wrench;

        {
            ForceInteractor interactor;
            if (!interactor.begin(fixture.pick, planeReference, viewForward, 0.0))
                return fail("Drag begin rejected valid pick");
            interactor.updatePointerOnPlane(planeReference + stroke);
            if (!interactor.computeWrench(*fixture.model, *fixture.data, 0.001, 0.001, wrench))
                return fail("Drag did not produce a wrench");
            const Eigen::Vector3d expected =
                interactor.settings.dragStiffness * stroke;
            if (!vectorNear(wrench.forceWorld, expected, 1e-8))
                return fail("Drag spring force does not match stiffness times displacement");
            interactor.end(0.001);
            if (interactor.computeWrench(*fixture.model, *fixture.data, 0.002, 0.001, wrench))
                return fail("Drag force persisted after pointer release");
        }

        {
            ForceInteractor interactor;
            interactor.setMode(InteractionMode::Push);
            if (!interactor.begin(fixture.pick, planeReference, viewForward, 0.0))
                return fail("Push begin rejected valid pick");
            interactor.updatePointerOnPlane(planeReference + stroke);
            interactor.adjustDepth(0.07);
            if (!interactor.computeWrench(*fixture.model, *fixture.data, 0.001, 0.001, wrench))
                return fail("Push did not produce a wrench");
            const Eigen::Vector3d command = stroke + 0.07 * viewForward;
            const Eigen::Vector3d expected = interactor.settings.pushGain * command;
            if (!vectorNear(wrench.forceWorld, expected, 1e-8))
                return fail("Push force does not include both screen-plane and depth components");

            // The MuJoCo adapter must realize the arbitrary point force as
            // J(p)^T F. This is the actual generalized-force contract used by
            // the viewer; checking it catches torque/reference-frame mistakes.
            if (!interactor.applyToMuJoCo(*fixture.model, *fixture.data, 0.001, 0.001))
                return fail("Push applyToMuJoCo did not write generalized force");
            std::vector<mjtNum> jacp(3 * fixture.model->nv, 0.0);
            mj_jac(fixture.model, fixture.data, jacp.data(), nullptr,
                   wrench.pointWorld.data(), fixture.body);
            for (int j = 0; j < fixture.model->nv; ++j) {
                double expectedQfrc = 0.0;
                for (int axis = 0; axis < 3; ++axis)
                    expectedQfrc += jacp[axis * fixture.model->nv + j] *
                                    wrench.forceWorld[axis];
                if (!near(fixture.data->qfrc_applied[j], expectedQfrc, 1e-8))
                    return fail("applied point force does not match Jacobian-transpose force");
            }
            interactor.end(0.001);
            if (interactor.computeWrench(*fixture.model, *fixture.data, 0.002, 0.001, wrench))
                return fail("Push force persisted after pointer release");
        }

        {
            ForceInteractor interactor;
            interactor.setMode(InteractionMode::Kick);
            if (!interactor.begin(fixture.pick, planeReference, viewForward, 0.0))
                return fail("Kick begin rejected valid pick");
            interactor.updatePointerOnPlane(planeReference + stroke);
            if (interactor.computeWrench(*fixture.model, *fixture.data, 0.001, 0.001, wrench))
                return fail("Kick applied force while still aiming");
            interactor.end(0.0);
            const double duration = interactor.settings.kickDuration;
            if (!interactor.computeWrench(*fixture.model, *fixture.data,
                                          0.5 * duration, 0.001, wrench))
                return fail("Kick did not produce a pulse after release");
            const double impulse = interactor.settings.kickImpulseGain * stroke.norm();
            const double expectedPeak = impulse * kPi / (2.0 * duration);
            if (!near(wrench.forceWorld.norm(), expectedPeak, 1e-7))
                return fail("Kick half-sine peak is inconsistent with requested impulse");
            if (!vectorNear(wrench.forceWorld.normalized(), stroke.normalized(), 1e-9))
                return fail("Kick direction does not follow the mouse stroke");
            if (interactor.computeWrench(*fixture.model, *fixture.data,
                                         duration + 0.002, 0.001, wrench))
                return fail("Kick pulse persisted beyond its duration");
        }

        {
            ForceInteractor interactor;
            interactor.setMode(InteractionMode::Hold);
            interactor.settings.holdBehavior = HoldBehavior::PositionTarget;
            if (!interactor.begin(fixture.pick, planeReference, viewForward, 0.0))
                return fail("Hold begin rejected valid pick");
            interactor.updatePointerOnPlane(planeReference + stroke);
            interactor.end(0.0);
            if (!interactor.computeWrench(*fixture.model, *fixture.data, 1.0, 0.001, wrench))
                return fail("Hold did not remain latched after release");
            const Eigen::Vector3d expected =
                interactor.settings.holdStiffness * stroke;
            if (!vectorNear(wrench.forceWorld, expected, 1e-8))
                return fail("Latched Hold spring force is incorrect");
            interactor.cancel();
            if (interactor.computeWrench(*fixture.model, *fixture.data, 1.001, 0.001, wrench))
                return fail("Hold remained active after cancel");
        }

        {
            // Default Hold behavior latches the final sustained force vector
            // rather than a position target. Unlike Push, that force must
            // remain after end().
            ForceInteractor latched;
            latched.setMode(InteractionMode::Hold);
            const Eigen::Vector3d start = fixture.pick.worldPoint;
            if (!latched.begin(fixture.pick, start, Eigen::Vector3d::UnitX(), 0.0))
                return fail("latched-force Hold begin failed");
            latched.updatePointerOnPlane(start + stroke);
            latched.end(0.0);
            InteractionWrench latchedWrench;
            if (!latched.computeWrench(*fixture.model, *fixture.data, 0.02, 0.001,
                                       latchedWrench))
                return fail("latched-force Hold produced no wrench after release");
            const Eigen::Vector3d expected =
                latched.settings.holdForceGain * stroke;
            if (!vectorNear(latchedWrench.forceWorld, expected, 1e-10))
                return fail("latched-force Hold does not preserve the final stroke force");
            latched.cancel();
        }
    } catch (const std::exception& e) {
        std::cerr << "FAIL: exception: " << e.what() << '\n';
        return 1;
    }

    std::cout << "force interactor modes: ok\n";
    return 0;
}
