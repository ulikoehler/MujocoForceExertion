#include "mujoco_force_exertion/force_recall.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <iostream>
#include <vector>

namespace {
using namespace mujoco_force_exertion;

struct Fixture {
    mjModel* model = nullptr;
    mjData* data = nullptr;
    int body = -1;
    int geom = -1;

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
        geom = model->body_geomnum[body] > 0 ? model->body_geomadr[body] : -1;
    }

    ~Fixture() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
};

bool vectorNear(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double tol) {
    return (a - b).norm() <= tol;
}

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}

Eigen::Matrix3d bodyRotation(const mjData& data, int body) {
    Eigen::Matrix3d rotation;
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            rotation(row, col) = data.xmat[9 * body + 3 * row + col];
    return rotation;
}

Eigen::Vector3d bodyPointWorld(const mjData& data, int body, const Eigen::Vector3d& p) {
    mjtNum rotated[3];
    mju_mulMatVec(rotated, data.xmat + 9 * body, p.data(), 3, 3);
    return {data.xpos[3 * body] + rotated[0],
            data.xpos[3 * body + 1] + rotated[1],
            data.xpos[3 * body + 2] + rotated[2]};
}
} // namespace

int main() {
    try {
        Fixture fixture;
        const Eigen::Vector3d localPoint(0.0, 0.0, 0.04);
        const Eigen::Vector3d storedForce(12.0, -4.0, 7.5);

        // World-absolute recall: the force direction must survive a body
        // rotation unchanged while the application point follows the body.
        {
            ForceRecall recall;
            const int id = recall.store(*fixture.model, *fixture.data, fixture.body,
                                        fixture.geom, localPoint, storedForce,
                                        ForceReferenceFrame::WorldAbsolute);
            if (id < 0)
                return fail("store returned invalid id");
            if (!recall.computeWrenches(*fixture.model, *fixture.data).empty())
                return fail("inactive entry produced a wrench");
            recall.setActive(id, true);
            std::vector<InteractionWrench> wrenches =
                recall.computeWrenches(*fixture.model, *fixture.data);
            if (wrenches.size() != 1)
                return fail("active entry did not produce exactly one wrench");
            if (!vectorNear(wrenches[0].forceWorld, storedForce, 1e-12))
                return fail("world-absolute recall does not reproduce the stored force");
            const Eigen::Vector3d expectedPoint =
                bodyPointWorld(*fixture.data, fixture.body, localPoint);
            if (!vectorNear(wrenches[0].pointWorld, expectedPoint, 1e-12))
                return fail("recalled application point does not match the body point");

            const Eigen::Vector3d pointBefore = wrenches[0].pointWorld;
            fixture.data->qpos[0] = 0.5;
            mj_forward(fixture.model, fixture.data);
            wrenches = recall.computeWrenches(*fixture.model, *fixture.data);
            if (!vectorNear(wrenches[0].forceWorld, storedForce, 1e-10))
                return fail("world-absolute force changed when the body rotated");
            if ((wrenches[0].pointWorld - pointBefore).norm() < 1e-3)
                return fail("application point did not move with the body");
            fixture.data->qpos[0] = 0.0;
            mj_forward(fixture.model, fixture.data);
        }

        // Surface-relative recall: at the capture configuration the recalled
        // force equals the stored force; after rotating the body the force
        // must rotate by the same rotation as the body frame.
        {
            ForceRecall recall;
            const int id = recall.store(*fixture.model, *fixture.data, fixture.body,
                                        fixture.geom, localPoint, storedForce,
                                        ForceReferenceFrame::SurfaceRelative);
            recall.setActive(id, true);
            std::vector<InteractionWrench> wrenches =
                recall.computeWrenches(*fixture.model, *fixture.data);
            if (!vectorNear(wrenches[0].forceWorld, storedForce, 1e-9))
                return fail("surface-relative recall does not reproduce the force at capture time");

            const Eigen::Matrix3d rotationBefore = bodyRotation(*fixture.data, fixture.body);
            fixture.data->qpos[0] = 0.7;
            fixture.data->qpos[2] = -0.4;
            mj_forward(fixture.model, fixture.data);
            const Eigen::Matrix3d rotationAfter = bodyRotation(*fixture.data, fixture.body);
            const Eigen::Matrix3d delta = rotationAfter * rotationBefore.transpose();

            wrenches = recall.computeWrenches(*fixture.model, *fixture.data);
            const Eigen::Vector3d expected = delta * storedForce;
            if (!vectorNear(wrenches[0].forceWorld, expected, 1e-7))
                return fail("surface-relative force did not rotate with the body frame");
            fixture.data->qpos[0] = 0.0;
            fixture.data->qpos[2] = 0.0;
            mj_forward(fixture.model, fixture.data);
        }

        // Erase and scale semantics.
        {
            ForceRecall recall;
            const int id = recall.store(*fixture.model, *fixture.data, fixture.body,
                                        fixture.geom, localPoint, storedForce,
                                        ForceReferenceFrame::WorldAbsolute);
            recall.setActive(id, true);
            if (!recall.erase(id))
                return fail("erase failed for existing id");
            if (!recall.computeWrenches(*fixture.model, *fixture.data).empty())
                return fail("erased entry still produced a wrench");
            if (recall.erase(id))
                return fail("erase succeeded twice for the same id");
        }

        // captureInteraction grabs the live Push force of an interactor.
        {
            ForceInteractor interactor;
            interactor.setMode(InteractionMode::Push);
            PickResult pick;
            pick.body = fixture.body;
            pick.geom = fixture.geom;
            pick.localPoint = localPoint;
            pick.worldPoint = bodyPointWorld(*fixture.data, fixture.body, localPoint);
            if (!interactor.begin(pick, pick.worldPoint, Eigen::Vector3d::UnitX(), 0.0))
                return fail("begin failed for capture test");
            const Eigen::Vector3d stroke(0.0, 0.10, 0.0);
            interactor.updatePointerOnPlane(pick.worldPoint + stroke);
            InteractionWrench wrench;
            if (!interactor.computeWrench(*fixture.model, *fixture.data, 0.001, 0.001, wrench))
                return fail("push interaction produced no wrench");

            ForceRecall recall;
            const int id = recall.captureInteraction(*fixture.model, *fixture.data,
                                                     interactor,
                                                     ForceReferenceFrame::WorldAbsolute);
            if (id < 0)
                return fail("captureInteraction rejected a live push force");
            recall.setActive(id, true);
            const std::vector<InteractionWrench> wrenches =
                recall.computeWrenches(*fixture.model, *fixture.data);
            if (wrenches.size() != 1 ||
                !vectorNear(wrenches[0].forceWorld, wrench.forceWorld, 1e-9))
                return fail("captured force does not match the interaction force");
            if (!vectorNear(wrenches[0].pointWorld, wrench.pointWorld, 1e-9))
                return fail("captured point does not match the interaction point");
        }
    } catch (const std::exception& e) {
        std::cerr << "FAIL: exception: " << e.what() << '\n';
        return 1;
    }

    std::cout << "force recall: ok\n";
    return 0;
}
