#include "mujoco_force_exertion/mass_attachment.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

namespace {
using namespace mujoco_force_exertion;

struct Fixture {
    mjModel* model = nullptr;
    mjData* data = nullptr;
    int body = -1;

    double mass0 = 0.0;
    Eigen::Vector3d ipos0 = Eigen::Vector3d::Zero();
    Eigen::Vector3d inertia0 = Eigen::Vector3d::Zero();
    Eigen::Quaterniond iquat0 = Eigen::Quaterniond::Identity();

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
        snapshotOriginal();
    }

    void snapshotOriginal() {
        mass0 = model->body_mass[body];
        for (int i = 0; i < 3; ++i) {
            ipos0[i] = model->body_ipos[3 * body + i];
            inertia0[i] = model->body_inertia[3 * body + i];
        }
        iquat0 = Eigen::Quaterniond(model->body_iquat[4 * body],
                                    model->body_iquat[4 * body + 1],
                                    model->body_iquat[4 * body + 2],
                                    model->body_iquat[4 * body + 3]);
    }

    bool originalRestored(double tol) const {
        if (std::abs(model->body_mass[body] - mass0) > tol)
            return false;
        for (int i = 0; i < 3; ++i) {
            if (std::abs(model->body_ipos[3 * body + i] - ipos0[i]) > tol)
                return false;
            if (std::abs(model->body_inertia[3 * body + i] - inertia0[i]) > tol)
                return false;
        }
        const Eigen::Quaterniond q(model->body_iquat[4 * body],
                                   model->body_iquat[4 * body + 1],
                                   model->body_iquat[4 * body + 2],
                                   model->body_iquat[4 * body + 3]);
        return std::abs(std::abs(q.dot(iquat0)) - 1.0) <= tol;
    }

    ~Fixture() {
        mj_deleteData(data);
        mj_deleteModel(model);
    }
};

bool near(double a, double b, double tol) {
    return std::abs(a - b) <= tol;
}

int fail(const char* message) {
    std::cerr << "FAIL: " << message << '\n';
    return 1;
}
} // namespace

int main() {
    try {
        Fixture fixture;
        MassAttachmentManager manager;
        const double sphereMass = 0.8;
        const double sphereRadius = 0.03;

        // Attaching exactly at the centre of mass with no normal offset must
        // not move the COM and must add only the sphere's own isotropic
        // inertia (2/5 m r^2) because the parallel-axis term vanishes.
        {
            const Eigen::Vector3d comLocal = fixture.ipos0;
            const int id = manager.attach(*fixture.model, *fixture.data, fixture.body,
                                          comLocal, Eigen::Vector3d::Zero(),
                                          sphereMass, sphereRadius);
            if (id < 0)
                return fail("attach at COM rejected");
            if (!near(fixture.model->body_mass[fixture.body],
                      fixture.mass0 + sphereMass, 1e-12))
                return fail("body mass did not increase by the sphere mass");
            for (int i = 0; i < 3; ++i) {
                if (!near(fixture.model->body_ipos[3 * fixture.body + i],
                          fixture.ipos0[i], 1e-12))
                    return fail("COM moved although the sphere sits at the COM");
            }
            // The re-diagonalized principal inertia may permute the axes, so
            // compare the sorted inertia values instead of raw diagonal order.
            Eigen::Vector3d expectedInertia =
                fixture.inertia0.array() +
                2.0 / 5.0 * sphereMass * sphereRadius * sphereRadius;
            Eigen::Vector3d actualInertia(fixture.model->body_inertia[3 * fixture.body],
                                          fixture.model->body_inertia[3 * fixture.body + 1],
                                          fixture.model->body_inertia[3 * fixture.body + 2]);
            std::sort(expectedInertia.data(), expectedInertia.data() + 3);
            std::sort(actualInertia.data(), actualInertia.data() + 3);
            if ((expectedInertia - actualInertia).norm() > 1e-12)
                return fail("isotropic inertia increment at the COM is incorrect");
            if (!manager.remove(*fixture.model, *fixture.data, id))
                return fail("remove failed");
            if (!fixture.originalRestored(1e-14))
                return fail("removal did not restore the original inertia exactly");
        }

        // Off-centre attachment: the COM must move toward the sphere and the
        // gravity bias torque must change once the mass distribution changes.
        {
            Eigen::VectorXd biasBefore(fixture.model->nv);
            mj_forward(fixture.model, fixture.data);
            for (int i = 0; i < fixture.model->nv; ++i)
                biasBefore[i] = fixture.data->qfrc_bias[i];

            const Eigen::Vector3d offCenter = fixture.ipos0 + Eigen::Vector3d(0.06, 0.0, 0.0);
            const int id = manager.attach(*fixture.model, *fixture.data, fixture.body,
                                          offCenter, Eigen::Vector3d::Zero(),
                                          sphereMass, sphereRadius);
            if (id < 0)
                return fail("off-centre attach rejected");

            const double expectedComX =
                (fixture.mass0 * fixture.ipos0.x() + sphereMass * offCenter.x()) /
                (fixture.mass0 + sphereMass);
            if (!near(fixture.model->body_ipos[3 * fixture.body], expectedComX, 1e-10))
                return fail("combined COM does not match the mass-weighted average");

            mj_forward(fixture.model, fixture.data);
            double biasDiff = 0.0;
            for (int i = 0; i < fixture.model->nv; ++i)
                biasDiff = std::max(biasDiff,
                                    std::abs(fixture.data->qfrc_bias[i] - biasBefore[i]));
            if (biasDiff < 1e-6)
                return fail("gravity bias torque did not change after attaching mass");

            // The model must remain simulatable after the inertial edit.
            for (int step = 0; step < 50; ++step)
                mj_step(fixture.model, fixture.data);
            if (!std::isfinite(fixture.data->qpos[0]))
                return fail("simulation became non-finite after mass attachment");

            // A second sphere on the same body, then partial and full removal.
            const int id2 = manager.attach(*fixture.model, *fixture.data, fixture.body,
                                           fixture.ipos0, Eigen::Vector3d::Zero(),
                                           0.4, 0.02);
            if (id2 < 0)
                return fail("second attach rejected");
            if (!near(manager.totalAttachedMass(), sphereMass + 0.4, 1e-12))
                return fail("totalAttachedMass is wrong");
            manager.remove(*fixture.model, *fixture.data, id);
            if (!near(manager.totalAttachedMass(), 0.4, 1e-12))
                return fail("totalAttachedMass after partial removal is wrong");
            manager.remove(*fixture.model, *fixture.data, id2);
            if (!fixture.originalRestored(1e-12))
                return fail("full removal did not restore the original body inertia");
            if (!manager.attachments().empty())
                return fail("attachments list not empty after removal");
        }

        // clear() must restore everything as well, and mj_setConst must have
        // propagated the mass into subtree quantities while attached.
        {
            const double rootSubtreeBefore = fixture.model->body_subtreemass[1];
            const int id = manager.attach(*fixture.model, *fixture.data, fixture.body,
                                          fixture.ipos0, Eigen::Vector3d::Zero(),
                                          sphereMass, sphereRadius);
            if (!near(fixture.model->body_subtreemass[fixture.body],
                      fixture.mass0 + sphereMass, 1e-10))
                return fail("mj_setConst did not update the body subtree mass");
            if (!near(fixture.model->body_subtreemass[1],
                      rootSubtreeBefore + sphereMass, 1e-10))
                return fail("mj_setConst did not propagate mass into ancestor subtree mass");
            manager.clear(*fixture.model, *fixture.data);
            (void)id;
            if (!fixture.originalRestored(1e-14))
                return fail("clear did not restore the original inertia");
            if (!near(fixture.model->body_subtreemass[1], rootSubtreeBefore, 1e-12))
                return fail("subtree mass not restored after clear");
        }

        // Invalid input must be rejected without touching the model.
        if (manager.attach(*fixture.model, *fixture.data, 0, fixture.ipos0,
                           Eigen::Vector3d::Zero(), sphereMass, sphereRadius) >= 0)
            return fail("attach on the worldbody was accepted");
        if (manager.attach(*fixture.model, *fixture.data, fixture.body, fixture.ipos0,
                           Eigen::Vector3d::Zero(), -1.0, sphereRadius) >= 0)
            return fail("negative mass was accepted");
    } catch (const std::exception& e) {
        std::cerr << "FAIL: exception: " << e.what() << '\n';
        return 1;
    }

    std::cout << "mass attachment: ok\n";
    return 0;
}
