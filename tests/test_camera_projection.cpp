#include "mujoco_force_exertion/camera_projection.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <iostream>

namespace {
using mujoco_force_exertion::CameraProjection;
using mujoco_force_exertion::Viewport;

bool near(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double tol) {
    return (a - b).norm() < tol;
}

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

    mjvCamera camera;
    mjv_defaultCamera(&camera);
    camera.azimuth = 95.0;
    camera.elevation = -18.0;
    camera.distance = 1.9;
    camera.lookat[0] = 0.35;
    camera.lookat[1] = 0.05;
    camera.lookat[2] = 0.45;

    // Deliberately use a 2x framebuffer/window ratio to exercise the high-DPI
    // coordinate conversion rather than accidentally assuming ratio one.
    Viewport viewport{1000, 500, 2000, 1000};
    CameraProjection projection(*model, data, camera, viewport);

    if (std::abs(projection.forward().norm() - 1.0) > 1e-10 ||
        std::abs(projection.right().norm() - 1.0) > 1e-10 ||
        std::abs(projection.up().norm() - 1.0) > 1e-10)
        return fail("camera basis is not normalized");
    if (std::abs(projection.forward().dot(projection.right())) > 1e-9 ||
        std::abs(projection.forward().dot(projection.up())) > 1e-9)
        return fail("camera basis is not orthogonal");

    CameraProjection dataFreeFallback(*model, nullptr, camera, viewport);
    if (!near(dataFreeFallback.position(), projection.position(), 1e-12) ||
        !near(dataFreeFallback.forward(), projection.forward(), 1e-12) ||
        !near(dataFreeFallback.up(), projection.up(), 1e-12) ||
        !near(dataFreeFallback.right(), projection.right(), 1e-12))
        return fail("manual free-camera frame does not match mjv_cameraFrame");

    const Eigen::Vector3d point = projection.position() + 1.3 * projection.forward() +
                                  0.11 * projection.right() - 0.07 * projection.up();
    const Eigen::Vector2d window = projection.worldToWindow(point);
    const Eigen::Vector3d ray = projection.rayDirectionThroughWindow(window.x(), window.y());
    const Eigen::Vector3d expectedRay = (point - projection.position()).normalized();
    if (!near(ray, expectedRay, 2e-10))
        return fail("worldToWindow/rayThroughWindow are not inverse-consistent");

    const auto hit = projection.worldOnPlaneThroughWindow(
        window.x(), window.y(), point, projection.forward());
    if (!hit || !near(*hit, point, 2e-10))
        return fail("ray/plane intersection does not reconstruct the source point");

    const Eigen::Vector2d centerWindow(viewport.windowWidth * 0.5,
                                       viewport.windowHeight * 0.5);
    const Eigen::Vector2d shiftedWindow = centerWindow + Eigen::Vector2d(173.0, -91.0);
    const Eigen::Vector3d planeCenter = projection.position() + 1.4 * projection.forward();
    const auto centerHit = projection.worldOnPlaneThroughWindow(
        centerWindow.x(), centerWindow.y(), planeCenter, projection.forward());
    const auto shiftedHit = projection.worldOnPlaneThroughWindow(
        shiftedWindow.x(), shiftedWindow.y(), planeCenter, projection.forward());
    if (!centerHit || !shiftedHit)
        return fail("shifted ray/plane intersections failed");
    const double depthLeak = std::abs(((*shiftedHit - *centerHit).normalized())
                                          .dot(projection.forward()));
    if (!std::isfinite(depthLeak) || depthLeak > 1e-8)
        return fail("screen-plane mouse displacement leaks into the depth coordinate");


    // Validate against MuJoCo's own selection raycast, not just against our
    // inverse-projection algebra. The projected center of link7 must select a
    // robot body and the selected surface point must lie on the same camera
    // ray. This catches forward/up/right sign mistakes and high-DPI scaling
    // mistakes that an algebra-only round trip cannot detect.
    mjvOption option;
    mjv_defaultOption(&option);
    mjvScene scene{};
    mjv_makeScene(model, &scene, 1000);
    mjv_updateScene(model, data, &option, nullptr, &camera, mjCAT_ALL, &scene);

    const int link7 = mj_name2id(model, mjOBJ_BODY, "fr3_link7");
    if (link7 < 0)
        return fail("fr3_link7 body missing");
    const Eigen::Vector3d link7Center(data->xpos[3 * link7],
                                      data->xpos[3 * link7 + 1],
                                      data->xpos[3 * link7 + 2]);
    const Eigen::Vector2d robotWindow = projection.worldToWindow(link7Center);
    const auto pick = mujoco_force_exertion::pickBodyAtWindow(
        *model, *data, option, scene, projection, robotWindow.x(), robotWindow.y());
    if (!pick.valid())
        return fail("mjv_select found no robot geometry at the projected link center");
    const Eigen::Vector3d selectionRay =
        (pick.worldPoint - projection.position()).normalized();
    const Eigen::Vector3d projectedRay =
        projection.rayDirectionThroughWindow(robotWindow.x(), robotWindow.y());
    if (!near(selectionRay, projectedRay, 2e-8))
        return fail("MuJoCo selection point does not lie on the projected camera ray");

    // Orthographic cameras use a pixel-dependent ray origin rather than a
    // pixel-dependent direction. Validate that branch algebraically and with
    // MuJoCo's own raycast as well.
    model->vis.global.fovy = 1.4;  // in orthographic mode: viewport height in metres
    camera.orthographic = 1;
    CameraProjection orthoProjection(*model, data, camera, viewport);
    const Eigen::Vector3d orthoPoint = orthoProjection.position() +
        1.2 * orthoProjection.forward() + 0.17 * orthoProjection.right() -
        0.09 * orthoProjection.up();
    const Eigen::Vector2d orthoWindow = orthoProjection.worldToWindow(orthoPoint);
    const auto orthoRay = orthoProjection.rayFromWindow(orthoWindow.x(), orthoWindow.y());
    if (!near((orthoPoint - orthoRay.origin).dot(orthoProjection.right()) * orthoProjection.right() +
              (orthoPoint - orthoRay.origin).dot(orthoProjection.up()) * orthoProjection.up(),
              Eigen::Vector3d::Zero(), 2e-10))
        return fail("orthographic worldToWindow/rayFromWindow are not inverse-consistent");
    if (!near(orthoRay.direction, orthoProjection.forward(), 1e-12))
        return fail("orthographic ray direction is not camera forward");
    mjv_updateScene(model, data, &option, nullptr, &camera, mjCAT_ALL, &scene);
    const Eigen::Vector2d orthoBodyWindow = orthoProjection.worldToWindow(link7Center);
    const auto orthoPick = mujoco_force_exertion::pickBodyAtWindow(
        *model, *data, option, scene, orthoProjection,
        orthoBodyWindow.x(), orthoBodyWindow.y());
    if (!orthoPick.valid())
        return fail("orthographic mjv_select found no robot geometry");
    mjv_freeScene(&scene);

    mj_deleteData(data);
    mj_deleteModel(model);
    std::cout << "camera projection: ok\n";
    return 0;
}
