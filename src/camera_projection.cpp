#include "mujoco_force_exertion/camera_projection.hpp"

#include <algorithm>
#include <cmath>

namespace mujoco_force_exertion {
namespace {
constexpr double kPi = 3.14159265358979323846;

Eigen::Vector3d normalizedOr(const Eigen::Vector3d& v, const Eigen::Vector3d& fallback) {
    const double n = v.norm();
    return n > 1e-12 ? v / n : fallback;
}
} // namespace

CameraProjection::CameraProjection(const mjModel& model,
                                   const mjData* data,
                                   const mjvCamera& camera,
                                   const Viewport& viewport)
    : viewport_(viewport) {
    viewport_.windowWidth = std::max(1, viewport_.windowWidth);
    viewport_.windowHeight = std::max(1, viewport_.windowHeight);
    viewport_.framebufferWidth = std::max(1, viewport_.framebufferWidth);
    viewport_.framebufferHeight = std::max(1, viewport_.framebufferHeight);

    double fovy = model.vis.global.fovy;
    if (camera.type == mjCAMERA_FIXED && camera.fixedcamid >= 0 &&
        camera.fixedcamid < model.ncam) {
        fovy = model.cam_fovy[camera.fixedcamid];
        orthographic = model.cam_projection[camera.fixedcamid] == mjPROJ_ORTHOGRAPHIC;
    } else {
        orthographic = camera.orthographic != 0;
    }
    if (fovy > 1e-6) {
        fovyRadians = static_cast<double>(fovy) * kPi / 180.0;
        orthographicHeight = static_cast<double>(fovy);
    }

    if (data != nullptr) {
        mjtNum pos[3], fwd[3], up[3], right[3];
        mjv_cameraFrame(pos, fwd, up, right, data, &camera);
        position_ = Eigen::Vector3d(pos[0], pos[1], pos[2]);
        forward_ = normalizedOr(Eigen::Vector3d(fwd[0], fwd[1], fwd[2]),
                                Eigen::Vector3d::UnitX());
        up_ = normalizedOr(Eigen::Vector3d(up[0], up[1], up[2]),
                           Eigen::Vector3d::UnitZ());
        right_ = normalizedOr(Eigen::Vector3d(right[0], right[1], right[2]),
                              Eigen::Vector3d::UnitY());
        return;
    }

    // Free-camera fallback matching mjv_cameraFrame exactly. This is useful
    // in unit tests without an mjData object.
    const double az = camera.azimuth * kPi / 180.0;
    const double el = camera.elevation * kPi / 180.0;
    const double ca = std::cos(az), sa = std::sin(az);
    const double ce = std::cos(el), se = std::sin(el);
    forward_ = Eigen::Vector3d(ce * ca, ce * sa, se);
    up_ = Eigen::Vector3d(-se * ca, -se * sa, ce);
    right_ = Eigen::Vector3d(sa, -ca, 0.0);
    position_ = Eigen::Vector3d(camera.lookat[0], camera.lookat[1], camera.lookat[2]) -
                camera.distance * forward_;
}

Eigen::Vector2d CameraProjection::windowToFramebuffer(double x, double y) const {
    return {
        x * static_cast<double>(viewport_.framebufferWidth) /
            static_cast<double>(viewport_.windowWidth),
        y * static_cast<double>(viewport_.framebufferHeight) /
            static_cast<double>(viewport_.windowHeight),
    };
}

CameraRay CameraProjection::rayFromWindow(double x, double y) const {
    const Eigen::Vector2d fb = windowToFramebuffer(x, y);
    const double fw = static_cast<double>(viewport_.framebufferWidth);
    const double fh = static_cast<double>(viewport_.framebufferHeight);
    const double aspect = fw / fh;

    // OpenGL-style normalized camera coordinates. y is inverted because
    // window coordinates grow downward while camera up points upward.
    if (orthographic) {
        const double halfHeight = 0.5 * orthographicHeight;
        const double nx = (fb.x() / fw - 0.5) * 2.0 * aspect * halfHeight;
        const double ny = (0.5 - fb.y() / fh) * 2.0 * halfHeight;
        return {position_ + nx * right_ + ny * up_, forward_};
    }

    const double tanHalfY = std::tan(0.5 * fovyRadians);
    const double nx = (fb.x() / fw - 0.5) * 2.0 * aspect * tanHalfY;
    const double ny = (0.5 - fb.y() / fh) * 2.0 * tanHalfY;
    return {position_, (forward_ + nx * right_ + ny * up_).normalized()};
}

Eigen::Vector3d CameraProjection::rayDirectionThroughWindow(double x, double y) const {
    return rayFromWindow(x, y).direction;
}

std::optional<Eigen::Vector3d> CameraProjection::worldOnPlaneThroughWindow(
    double x, double y,
    const Eigen::Vector3d& planePoint,
    const Eigen::Vector3d& planeNormal) const {
    const Eigen::Vector3d n = planeNormal.normalized();
    const CameraRay ray = rayFromWindow(x, y);
    const double denominator = ray.direction.dot(n);
    if (std::abs(denominator) < 1e-10)
        return std::nullopt;
    const double distance = (planePoint - ray.origin).dot(n) / denominator;
    if (!std::isfinite(distance) || distance < 0.0)
        return std::nullopt;
    return ray.origin + distance * ray.direction;
}

Eigen::Vector2d CameraProjection::worldToWindow(const Eigen::Vector3d& point) const {
    const Eigen::Vector3d v = point - position_;
    const double z = v.dot(forward_);
    const double xc = v.dot(right_);
    const double yc = v.dot(up_);
    const double fw = static_cast<double>(viewport_.framebufferWidth);
    const double fh = static_cast<double>(viewport_.framebufferHeight);
    const double aspect = fw / fh;
    const double tanHalfY = std::tan(0.5 * fovyRadians);

    double xfb = 0.0;
    double yfb = 0.0;
    if (orthographic) {
        const double halfHeight = 0.5 * orthographicHeight;
        xfb = (0.5 + xc / (2.0 * aspect * halfHeight)) * fw;
        yfb = (0.5 - yc / (2.0 * halfHeight)) * fh;
    } else {
        xfb = (0.5 + (xc / z) / (2.0 * aspect * tanHalfY)) * fw;
        yfb = (0.5 - (yc / z) / (2.0 * tanHalfY)) * fh;
    }
    return {
        xfb * static_cast<double>(viewport_.windowWidth) / fw,
        yfb * static_cast<double>(viewport_.windowHeight) / fh,
    };
}

double CameraProjection::metersPerPixelAt(const Eigen::Vector3d& point) const {
    if (orthographic)
        return orthographicHeight / static_cast<double>(viewport_.framebufferHeight);
    const double depth = std::max(1e-6, (point - position_).dot(forward_));
    const double worldHeight =
        2.0 * depth * std::tan(0.5 * fovyRadians);
    return worldHeight / static_cast<double>(viewport_.framebufferHeight);
}

PickResult pickBodyAtWindow(const mjModel& model,
                            const mjData& data,
                            const mjvOption& option,
                            const mjvScene& scene,
                            const CameraProjection& projection,
                            double windowX,
                            double windowY) {
    PickResult result;
    const Eigen::Vector2d fb = projection.windowToFramebuffer(windowX, windowY);
    const double fw = static_cast<double>(projection.viewport().framebufferWidth);
    const double fh = static_cast<double>(projection.viewport().framebufferHeight);
    const double relx = fb.x() / fw;
    const double rely = (fh - fb.y()) / fh;

    mjtNum selpnt[3] = {0.0, 0.0, 0.0};
    int geomid[1] = {-1};
    int flexid[1] = {-1};
    int skinid[1] = {-1};
    const int body = mjv_select(&model, &data, &option, fw / fh, relx, rely,
                                &scene, selpnt, geomid, flexid, skinid);
    if (body <= 0)
        return result;

    result.body = body;
    result.geom = geomid[0];
    result.worldPoint = Eigen::Vector3d(selpnt[0], selpnt[1], selpnt[2]);

    mjtNum rel[3];
    mju_sub3(rel, selpnt, data.xpos + 3 * body);
    mjtNum local[3];
    mju_mulMatTVec(local, data.xmat + 9 * body, rel, 3, 3);
    result.localPoint = Eigen::Vector3d(local[0], local[1], local[2]);
    return result;
}

} // namespace mujoco_force_exertion
