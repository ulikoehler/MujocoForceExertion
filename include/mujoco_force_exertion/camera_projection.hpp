#pragma once

#include <Eigen/Core>
#include <mujoco/mujoco.h>

#include <optional>

namespace mujoco_force_exertion {

struct Viewport {
    int windowWidth = 1;
    int windowHeight = 1;
    int framebufferWidth = 1;
    int framebufferHeight = 1;
};

struct CameraRay {
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Vector3d direction = Eigen::Vector3d::UnitX();
};

struct PickResult {
    int body = -1;
    int geom = -1;
    Eigen::Vector3d worldPoint = Eigen::Vector3d::Zero();
    Eigen::Vector3d localPoint = Eigen::Vector3d::Zero();

    [[nodiscard]] bool valid() const { return body > 0; }
};

/// Perspective-correct conversion between 2D window coordinates and 3D world
/// rays. Cursor positions are supplied in GLFW window coordinates, while all
/// projection arithmetic happens in framebuffer pixels. This makes the mapping
/// correct on high-DPI displays where the two coordinate systems differ.
class CameraProjection {
public:
    CameraProjection(const mjModel& model,
                     const mjData* data,
                     const mjvCamera& camera,
                     const Viewport& viewport);

    [[nodiscard]] Eigen::Vector2d windowToFramebuffer(double x, double y) const;
    [[nodiscard]] CameraRay rayFromWindow(double x, double y) const;
    [[nodiscard]] Eigen::Vector3d rayDirectionThroughWindow(double x, double y) const;
    [[nodiscard]] std::optional<Eigen::Vector3d> worldOnPlaneThroughWindow(
        double x, double y,
        const Eigen::Vector3d& planePoint,
        const Eigen::Vector3d& planeNormal) const;
    [[nodiscard]] Eigen::Vector2d worldToWindow(const Eigen::Vector3d& point) const;
    [[nodiscard]] double metersPerPixelAt(const Eigen::Vector3d& point) const;

    [[nodiscard]] const Eigen::Vector3d& position() const { return position_; }
    [[nodiscard]] const Eigen::Vector3d& forward() const { return forward_; }
    [[nodiscard]] const Eigen::Vector3d& up() const { return up_; }
    [[nodiscard]] const Eigen::Vector3d& right() const { return right_; }
    [[nodiscard]] const Viewport& viewport() const { return viewport_; }

private:
    Viewport viewport_;
    double fovyRadians = 45.0 * 3.14159265358979323846 / 180.0;
    double orthographicHeight = 45.0;
    bool orthographic = false;
    Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d forward_ = Eigen::Vector3d::UnitX();
    Eigen::Vector3d up_ = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d right_ = Eigen::Vector3d::UnitY();
};

/// Select the geometry under a mouse cursor. The returned local point is in
/// the selected MuJoCo body frame and can be used directly by ForceInteractor.
[[nodiscard]] PickResult pickBodyAtWindow(const mjModel& model,
                                           const mjData& data,
                                           const mjvOption& option,
                                           const mjvScene& scene,
                                           const CameraProjection& projection,
                                           double windowX,
                                           double windowY);

} // namespace mujoco_force_exertion
