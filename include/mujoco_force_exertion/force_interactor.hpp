#pragma once

#include "mujoco_force_exertion/camera_projection.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <mujoco/mujoco.h>

#include <functional>
#include <limits>

namespace mujoco_force_exertion {

enum class InteractionMode {
    Drag = 0,
    Push,
    Kick,
    Hold,
    Twist,
};

enum class InteractionPhase {
    Idle = 0,
    PointerCapture,
    LatchedHold,
    KickPulse,
};

enum class HoldBehavior {
    /// Latch the final force vector when the button is released.
    LatchedForce = 0,
    /// Latch the final spring target position when the button is released.
    PositionTarget,
};

[[nodiscard]] const char* interactionModeName(InteractionMode mode);
[[nodiscard]] const char* interactionPhaseName(InteractionPhase phase);
[[nodiscard]] const char* holdBehaviorName(HoldBehavior behavior);

struct InteractionSettings {
    // Drag is always a virtual spring/damper coupling. Hold can either use
    // the same kind of target coupling or latch a direct sustained force.
    double dragStiffness = 700.0;      // N/m
    double dragDamping = 35.0;         // N/(m/s)
    double holdStiffness = 450.0;      // N/m
    double holdDamping = 30.0;         // N/(m/s)
    double holdForceGain = 180.0;      // N per metre of mouse stroke
    HoldBehavior holdBehavior = HoldBehavior::LatchedForce;

    // Push maps the world-space mouse stroke directly to a sustained force.
    double pushGain = 260.0;           // N per metre of mouse stroke

    // pushMaxDistance clamps the magnitude of the effective stroke before the
    // gain is applied: beyond that pushing distance the force stops growing.
    // pushDistanceScale, when set, is evaluated with the clamped stroke length
    // in metres and multiplies the push force, allowing arbitrary
    // distance-variable force laws (e.g. stiffening or softening pushes).
    double pushMaxDistance = std::numeric_limits<double>::infinity();
    std::function<double(double)> pushDistanceScale;

    // Kick maps the stroke to an impulse. The impulse is injected as a
    // half-sine force pulse whose peak follows from J and kickDuration.
    double kickImpulseGain = 45.0;     // N*s per metre of mouse stroke
    double kickDuration = 0.12;        // s

    // Twist virtually grips a cylindrical surface at the picked point and
    // turns it about the cylinder axis. The axis is estimated from the picked
    // geom's z axis in the body frame unless twistAxisOverrideEnabled is set,
    // in which case twistAxisLocalOverride (a unit vector in the body frame)
    // is used instead. The commanded mouse stroke is projected onto the
    // surface tangent; the resulting virtual twist angle drives a tangential
    // force of twistGain * angle at the gripped point.
    double twistGain = 90.0;           // N per radian of commanded twist
    // twistMaxAngle clamps the absolute commanded twist angle in radians: the
    // torque-producing force stops growing once the maximum turning angle is
    // reached. twistAngleScale, when set, is evaluated with the clamped signed
    // angle in radians and multiplies the twist force, allowing arbitrary
    // angle-variable force laws.
    double twistMaxAngle = std::numeric_limits<double>::infinity();
    std::function<double(double)> twistAngleScale;
    bool twistAxisOverrideEnabled = false;
    Eigen::Vector3d twistAxisLocalOverride = Eigen::Vector3d::UnitZ();

    double maxForce = 180.0;           // N
    double depthScrollStep = 0.035;    // m at camera distance 1 m
};

struct InteractionWrench {
    int body = -1;
    Eigen::Vector3d pointWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d forceWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d torqueWorld = Eigen::Vector3d::Zero();
};

struct InteractionSnapshot {
    bool visible = false;
    bool wrenchActive = false;
    InteractionMode mode = InteractionMode::Drag;
    InteractionPhase phase = InteractionPhase::Idle;
    int body = -1;
    int geom = -1;

    Eigen::Vector3d grabWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d attachWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d attachLocal = Eigen::Vector3d::Zero();
    Eigen::Vector3d bodyOriginWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d bodyComWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d targetWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d commandEndWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d commandDisplacement = Eigen::Vector3d::Zero();
    Eigen::Vector3d forceWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d torqueWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d kickImpulse = Eigen::Vector3d::Zero();
    double depthOffset = 0.0;
    bool hasTarget = false;

    // Twist-specific visualization/state export. twistAxisWorld passes through
    // twistAxisRefWorld; both are zero while no twist interaction is active.
    Eigen::Vector3d twistAxisWorld = Eigen::Vector3d::Zero();
    Eigen::Vector3d twistAxisRefWorld = Eigen::Vector3d::Zero();
    double twistAngle = 0.0;
    double twistRadius = 0.0;
};

/// Reusable mouse-space force interaction state machine. It deliberately does
/// not know about GLFW or ImGui: a viewer adapter supplies ray/plane world
/// positions, while this class owns the mode semantics and wrench generation.
///
/// Mode contract:
///  - Drag: while captured, a damped spring pulls the selected material point
///    toward the mouse-controlled 3D target.
///  - Push: while captured, the stroke vector is applied directly as a force.
///  - Kick: no force while aiming; release fires one finite half-sine impulse.
///  - Hold: while captured it either applies a stroke-proportional force or
///    behaves like a spring, depending on settings.holdBehavior; release
///    latches that force/target until cancel() is called.
///  - Twist: while captured, the stroke component tangential to the gripped
///    cylindrical surface is converted into a virtual twist angle about the
///    cylinder axis, producing a tangential turning force at the surface
///    point. Release ends the grip without latching.
class ForceInteractor {
public:
    InteractionSettings settings;

    [[nodiscard]] InteractionMode mode() const { return mode_; }
    void setMode(InteractionMode mode) { mode_ = mode; }

    bool begin(const PickResult& pick,
               const Eigen::Vector3d& initialPlanePoint,
               const Eigen::Vector3d& viewForward,
               double time);
    void updatePointerOnPlane(const Eigen::Vector3d& planePoint);
    void adjustDepth(double meters);
    void end(double time);
    void cancel();

    /// Compute the current interaction wrench. Besides returning whether a
    /// force should be applied this call updates the visualization snapshot.
    /// Kick aiming returns false because its force only exists after release.
    bool computeWrench(const mjModel& model,
                       const mjData& data,
                       double time,
                       double dt,
                       InteractionWrench& wrench);

    /// Convenience helper for clients that own all external-force channels. It
    /// clears xfrc_applied/qfrc_applied, evaluates the interaction and writes
    /// the exact arbitrary-point generalized force through mj_applyFT.
    bool applyToMuJoCo(const mjModel& model,
                       mjData& data,
                       double time,
                       double dt);

    [[nodiscard]] const InteractionSnapshot& snapshot() const { return snapshot_; }

private:
    struct Selection {
        int body = -1;
        int geom = -1;
        Eigen::Vector3d localPoint = Eigen::Vector3d::Zero();
    };

    [[nodiscard]] bool active() const {
        return phase_ != InteractionPhase::Idle && selection_.body > 0;
    }
    void clearSelection();
    void updateSnapshotCommon(const mjModel& model,
                              const mjData& data,
                              const Eigen::Vector3d& attachWorld,
                              const Eigen::Vector3d& forceWorld,
                              const Eigen::Vector3d& torqueWorld,
                              bool wrenchActive);

    InteractionMode mode_ = InteractionMode::Drag;
    InteractionMode captureMode_ = InteractionMode::Drag;
    InteractionPhase phase_ = InteractionPhase::Idle;
    Selection selection_;

    Eigen::Vector3d grabWorld_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d planeReference_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d viewForward_ = Eigen::Vector3d::UnitX();
    Eigen::Vector3d planeDisplacement_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d commandDisplacement_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d latchedTargetWorld_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d latchedForceWorld_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d kickCommand_ = Eigen::Vector3d::Zero();
    double depthOffset_ = 0.0;
    double kickStartTime_ = 0.0;

    // Twist grip geometry in the body frame, resolved lazily on the first
    // computeWrench call because begin() has no access to mjModel.
    bool twistGeometryResolved_ = false;
    Eigen::Vector3d twistAxisLocal_ = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d twistAxisRefLocal_ = Eigen::Vector3d::Zero();

    bool hasPreviousAttach_ = false;
    Eigen::Vector3d previousAttachWorld_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d attachVelocityWorld_ = Eigen::Vector3d::Zero();

    InteractionSnapshot snapshot_;
};

/// Accumulate a world-frame point wrench into data.qfrc_applied through
/// mj_applyFT. Unlike ForceInteractor::applyToMuJoCo this does not clear any
/// force channels, so several independent wrench sources (interaction, stored
/// force recall, user code) can be composed additively.
void accumulateWrenchInMuJoCo(const mjModel& model,
                              mjData& data,
                              const InteractionWrench& wrench);

} // namespace mujoco_force_exertion
