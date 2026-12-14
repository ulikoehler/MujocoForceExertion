#pragma once

#include "mujoco_force_exertion/camera_projection.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <mujoco/mujoco.h>

namespace mujoco_force_exertion {

enum class InteractionMode {
    Drag = 0,
    Push,
    Kick,
    Hold,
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

    // Kick maps the stroke to an impulse. The impulse is injected as a
    // half-sine force pulse whose peak follows from J and kickDuration.
    double kickImpulseGain = 45.0;     // N*s per metre of mouse stroke
    double kickDuration = 0.12;        // s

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

    bool hasPreviousAttach_ = false;
    Eigen::Vector3d previousAttachWorld_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d attachVelocityWorld_ = Eigen::Vector3d::Zero();

    InteractionSnapshot snapshot_;
};

} // namespace mujoco_force_exertion
