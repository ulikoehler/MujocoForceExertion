#include "mujoco_force_exertion/force_interactor.hpp"

#include <algorithm>
#include <cmath>

namespace mujoco_force_exertion {
namespace {
constexpr double kPi = 3.14159265358979323846;

Eigen::Vector3d bodyPointWorld(const mjData& data,
                               int body,
                               const Eigen::Vector3d& localPoint) {
    mjtNum rotated[3];
    mju_mulMatVec(rotated, data.xmat + 9 * body, localPoint.data(), 3, 3);
    return {data.xpos[3 * body] + rotated[0],
            data.xpos[3 * body + 1] + rotated[1],
            data.xpos[3 * body + 2] + rotated[2]};
}

Eigen::Vector3d bodyOriginWorld(const mjData& data, int body) {
    return {data.xpos[3 * body], data.xpos[3 * body + 1], data.xpos[3 * body + 2]};
}

Eigen::Vector3d bodyComWorld(const mjData& data, int body) {
    return {data.xipos[3 * body], data.xipos[3 * body + 1], data.xipos[3 * body + 2]};
}

Eigen::Vector3d capped(const Eigen::Vector3d& force, double maxNorm) {
    const double n = force.norm();
    if (n > maxNorm && n > 1e-12)
        return force * (maxNorm / n);
    return force;
}
} // namespace

const char* interactionModeName(InteractionMode mode) {
    switch (mode) {
    case InteractionMode::Drag: return "Drag";
    case InteractionMode::Push: return "Push";
    case InteractionMode::Kick: return "Kick";
    case InteractionMode::Hold: return "Hold";
    }
    return "Unknown";
}

const char* holdBehaviorName(HoldBehavior behavior) {
    switch (behavior) {
    case HoldBehavior::LatchedForce: return "latched force";
    case HoldBehavior::PositionTarget: return "position target";
    }
    return "Unknown";
}

const char* interactionPhaseName(InteractionPhase phase) {
    switch (phase) {
    case InteractionPhase::Idle: return "Idle";
    case InteractionPhase::PointerCapture: return "PointerCapture";
    case InteractionPhase::LatchedHold: return "LatchedHold";
    case InteractionPhase::KickPulse: return "KickPulse";
    }
    return "Unknown";
}

bool ForceInteractor::begin(const PickResult& pick,
                            const Eigen::Vector3d& initialPlanePoint,
                            const Eigen::Vector3d& viewForward,
                            double /*time*/) {
    if (!pick.valid())
        return false;
    selection_.body = pick.body;
    selection_.geom = pick.geom;
    selection_.localPoint = pick.localPoint;
    grabWorld_ = pick.worldPoint;
    planeReference_ = initialPlanePoint;
    viewForward_ = viewForward.norm() > 1e-12 ? viewForward.normalized()
                                               : Eigen::Vector3d::UnitX();
    planeDisplacement_.setZero();
    commandDisplacement_.setZero();
    latchedTargetWorld_.setZero();
    latchedForceWorld_.setZero();
    kickCommand_.setZero();
    depthOffset_ = 0.0;
    captureMode_ = mode_;
    phase_ = InteractionPhase::PointerCapture;
    hasPreviousAttach_ = false;
    attachVelocityWorld_.setZero();
    snapshot_ = InteractionSnapshot{};
    snapshot_.visible = true;
    snapshot_.mode = captureMode_;
    snapshot_.phase = phase_;
    snapshot_.body = selection_.body;
    snapshot_.geom = selection_.geom;
    snapshot_.grabWorld = grabWorld_;
    snapshot_.commandEndWorld = grabWorld_;
    snapshot_.targetWorld = grabWorld_;
    return true;
}

void ForceInteractor::updatePointerOnPlane(const Eigen::Vector3d& planePoint) {
    if (phase_ != InteractionPhase::PointerCapture)
        return;
    planeDisplacement_ = planePoint - planeReference_;
    commandDisplacement_ = planeDisplacement_ + depthOffset_ * viewForward_;
}

void ForceInteractor::adjustDepth(double meters) {
    if (phase_ != InteractionPhase::PointerCapture)
        return;
    depthOffset_ += meters;
    commandDisplacement_ = planeDisplacement_ + depthOffset_ * viewForward_;
}

void ForceInteractor::end(double time) {
    if (phase_ != InteractionPhase::PointerCapture)
        return;

    switch (captureMode_) {
    case InteractionMode::Drag:
    case InteractionMode::Push:
        clearSelection();
        break;
    case InteractionMode::Kick:
        if (commandDisplacement_.norm() > 1e-5) {
            kickCommand_ = commandDisplacement_;
            kickStartTime_ = time;
            phase_ = InteractionPhase::KickPulse;
        } else {
            clearSelection();
        }
        break;
    case InteractionMode::Hold:
        // Even a zero-length stroke is meaningful in Hold mode: depending on
        // the selected behavior it either pins the clicked point or latches a
        // (possibly zero) sustained force.
        latchedTargetWorld_ = grabWorld_ + commandDisplacement_;
        latchedForceWorld_ = settings.holdForceGain * commandDisplacement_;
        phase_ = InteractionPhase::LatchedHold;
        break;
    }
}

void ForceInteractor::cancel() {
    clearSelection();
}

void ForceInteractor::clearSelection() {
    phase_ = InteractionPhase::Idle;
    selection_ = Selection{};
    planeDisplacement_.setZero();
    commandDisplacement_.setZero();
    latchedTargetWorld_.setZero();
    latchedForceWorld_.setZero();
    kickCommand_.setZero();
    depthOffset_ = 0.0;
    hasPreviousAttach_ = false;
    attachVelocityWorld_.setZero();
    snapshot_ = InteractionSnapshot{};
}

bool ForceInteractor::computeWrench(const mjModel& model,
                                    const mjData& data,
                                    double time,
                                    double dt,
                                    InteractionWrench& wrench) {
    wrench = InteractionWrench{};
    if (!active() || selection_.body >= model.nbody) {
        snapshot_ = InteractionSnapshot{};
        return false;
    }

    const int body = selection_.body;
    const Eigen::Vector3d attachWorld = bodyPointWorld(data, body, selection_.localPoint);
    const Eigen::Vector3d bodyCom = bodyComWorld(data, body);
    if (hasPreviousAttach_ && dt > 1e-12)
        attachVelocityWorld_ = (attachWorld - previousAttachWorld_) / dt;
    else
        attachVelocityWorld_.setZero();
    previousAttachWorld_ = attachWorld;
    hasPreviousAttach_ = true;

    Eigen::Vector3d desiredForce = Eigen::Vector3d::Zero();
    Eigen::Vector3d targetWorld = grabWorld_ + commandDisplacement_;
    bool hasTarget = false;
    bool applyForce = false;
    Eigen::Vector3d kickImpulse = Eigen::Vector3d::Zero();

    if (phase_ == InteractionPhase::PointerCapture) {
        switch (captureMode_) {
        case InteractionMode::Drag:
            desiredForce = settings.dragStiffness * (targetWorld - attachWorld) -
                           settings.dragDamping * attachVelocityWorld_;
            hasTarget = true;
            applyForce = true;
            break;
        case InteractionMode::Push:
            desiredForce = settings.pushGain * commandDisplacement_;
            applyForce = true;
            break;
        case InteractionMode::Kick: {
            // Aiming preview only. Show the peak force that the currently
            // drawn stroke would produce, but do not apply it to the plant.
            kickImpulse = settings.kickImpulseGain * commandDisplacement_;
            const double impulseNorm = kickImpulse.norm();
            if (impulseNorm > 1e-12 && settings.kickDuration > 1e-9) {
                const double peak = impulseNorm * kPi / (2.0 * settings.kickDuration);
                desiredForce = kickImpulse.normalized() * peak;
            }
            applyForce = false;
            break;
        }
        case InteractionMode::Hold:
            if (settings.holdBehavior == HoldBehavior::PositionTarget) {
                desiredForce = settings.holdStiffness * (targetWorld - attachWorld) -
                               settings.holdDamping * attachVelocityWorld_;
                hasTarget = true;
            } else {
                desiredForce = settings.holdForceGain * commandDisplacement_;
            }
            applyForce = true;
            break;
        }
    } else if (phase_ == InteractionPhase::LatchedHold) {
        targetWorld = latchedTargetWorld_;
        if (settings.holdBehavior == HoldBehavior::PositionTarget) {
            desiredForce = settings.holdStiffness * (targetWorld - attachWorld) -
                           settings.holdDamping * attachVelocityWorld_;
            hasTarget = true;
        } else {
            desiredForce = latchedForceWorld_;
        }
        applyForce = true;
    } else if (phase_ == InteractionPhase::KickPulse) {
        const double duration = std::max(1e-9, settings.kickDuration);
        const double elapsed = time - kickStartTime_;
        if (elapsed >= duration) {
            clearSelection();
            return false;
        }
        kickImpulse = settings.kickImpulseGain * kickCommand_;
        const double impulseNorm = kickImpulse.norm();
        if (impulseNorm > 1e-12) {
            const double peak = impulseNorm * kPi / (2.0 * duration);
            const double envelope = std::sin(kPi * std::clamp(elapsed / duration, 0.0, 1.0));
            desiredForce = kickImpulse.normalized() * peak * envelope;
            applyForce = true;
        }
    }

    desiredForce = capped(desiredForce, settings.maxForce);
    const Eigen::Vector3d torqueWorld = (attachWorld - bodyCom).cross(desiredForce);

    updateSnapshotCommon(model, data, attachWorld, desiredForce, torqueWorld,
                         applyForce);
    snapshot_.targetWorld = targetWorld;
    snapshot_.hasTarget = hasTarget;
    snapshot_.commandEndWorld = grabWorld_ + commandDisplacement_;
    snapshot_.commandDisplacement = commandDisplacement_;
    snapshot_.depthOffset = depthOffset_;
    snapshot_.kickImpulse = kickImpulse;

    if (!applyForce)
        return false;

    wrench.body = body;
    wrench.pointWorld = attachWorld;
    wrench.forceWorld = desiredForce;
    wrench.torqueWorld = torqueWorld;
    return true;
}

void ForceInteractor::updateSnapshotCommon(const mjModel& /*model*/,
                                           const mjData& data,
                                           const Eigen::Vector3d& attachWorld,
                                           const Eigen::Vector3d& forceWorld,
                                           const Eigen::Vector3d& torqueWorld,
                                           bool wrenchActive) {
    snapshot_.visible = true;
    snapshot_.wrenchActive = wrenchActive;
    snapshot_.mode = captureMode_;
    snapshot_.phase = phase_;
    snapshot_.body = selection_.body;
    snapshot_.geom = selection_.geom;
    snapshot_.grabWorld = grabWorld_;
    snapshot_.attachWorld = attachWorld;
    snapshot_.bodyOriginWorld = bodyOriginWorld(data, selection_.body);
    snapshot_.bodyComWorld = bodyComWorld(data, selection_.body);
    snapshot_.forceWorld = forceWorld;
    snapshot_.torqueWorld = torqueWorld;
}

bool ForceInteractor::applyToMuJoCo(const mjModel& model,
                                    mjData& data,
                                    double time,
                                    double dt) {
    // The example owns all external force channels. Clearing both avoids an
    // accumulation of stale generalized forces when no interaction is active.
    mju_zero(data.xfrc_applied, 6 * model.nbody);
    mju_zero(data.qfrc_applied, model.nv);

    InteractionWrench wrench;
    if (!computeWrench(model, data, time, dt, wrench))
        return false;

    // mj_applyFT understands force application at an arbitrary world-space
    // point and embeds the induced moment in the point Jacobian. No extra
    // torque is passed; the snapshot moment is the moment induced by the same
    // point force about the body centre of mass.
    const mjtNum force[3] = {wrench.forceWorld.x(), wrench.forceWorld.y(), wrench.forceWorld.z()};
    const mjtNum point[3] = {wrench.pointWorld.x(), wrench.pointWorld.y(), wrench.pointWorld.z()};
    mj_applyFT(&model, &data, force, nullptr, point, wrench.body, data.qfrc_applied);
    return true;
}

} // namespace mujoco_force_exertion
