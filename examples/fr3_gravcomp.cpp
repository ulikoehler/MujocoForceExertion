// Graphical FR3 gravity-compensation example for the reusable MuJoCo force
// interaction library. The viewer input/camera ownership pattern is inspired
// by TetherRobotControl's tools/mujoco_viz.cpp, but the interaction state
// machine itself lives in mujoco_force_exertion and is viewer-independent.

#include "mujoco_force_exertion/camera_projection.hpp"
#include "mujoco_force_exertion/force_interactor.hpp"
#include "mujoco_force_exertion/force_recall.hpp"
#include "mujoco_force_exertion/force_visualizer.hpp"
#include "mujoco_force_exertion/fr3_pinocchio.hpp"
#include "mujoco_force_exertion/mass_attachment.hpp"
#include "mujoco_force_exertion/pinocchio_gravity_compensator.hpp"
#include "mujoco_force_exertion/surface_utils.hpp"

#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <GL/gl.h>
#include "imgui.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl2.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef MFE_WITH_EGL
#include <EGL/egl.h>
#include <EGL/eglext.h>
#endif

namespace {

using namespace mujoco_force_exertion;

constexpr double kPi = 3.14159265358979323846;

struct App {
    mjModel* model = nullptr;
    mjData* data = nullptr;

    mjvCamera camera{};
    mjvOption option{};
    mjvScene scene{};
    mjrContext context{};
    int modelSceneGeomCount = 0;

    PinocchioGravityCompensator compensator{makeFr3PinocchioModel()};
    ForceInteractor interactor;
    ForceRecall recall;
    MassAttachmentManager massAttachments;
    ForceVisualizationSettings forceVizSettings;

    // GUI state for the extended tools: recall capture frame, mass-sphere
    // parameters, and whether the next left-click glues on a mass sphere
    // instead of starting a force interaction.
    int recallFrameSelection = static_cast<int>(ForceReferenceFrame::WorldAbsolute);
    bool armMassAttach = false;
    double massSphereMass = 0.5;
    double massSphereRadius = 0.03;
    bool limitPushDistance = false;
    double pushMaxDistance = 0.15;
    bool limitTwistAngle = false;
    double twistMaxAngleDeg = 90.0;

    bool gravityCompensation = true;
    bool running = true;
    bool showHud = true;
    double speed = 1.0;

    bool leftButton = false;
    bool middleButton = false;
    bool rightButton = false;
    bool cameraDragLeft = false;
    bool cameraDragMiddle = false;
    bool cameraDragRight = false;
    double lastX = 0.0;
    double lastY = 0.0;

    bool interactionCaptured = false;
    Eigen::Vector3d interactionPlaneNormal = Eigen::Vector3d::UnitX();
};

void moveCamera(App& app, int action, double dx, double dy) {
    mjv_moveCamera(app.model, action, dx, dy, &app.camera);
}

Viewport currentViewport(GLFWwindow* window) {
    Viewport viewport;
    glfwGetWindowSize(window, &viewport.windowWidth, &viewport.windowHeight);
    glfwGetFramebufferSize(window, &viewport.framebufferWidth,
                           &viewport.framebufferHeight);
    return viewport;
}

CameraProjection currentProjection(App& app, GLFWwindow* window) {
    return CameraProjection(*app.model, app.data, app.camera,
                            currentViewport(window));
}

void updateInteractionPointer(App& app, GLFWwindow* window) {
    if (!app.interactionCaptured)
        return;
    double x = 0.0, y = 0.0;
    glfwGetCursorPos(window, &x, &y);
    const CameraProjection projection = currentProjection(app, window);
    const Eigen::Vector3d planePoint = app.interactor.snapshot().grabWorld;
    const auto hit = projection.worldOnPlaneThroughWindow(
        x, y, planePoint, app.interactionPlaneNormal);
    if (hit)
        app.interactor.updatePointerOnPlane(*hit);
}

void resetSimulation(App& app) {
    // Attached mass spheres edit the model itself, so they must be removed
    // before resetting the state; clear() restores the original inertia.
    app.massAttachments.clear(*app.model, *app.data);
    mj_resetDataKeyframe(app.model, app.data, 0);
    mj_forward(app.model, app.data);
    app.interactor.cancel();
    app.interactionCaptured = false;
}

void mouseButtonCallback(GLFWwindow* window, int button, int action, int mods) {
    ImGui_ImplGlfw_MouseButtonCallback(window, button, action, mods);
    App& app = *static_cast<App*>(glfwGetWindowUserPointer(window));

    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        app.leftButton = (action == GLFW_PRESS);
        if (action == GLFW_PRESS && !ImGui::GetIO().WantCaptureMouse) {
            const bool altCameraOverride = (mods & GLFW_MOD_ALT) != 0;
            bool startedInteraction = false;
            if (!altCameraOverride) {
                double x = 0.0, y = 0.0;
                glfwGetCursorPos(window, &x, &y);
                const CameraProjection projection = currentProjection(app, window);

                // Decorative force arrows are appended at the end of the scene
                // after mjv_updateScene. Temporarily hide that suffix while
                // picking so a click on an arrow can never select a decor geom
                // instead of the robot geometry underneath it.
                const int decoratedCount = app.scene.ngeom;
                app.scene.ngeom = app.modelSceneGeomCount;
                const PickResult pick = pickBodyAtWindow(
                    *app.model, *app.data, app.option, app.scene,
                    projection, x, y);
                app.scene.ngeom = decoratedCount;

                if (pick.valid()) {
                    // Mass-attach arming takes precedence over force
                    // interaction: the click glues a sphere onto the picked
                    // surface point instead of grabbing it.
                    if (app.armMassAttach) {
                        const Eigen::Vector3d normalWorld = estimateSurfaceNormalWorld(
                            *app.model, *app.data, pick.geom, pick.worldPoint);
                        const Eigen::Vector3d normalLocal =
                            worldToBodyVector(*app.data, pick.body, normalWorld);
                        app.massAttachments.attach(*app.model, *app.data, pick.body,
                                                   pick.localPoint, normalLocal,
                                                   app.massSphereMass, app.massSphereRadius);
                        app.armMassAttach = false;
                        startedInteraction = true; // consume the click
                    } else {
                        const auto initialPlanePoint = projection.worldOnPlaneThroughWindow(
                            x, y, pick.worldPoint, projection.forward());
                        if (initialPlanePoint &&
                            app.interactor.begin(pick, *initialPlanePoint,
                                                 projection.forward(), app.data->time)) {
                            app.interactionCaptured = true;
                            app.interactionPlaneNormal = projection.forward();
                            startedInteraction = true;
                        }
                    }
                }
            }
            app.cameraDragLeft = !startedInteraction;
        } else if (action == GLFW_PRESS) {
            app.cameraDragLeft = false;
        }

        if (action == GLFW_RELEASE) {
            app.cameraDragLeft = false;
            if (app.interactionCaptured) {
                updateInteractionPointer(app, window);
                app.interactor.end(app.data->time);
                app.interactionCaptured = false;
            }
        }
    }

    if (button == GLFW_MOUSE_BUTTON_MIDDLE) {
        app.middleButton = (action == GLFW_PRESS);
        app.cameraDragMiddle = action == GLFW_PRESS &&
                               !ImGui::GetIO().WantCaptureMouse;
    }
    if (button == GLFW_MOUSE_BUTTON_RIGHT) {
        app.rightButton = (action == GLFW_PRESS);
        app.cameraDragRight = action == GLFW_PRESS &&
                              !ImGui::GetIO().WantCaptureMouse;
    }
    glfwGetCursorPos(window, &app.lastX, &app.lastY);
}

void cursorCallback(GLFWwindow* window, double x, double y) {
    ImGui_ImplGlfw_CursorPosCallback(window, x, y);
    App& app = *static_cast<App*>(glfwGetWindowUserPointer(window));
    if (!app.leftButton && !app.middleButton && !app.rightButton) {
        app.lastX = x;
        app.lastY = y;
        return;
    }

    int framebufferWidth = 1, framebufferHeight = 1;
    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
    int windowWidth = 1, windowHeight = 1;
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    const double xScale = static_cast<double>(framebufferWidth) /
                          std::max(1, windowWidth);
    const double yScale = static_cast<double>(framebufferHeight) /
                          std::max(1, windowHeight);
    const double dx = (x - app.lastX) * xScale / std::max(1, framebufferHeight);
    const double dy = (y - app.lastY) * yScale / std::max(1, framebufferHeight);
    app.lastX = x;
    app.lastY = y;

    if (app.interactionCaptured) {
        updateInteractionPointer(app, window);
        return;
    }

    const bool shift = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                       glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
    if (app.leftButton && app.cameraDragLeft)
        moveCamera(app, mjMOUSE_ROTATE_V, dx, -dy);
    else if (app.rightButton && app.cameraDragRight)
        moveCamera(app, shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V, dx, -dy);
    else if (app.middleButton && app.cameraDragMiddle)
        moveCamera(app, mjMOUSE_ZOOM, dx, -dy);
}

void scrollCallback(GLFWwindow* window, double xOffset, double yOffset) {
    ImGui_ImplGlfw_ScrollCallback(window, xOffset, yOffset);
    (void)xOffset;
    App& app = *static_cast<App*>(glfwGetWindowUserPointer(window));
    if (app.interactionCaptured) {
        // Positive wheel motion moves the commanded point/force deeper into
        // the screen along the camera forward axis. The step scales with
        // camera distance so close-up and zoomed-out manipulation both remain
        // usable.
        const double depthStep = app.interactor.settings.depthScrollStep *
                                 std::max(0.25, app.camera.distance);
        app.interactor.adjustDepth(yOffset * depthStep);
    } else if (!ImGui::GetIO().WantCaptureMouse) {
        moveCamera(app, mjMOUSE_ZOOM, 0.0, -0.05 * yOffset);
    }
}

void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods) {
    ImGui_ImplGlfw_KeyCallback(window, key, scancode, action, mods);
    App& app = *static_cast<App*>(glfwGetWindowUserPointer(window));
    if (ImGui::GetIO().WantCaptureKeyboard || action != GLFW_PRESS)
        return;

    switch (key) {
    case GLFW_KEY_1: app.interactor.setMode(InteractionMode::Drag); break;
    case GLFW_KEY_2: app.interactor.setMode(InteractionMode::Push); break;
    case GLFW_KEY_3: app.interactor.setMode(InteractionMode::Kick); break;
    case GLFW_KEY_4: app.interactor.setMode(InteractionMode::Hold); break;
    case GLFW_KEY_5: app.interactor.setMode(InteractionMode::Twist); break;
    case GLFW_KEY_SPACE: app.running = !app.running; break;
    case GLFW_KEY_R: resetSimulation(app); break;
    case GLFW_KEY_C: app.interactor.cancel(); break;
    case GLFW_KEY_B:
        // Capture the currently displayed force vector as a recallable stored
        // force in the reference frame selected in the panel.
        app.recall.captureInteraction(
            *app.model, *app.data, app.interactor,
            static_cast<ForceReferenceFrame>(app.recallFrameSelection));
        break;
    case GLFW_KEY_M:
        app.armMassAttach = !app.armMassAttach;
        break;
    case GLFW_KEY_F:
        app.forceVizSettings.enabled = !app.forceVizSettings.enabled;
        break;
    case GLFW_KEY_H:
        app.showHud = !app.showHud;
        break;
    case GLFW_KEY_ESCAPE:
        if (app.interactor.snapshot().visible)
            app.interactor.cancel();
        else
            glfwSetWindowShouldClose(window, GLFW_TRUE);
        break;
    default: break;
    }
}

void windowFocusCallback(GLFWwindow* window, int focused) {
    ImGui_ImplGlfw_WindowFocusCallback(window, focused);
}

void cursorEnterCallback(GLFWwindow* window, int entered) {
    ImGui_ImplGlfw_CursorEnterCallback(window, entered);
}

void charCallback(GLFWwindow* window, unsigned int codepoint) {
    ImGui_ImplGlfw_CharCallback(window, codepoint);
}

void monitorCallback(GLFWmonitor* monitor, int event) {
    ImGui_ImplGlfw_MonitorCallback(monitor, event);
}

const char* bodyNameOrUnknown(const mjModel& model, int body) {
    if (body < 0)
        return "none";
    const char* name = mj_id2name(&model, mjOBJ_BODY, body);
    return name ? name : "unnamed";
}

const char* geomNameOrUnknown(const mjModel& model, int geom) {
    if (geom < 0)
        return "unknown";
    const char* name = mj_id2name(&model, mjOBJ_GEOM, geom);
    return name ? name : "unnamed";
}

void drawModeHelp(InteractionMode mode) {
    switch (mode) {
    case InteractionMode::Drag:
        ImGui::TextWrapped(
            "Drag: a damped virtual spring pulls the picked material point to "
            "the live 3D mouse target while the button is held.");
        break;
    case InteractionMode::Push:
        ImGui::TextWrapped(
            "Push: the mouse stroke is mapped directly to a sustained world-frame "
            "force while the button is held.");
        break;
    case InteractionMode::Kick:
        ImGui::TextWrapped(
            "Kick: aim without applying force; release injects one finite "
            "half-sine impulse proportional to the stroke.");
        break;
    case InteractionMode::Hold:
        ImGui::TextWrapped(
            "Hold: release latches either the final sustained force vector or "
            "the commanded spring target, depending on the hold behavior "
            "setting, until Cancel/Esc/C.");
        break;
    case InteractionMode::Twist:
        ImGui::TextWrapped(
            "Twist: virtually grip a cylindrical surface and turn it. The "
            "tangential mouse stroke is converted into a twist angle about the "
            "cylinder axis, producing a tangential turning force at the "
            "gripped point.");
        break;
    }
}

const char* hudPhaseText(const InteractionSnapshot& snapshot) {
    if (!snapshot.visible)
        return "ready";
    switch (snapshot.phase) {
    case InteractionPhase::PointerCapture: return "capturing";
    case InteractionPhase::LatchedHold: return "latched";
    case InteractionPhase::KickPulse: return "kick pulse";
    case InteractionPhase::Idle: break;
    }
    return "ready";
}

/// Compact click-through status overlay inside the MuJoCo viewport. The large
/// control panel remains available for tuning; this HUD keeps the essential
/// mode/force state visible even while focusing on the robot.
void drawHud(App& app) {
    if (!app.showHud)
        return;

    const InteractionSnapshot& snapshot = app.interactor.snapshot();
    const bool interacting = snapshot.visible;
    const InteractionMode mode = interacting ? snapshot.mode : app.interactor.mode();
    const std::array<float, 4> modeColorArray = interactionModeColor(mode);
    const ImVec4 modeColor(modeColorArray[0], modeColorArray[1],
                           modeColorArray[2], 1.0f);

    const ImGuiIO& io = ImGui::GetIO();
    constexpr float hudWidth = 280.0f;
    int hudRows = interacting ? 9 : 7;
    if (interacting && mode == InteractionMode::Hold)
        ++hudRows;
    if (interacting && mode == InteractionMode::Kick && snapshot.kickImpulse.norm() > 1e-9)
        ++hudRows;
    if (interacting && mode == InteractionMode::Twist)
        ++hudRows;
    const float hudHeight = 2.0f * ImGui::GetStyle().WindowPadding.y +
                            hudRows * ImGui::GetTextLineHeightWithSpacing() + 4.0f;
    ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - hudWidth - 16.0f, 16.0f),
                            ImGuiCond_Always, ImVec2(0.0f, 0.0f));
    ImGui::SetNextWindowSize(ImVec2(hudWidth, hudHeight), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.46f);
    constexpr ImGuiWindowFlags flags =
        ImGuiWindowFlags_NoDecoration |
        ImGuiWindowFlags_NoSavedSettings |
        ImGuiWindowFlags_NoFocusOnAppearing |
        ImGuiWindowFlags_NoNav |
        ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoInputs;

    ImGui::Begin("##force-interaction-hud", nullptr, flags);

    ImGui::TextColored(modeColor, "%s", interactionModeName(mode));
    ImGui::SameLine();
    ImGui::TextDisabled("| %s", hudPhaseText(snapshot));

    if (!interacting) {
        ImGui::TextDisabled("no interaction selected");
    } else if (snapshot.wrenchActive) {
        ImGui::TextColored(ImVec4(0.25f, 1.0f, 0.35f, 1.0f), "force applied");
    } else {
        ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.15f, 1.0f), "preview only");
    }

    const double forceNorm = snapshot.forceWorld.norm();
    const double forceLimit = std::max(1e-9, app.interactor.settings.maxForce);
    const double fraction = std::clamp(forceNorm / forceLimit, 0.0, 1.0);
    char barOverlay[80];
    std::snprintf(barOverlay, sizeof(barOverlay), "%.1f / %.0f N",
                  forceNorm, forceLimit);
    ImGui::ProgressBar(static_cast<float>(fraction), ImVec2(240.0f, 0.0f),
                       barOverlay);
    ImGui::Text("F [%+.1f %+.1f %+.1f] N",
                snapshot.forceWorld.x(), snapshot.forceWorld.y(), snapshot.forceWorld.z());
    ImGui::Text("|M| %.2f Nm about body CoM", snapshot.torqueWorld.norm());

    if (interacting) {
        ImGui::Text("body: %s", bodyNameOrUnknown(*app.model, snapshot.body));
        ImGui::Text("|u| %.3f m   depth %+.3f m",
                    snapshot.commandDisplacement.norm(), snapshot.depthOffset);
        if (mode == InteractionMode::Hold)
            ImGui::Text("hold: %s", holdBehaviorName(app.interactor.settings.holdBehavior));
        if (mode == InteractionMode::Kick && snapshot.kickImpulse.norm() > 1e-9)
            ImGui::Text("kick impulse %.2f Ns", snapshot.kickImpulse.norm());
        if (mode == InteractionMode::Twist)
            ImGui::Text("twist %+.2f rad   radius %.3f m",
                        snapshot.twistAngle, snapshot.twistRadius);
    } else {
        ImGui::TextDisabled("left-click a robot geometry to begin");
    }

    int activeStored = 0;
    for (const StoredForceEntry& entry : app.recall.entries())
        activeStored += entry.active ? 1 : 0;
    ImGui::Text("stored %d/%zu   masses %zu",
                activeStored, app.recall.entries().size(),
                app.massAttachments.attachments().size());

    ImGui::TextDisabled("H hide HUD   F vectors");
    ImGui::End();
}

void drawPanel(App& app) {
    ImGui::SetNextWindowPos(ImVec2(14, 14), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(430, 620), ImGuiCond_FirstUseEver);
    ImGui::Begin("MuJoCo force exertion");

    ImGui::TextUnformatted("Interaction mode");
    int mode = static_cast<int>(app.interactor.mode());
    ImGui::RadioButton("Drag (1)", &mode, static_cast<int>(InteractionMode::Drag));
    ImGui::SameLine();
    ImGui::RadioButton("Push (2)", &mode, static_cast<int>(InteractionMode::Push));
    ImGui::RadioButton("Kick (3)", &mode, static_cast<int>(InteractionMode::Kick));
    ImGui::SameLine();
    ImGui::RadioButton("Hold (4)", &mode, static_cast<int>(InteractionMode::Hold));
    ImGui::SameLine();
    ImGui::RadioButton("Twist (5)", &mode, static_cast<int>(InteractionMode::Twist));
    app.interactor.setMode(static_cast<InteractionMode>(mode));
    drawModeHelp(app.interactor.mode());

    ImGui::Separator();
    if (ImGui::CollapsingHeader("Force parameters", ImGuiTreeNodeFlags_DefaultOpen)) {
        auto sliderDouble = [](const char* label, double& value, double lo, double hi,
                               const char* format = "%.1f") {
            float v = static_cast<float>(value);
            if (ImGui::SliderFloat(label, &v, static_cast<float>(lo),
                                   static_cast<float>(hi), format))
                value = static_cast<double>(v);
        };
        sliderDouble("max force [N]", app.interactor.settings.maxForce, 10.0, 500.0);
        sliderDouble("drag stiffness [N/m]", app.interactor.settings.dragStiffness,
                     10.0, 2000.0);
        sliderDouble("drag damping [N/(m/s)]", app.interactor.settings.dragDamping,
                     0.0, 200.0);
        sliderDouble("push gain [N/m]", app.interactor.settings.pushGain,
                     10.0, 1000.0);
        sliderDouble("kick impulse [Ns/m]", app.interactor.settings.kickImpulseGain,
                     1.0, 200.0);
        sliderDouble("kick duration [s]", app.interactor.settings.kickDuration,
                     0.02, 0.5, "%.3f");
        sliderDouble("hold stiffness [N/m]", app.interactor.settings.holdStiffness,
                     10.0, 2000.0);
        sliderDouble("hold damping [N/(m/s)]", app.interactor.settings.holdDamping,
                     0.0, 200.0);
        sliderDouble("hold force gain [N/m]", app.interactor.settings.holdForceGain,
                     10.0, 1000.0);
        int holdBehavior = static_cast<int>(app.interactor.settings.holdBehavior);
        if (ImGui::Combo("hold behavior", &holdBehavior,
                         "latched force\0position target\0"))
            app.interactor.settings.holdBehavior =
                static_cast<HoldBehavior>(holdBehavior);
        sliderDouble("twist gain [N/rad]", app.interactor.settings.twistGain,
                     5.0, 500.0);

        // The programmatic interface uses infinity for unlimited travel; the
        // GUI exposes the same behaviour through enable checkboxes.
        ImGui::Checkbox("limit push distance", &app.limitPushDistance);
        if (app.limitPushDistance) {
            ImGui::SameLine();
            sliderDouble("##pushmaxdist", app.pushMaxDistance, 0.02, 0.6, "%.2f m");
        }
        app.interactor.settings.pushMaxDistance =
            app.limitPushDistance ? app.pushMaxDistance
                                  : std::numeric_limits<double>::infinity();
        ImGui::Checkbox("limit twist angle", &app.limitTwistAngle);
        if (app.limitTwistAngle) {
            ImGui::SameLine();
            sliderDouble("##twistmaxangle", app.twistMaxAngleDeg, 5.0, 360.0, "%.0f deg");
        }
        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
        app.interactor.settings.twistMaxAngle =
            app.limitTwistAngle ? app.twistMaxAngleDeg * kDegToRad
                                : std::numeric_limits<double>::infinity();
        ImGui::Checkbox("override twist axis (body z)", &app.interactor.settings.twistAxisOverrideEnabled);
        sliderDouble("wheel depth step", app.interactor.settings.depthScrollStep,
                     0.002, 0.15, "%.3f");
    }

    if (ImGui::CollapsingHeader("Stored forces (recall)", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::TextWrapped(
            "Store the live interaction force as a recallable point force. "
            "World-absolute forces keep their direction in world space; "
            "surface-relative forces rotate with the surface frame at the "
            "force point.");
        ImGui::Combo("reference frame", &app.recallFrameSelection,
                     "world absolute\0surface relative\0");
        if (ImGui::Button("store current force (B)")) {
            app.recall.captureInteraction(
                *app.model, *app.data, app.interactor,
                static_cast<ForceReferenceFrame>(app.recallFrameSelection));
        }
        ImGui::SameLine();
        if (ImGui::Button("clear stored"))
            app.recall.clear();

        int eraseId = -1;
        for (const StoredForceEntry& entry : app.recall.entries()) {
            ImGui::PushID(entry.id);
            bool active = entry.active;
            if (ImGui::Checkbox("##active", &active))
                app.recall.setActive(entry.id, active);
            ImGui::SameLine();
            const Eigen::Vector3d forceWorld =
                app.recall.forceWorld(*app.model, *app.data, entry);
            ImGui::Text("#%d %s %.1f N @ %s", entry.id,
                        forceReferenceFrameName(entry.frame),
                        forceWorld.norm(),
                        bodyNameOrUnknown(*app.model, entry.body));
            ImGui::SameLine();
            if (ImGui::SmallButton("delete"))
                eraseId = entry.id;
            ImGui::PopID();
        }
        if (eraseId >= 0)
            app.recall.erase(eraseId);
        if (app.recall.entries().empty())
            ImGui::TextDisabled("no stored forces yet");
    }

    if (ImGui::CollapsingHeader("Mass spheres", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::TextWrapped(
            "Glue a virtual mass sphere onto a surface point. The sphere "
            "becomes part of the rigid-body inertia, so gravity and dynamics "
            "act on it — the Pinocchio gravity compensator does not know "
            "about the payload.");
        auto sliderDouble = [](const char* label, double& value, double lo, double hi,
                               const char* format = "%.2f") {
            float v = static_cast<float>(value);
            if (ImGui::SliderFloat(label, &v, static_cast<float>(lo),
                                   static_cast<float>(hi), format))
                value = static_cast<double>(v);
        };
        sliderDouble("sphere mass [kg]", app.massSphereMass, 0.05, 5.0);
        sliderDouble("sphere radius [m]", app.massSphereRadius, 0.01, 0.10, "%.3f");
        ImGui::Checkbox("arm attach on next click (M)", &app.armMassAttach);
        if (app.armMassAttach)
            ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.1f, 1.0f),
                               "click a robot surface to glue the sphere on");

        int removeId = -1;
        for (const MassAttachment& attachment : app.massAttachments.attachments()) {
            ImGui::PushID(attachment.id + 100000);
            ImGui::Text("#%d %.2f kg r=%.3f m @ %s", attachment.id,
                        attachment.mass, attachment.radius,
                        bodyNameOrUnknown(*app.model, attachment.body));
            ImGui::SameLine();
            if (ImGui::SmallButton("remove"))
                removeId = attachment.id;
            ImGui::PopID();
        }
        if (removeId >= 0)
            app.massAttachments.remove(*app.model, *app.data, removeId);
        if (app.massAttachments.attachments().empty())
            ImGui::TextDisabled("no attached masses");
        else {
            ImGui::Text("total attached: %.2f kg", app.massAttachments.totalAttachedMass());
            if (ImGui::SmallButton("remove all"))
                app.massAttachments.clear(*app.model, *app.data);
        }
    }

    if (ImGui::CollapsingHeader("Visualization", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Checkbox("show force vectors (F)", &app.forceVizSettings.enabled);
        ImGui::Checkbox("show compact HUD (H)", &app.showHud);
        ImGui::Checkbox("show mouse command", &app.forceVizSettings.showCommandVector);
        ImGui::Checkbox("show target marker", &app.forceVizSettings.showTarget);
        ImGui::Checkbox("show XYZ components", &app.forceVizSettings.showWorldComponents);
        ImGui::Checkbox("show induced moment", &app.forceVizSettings.showTorque);
        ImGui::Checkbox("show twist axis", &app.forceVizSettings.showTwistAxis);
        ImGui::Checkbox("show stored forces", &app.forceVizSettings.showStoredForces);
        ImGui::Checkbox("show mass spheres", &app.forceVizSettings.showMassSpheres);
        float arrowScale = static_cast<float>(app.forceVizSettings.meterPerNewton);
        if (ImGui::SliderFloat("arrow scale [m/N]", &arrowScale, 0.001f, 0.015f, "%.4f"))
            app.forceVizSettings.meterPerNewton = static_cast<double>(arrowScale);
    }

    ImGui::Separator();
    ImGui::Checkbox("Pinocchio gravity compensation", &app.gravityCompensation);
    ImGui::SameLine();
    if (ImGui::Button(app.running ? "Pause" : "Run"))
        app.running = !app.running;
    ImGui::SameLine();
    if (ImGui::Button("Reset (R)"))
        resetSimulation(app);
    ImGui::SameLine();
    if (ImGui::Button("Cancel (C)"))
        app.interactor.cancel();

    const InteractionSnapshot& snapshot = app.interactor.snapshot();
    ImGui::Separator();
    ImGui::Text("state: %s / %s", interactionModeName(snapshot.mode),
                interactionPhaseName(snapshot.phase));
    ImGui::Text("body: %s", bodyNameOrUnknown(*app.model, snapshot.body));
    ImGui::Text("geom: %s", geomNameOrUnknown(*app.model, snapshot.geom));
    ImGui::Text("force [N]: %.2f %.2f %.2f  |F| %.2f%s",
                snapshot.forceWorld.x(), snapshot.forceWorld.y(), snapshot.forceWorld.z(),
                snapshot.forceWorld.norm(), snapshot.wrenchActive ? "" : " (preview)");
    ImGui::Text("moment about body CoM [Nm]: %.2f %.2f %.2f  |M| %.2f",
                snapshot.torqueWorld.x(), snapshot.torqueWorld.y(), snapshot.torqueWorld.z(),
                snapshot.torqueWorld.norm());
    ImGui::Text("command [m]: %.3f %.3f %.3f  |u| %.3f",
                snapshot.commandDisplacement.x(), snapshot.commandDisplacement.y(),
                snapshot.commandDisplacement.z(), snapshot.commandDisplacement.norm());
    ImGui::Text("depth component [m]: %.3f", snapshot.depthOffset);
    if (snapshot.kickImpulse.norm() > 1e-9)
        ImGui::Text("kick impulse [Ns]: %.2f", snapshot.kickImpulse.norm());

    ImGui::Separator();
    ImGui::TextUnformatted("Mouse mapping");
    ImGui::BulletText("Left-click a robot geometry: pick the exact surface point.");
    ImGui::BulletText("Mouse x/y maps perspective-correctly onto the camera plane at pick depth.");
    ImGui::BulletText("Mouse wheel while captured adds the third component along camera forward.");
    ImGui::BulletText("Rotate the camera before picking to orient the force plane in world coordinates.");
    ImGui::BulletText("Alt+left or empty-space drag: orbit. Right drag: pan. Middle/wheel: zoom.");
    ImGui::BulletText("Keys: 1-5 mode, Space run/pause, R reset, C cancel, B store force,");
    ImGui::BulletText("M arm mass attach, F vectors, H HUD.");

    ImGui::End();
}

void stepOnce(App& app) {
    Eigen::VectorXd q(7);
    for (int i = 0; i < 7; ++i)
        q[i] = app.data->qpos[i];

    Eigen::VectorXd tau = Eigen::VectorXd::Zero(7);
    if (app.gravityCompensation)
        tau = app.compensator.generalizedGravity(q);
    for (int i = 0; i < 7; ++i)
        app.data->ctrl[i] = std::clamp(tau[i], -kFr3TorqueLimit[static_cast<size_t>(i)],
                                       kFr3TorqueLimit[static_cast<size_t>(i)]);

    app.interactor.applyToMuJoCo(*app.model, *app.data, app.data->time,
                                 app.model->opt.timestep);
    // Active recalled forces are independent of the interactive capture and
    // accumulate additively into the same generalized force channel.
    for (const InteractionWrench& wrench :
         app.recall.computeWrenches(*app.model, *app.data))
        accumulateWrenchInMuJoCo(*app.model, *app.data, wrench);
    mj_step(app.model, app.data);
}

int loadAndRunSmoke(const std::string& modelPath, double seconds) {
    char error[1000] = {0};
    mjModel* model = mj_loadXML(modelPath.c_str(), nullptr, error, sizeof(error));
    if (!model) {
        std::cerr << "mj_loadXML failed: " << error << '\n';
        return 1;
    }
    mjData* data = mj_makeData(model);
    mj_resetDataKeyframe(model, data, 0);
    mj_forward(model, data);

    PinocchioGravityCompensator compensator(makeFr3PinocchioModel());
    Eigen::VectorXd q0(7), q(7);
    for (int i = 0; i < 7; ++i) q0[i] = data->qpos[i];

    const int steps = static_cast<int>(seconds / model->opt.timestep + 0.5);
    double maxDrift = 0.0;
    for (int step = 0; step < steps; ++step) {
        for (int i = 0; i < 7; ++i) q[i] = data->qpos[i];
        const Eigen::VectorXd tau = compensator.generalizedGravity(q);
        for (int i = 0; i < 7; ++i) data->ctrl[i] = tau[i];
        mj_step(model, data);
        for (int i = 0; i < 7; ++i)
            maxDrift = std::max(maxDrift, std::abs(data->qpos[i] - q0[i]));
    }
    std::cout << "smoke: " << seconds << " s, max joint drift " << maxDrift
              << " rad, final time " << data->time << '\n';
    const int result = maxDrift < 5e-4 ? 0 : 2;
    mj_deleteData(data);
    mj_deleteModel(model);
    return result;
}


#ifdef MFE_WITH_EGL
bool initSurfacelessEgl(EGLDisplay& display, EGLContext& context) {
    display = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA,
                                    EGL_DEFAULT_DISPLAY, nullptr);
    if (display == EGL_NO_DISPLAY)
        return false;
    if (!eglInitialize(display, nullptr, nullptr))
        return false;
    eglBindAPI(EGL_OPENGL_API);
    context = eglCreateContext(display, nullptr, EGL_NO_CONTEXT, nullptr);
    return context != EGL_NO_CONTEXT;
}

bool writePpm(const char* path, const unsigned char* rgb, int width, int height) {
    FILE* file = std::fopen(path, "wb");
    if (!file)
        return false;
    std::fprintf(file, "P6\n%d %d\n255\n", width, height);
    for (int row = 0; row < height; ++row) {
        const int y = height - 1 - row;
        std::fwrite(rgb + 3 * width * y, 3, width, file);
    }
    std::fclose(file);
    return true;
}

int renderSmoke(const std::string& modelPath, const std::string& outputPath) {
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLContext context = EGL_NO_CONTEXT;
    if (!initSurfacelessEgl(display, context)) {
        std::cerr << "surfaceless EGL initialization failed\n";
        return 1;
    }
    eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, context);

    char error[1000] = {0};
    mjModel* model = mj_loadXML(modelPath.c_str(), nullptr, error, sizeof(error));
    if (!model) {
        std::cerr << "mj_loadXML failed: " << error << '\n';
        return 1;
    }
    mjData* data = mj_makeData(model);
    mj_resetDataKeyframe(model, data, 0);
    mj_forward(model, data);

    mjvCamera camera;
    mjvOption option;
    mjvScene scene{};
    mjrContext renderContext{};
    mjv_defaultCamera(&camera);
    mjv_defaultOption(&option);
    option.geomgroup[3] = 0;
    camera.azimuth = 95.0;
    camera.elevation = -16.0;
    camera.distance = 1.85;
    camera.lookat[0] = 0.35;
    camera.lookat[1] = 0.02;
    camera.lookat[2] = 0.43;
    constexpr int width = 960;
    constexpr int height = 600;
    mjv_makeScene(model, &scene, 2000);
    mjr_makeContext(model, &renderContext, mjFONTSCALE_150);
    mjr_resizeOffscreen(width, height, &renderContext);
    mjr_setBuffer(mjFB_OFFSCREEN, &renderContext);

    // Pick a real rendered surface point through the same camera-projection
    // path as mouse input, then fabricate a Push stroke in the camera plane.
    // This catches picking, geom-construction and renderer regressions without
    // requiring a display.
    mjv_updateScene(model, data, &option, nullptr, &camera, mjCAT_ALL, &scene);
    const int body = mj_name2id(model, mjOBJ_BODY, "fr3_link7");
    if (body < 0) {
        std::cerr << "fr3_link7 missing\n";
        return 1;
    }
    const Eigen::Vector3d bodyCenter(data->xpos[3 * body],
                                     data->xpos[3 * body + 1],
                                     data->xpos[3 * body + 2]);
    const CameraProjection projection(*model, data, camera,
                                      Viewport{width, height, width, height});
    const Eigen::Vector2d bodyWindow = projection.worldToWindow(bodyCenter);
    const PickResult pick = pickBodyAtWindow(*model, *data, option, scene,
                                             projection, bodyWindow.x(),
                                             bodyWindow.y());
    if (!pick.valid()) {
        std::cerr << "failed to pick fr3_link7 render-smoke surface\n";
        return 1;
    }
    ForceInteractor interactor;
    interactor.setMode(InteractionMode::Push);
    if (!interactor.begin(pick, pick.worldPoint, projection.forward(), data->time)) {
        std::cerr << "failed to begin render-smoke interaction\n";
        return 1;
    }
    interactor.updatePointerOnPlane(
        pick.worldPoint + 0.14 * projection.up() + 0.04 * projection.right());
    InteractionWrench wrench;
    if (!interactor.computeWrench(*model, *data, data->time, model->opt.timestep, wrench)) {
        std::cerr << "render-smoke interaction produced no wrench\n";
        return 1;
    }

    mjv_updateScene(model, data, &option, nullptr, &camera, mjCAT_ALL, &scene);
    appendGeomsToScene(scene, makeForceVisualizationGeoms(
        interactor.snapshot(), ForceVisualizationSettings{}));
    const mjrRect viewport{0, 0, width, height};
    mjr_render(viewport, &scene, &renderContext);

    // The EGL context is a real OpenGL context, so the same ImGui HUD used by
    // the interactive viewer can be rendered and regression-tested headlessly.
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(static_cast<float>(width), static_cast<float>(height));
    io.DeltaTime = 1.0f / 60.0f;
    ImGui_ImplOpenGL2_Init();
    ImGui_ImplOpenGL2_NewFrame();
    ImGui::NewFrame();
    App hudApp;
    hudApp.model = model;
    hudApp.data = data;
    hudApp.interactor = interactor;
    drawHud(hudApp);
    ImGui::Render();
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
    ImGui_ImplOpenGL2_Shutdown();
    ImGui::DestroyContext();

    std::vector<unsigned char> rgb(3 * width * height);
    mjr_readPixels(rgb.data(), nullptr, viewport, &renderContext);
    int orangePixels = 0;
    int hudOrangePixels = 0;
    int nonBlackPixels = 0;
    for (int logicalY = 0; logicalY < height; ++logicalY) {
        const int memoryY = height - 1 - logicalY;
        for (int x = 0; x < width; ++x) {
            const int i = memoryY * width + x;
            const unsigned char r = rgb[3 * i];
            const unsigned char g = rgb[3 * i + 1];
            const unsigned char b = rgb[3 * i + 2];
            nonBlackPixels += (r + g + b) > 12;
            const bool orange = r > 140 && g > 35 && g < 190 && b < 110;
            const bool inHud = logicalY < 240 && x >= width - 310;
            orangePixels += orange && !inHud;
            hudOrangePixels += orange && inHud;
        }
    }
    if (!writePpm(outputPath.c_str(), rgb.data(), width, height)) {
        std::cerr << "failed to write " << outputPath << '\n';
        return 1;
    }
    std::cout << "render smoke: wrote " << outputPath << ", non-black pixels "
              << nonBlackPixels << ", orange force pixels " << orangePixels
              << ", HUD orange pixels " << hudOrangePixels << '\n';

    mjv_freeScene(&scene);
    mjr_freeContext(&renderContext);
    mj_deleteData(data);
    mj_deleteModel(model);
    eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    eglDestroyContext(display, context);
    eglTerminate(display);
    if (nonBlackPixels < 1000 || orangePixels < 8 || hudOrangePixels < 4)
        return 2;
    return 0;
}
#else
int renderSmoke(const std::string&, const std::string&) {
    std::cerr << "this build has no EGL render-smoke support\n";
    return 1;
}
#endif

void printUsage(const char* executable) {
    std::cout << "usage: " << executable
              << " [--model path] [--smoke seconds] [--render-smoke out.ppm]\n"
              << "  no arguments            open the graphical FR3 gravcomp viewer\n"
              << "  --smoke seconds         run gravity compensation without a display\n"
              << "  --render-smoke out.ppm  render one force-vector frame through EGL\n";
}

} // namespace

int main(int argc, char** argv) {
    std::string modelPath = MFE_FR3_MODEL_PATH;
    bool smoke = false;
    double smokeSeconds = 3.0;
    std::string renderSmokePath;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--model") == 0 && i + 1 < argc) {
            modelPath = argv[++i];
        } else if (std::strcmp(argv[i], "--smoke") == 0) {
            smoke = true;
            if (i + 1 < argc && argv[i + 1][0] != '-')
                smokeSeconds = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--render-smoke") == 0 && i + 1 < argc) {
            renderSmokePath = argv[++i];
        } else if (std::strcmp(argv[i], "--help") == 0 ||
                   std::strcmp(argv[i], "-h") == 0) {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "unknown argument: " << argv[i] << '\n';
            printUsage(argv[0]);
            return 2;
        }
    }

    if (!renderSmokePath.empty())
        return renderSmoke(modelPath, renderSmokePath);
    if (smoke)
        return loadAndRunSmoke(modelPath, smokeSeconds);

    char error[1000] = {0};
    App app;
    app.model = mj_loadXML(modelPath.c_str(), nullptr, error, sizeof(error));
    if (!app.model) {
        std::cerr << "mj_loadXML failed: " << error << '\n';
        return 1;
    }
    app.data = mj_makeData(app.model);
    mj_resetDataKeyframe(app.model, app.data, 0);
    mj_forward(app.model, app.data);

    if (!glfwInit()) {
        std::cerr << "glfwInit failed\n";
        return 1;
    }
    GLFWwindow* window = glfwCreateWindow(1360, 780,
                                          "FR3 gravity compensation force interaction",
                                          nullptr, nullptr);
    if (!window) {
        std::cerr << "glfwCreateWindow failed\n";
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetWindowUserPointer(window, &app);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, false);
    ImGui_ImplOpenGL2_Init();

    glfwSetMouseButtonCallback(window, mouseButtonCallback);
    glfwSetCursorPosCallback(window, cursorCallback);
    glfwSetScrollCallback(window, scrollCallback);
    glfwSetKeyCallback(window, keyCallback);
    glfwSetWindowFocusCallback(window, windowFocusCallback);
    glfwSetCursorEnterCallback(window, cursorEnterCallback);
    glfwSetCharCallback(window, charCallback);
    glfwSetMonitorCallback(monitorCallback);

    mjv_defaultCamera(&app.camera);
    mjv_defaultOption(&app.option);
    app.camera.azimuth = 95.0;
    app.camera.elevation = -16.0;
    app.camera.distance = 1.85;
    app.camera.lookat[0] = 0.35;
    app.camera.lookat[1] = 0.02;
    app.camera.lookat[2] = 0.43;
    app.option.flags[mjVIS_CONTACTPOINT] = 0;
    app.option.flags[mjVIS_COM] = 0;
    // Keep interaction raycasts on the visible visual meshes without drawing
    // the duplicate translucent collision shells on top of them.
    app.option.geomgroup[3] = 0;

    mjv_makeScene(app.model, &app.scene, 2000);
    mjr_makeContext(app.model, &app.context, mjFONTSCALE_150);

    double lastRealTime = glfwGetTime();
    while (!glfwWindowShouldClose(window)) {
        const double now = glfwGetTime();
        double advance = std::min(0.1, (now - lastRealTime) * app.speed);
        lastRealTime = now;
        if (app.running) {
            int steps = 0;
            while (advance >= app.model->opt.timestep && steps < 200) {
                stepOnce(app);
                advance -= app.model->opt.timestep;
                ++steps;
            }
        }

        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        drawPanel(app);
        drawHud(app);
        ImGui::Render();

        int framebufferWidth = 1, framebufferHeight = 1;
        glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
        mjv_updateScene(app.model, app.data, &app.option, nullptr, &app.camera,
                        mjCAT_ALL, &app.scene);
        app.modelSceneGeomCount = app.scene.ngeom;
        const std::vector<mjvGeom> forceGeoms = makeForceVisualizationGeoms(
            app.interactor.snapshot(), app.forceVizSettings);
        appendGeomsToScene(app.scene, forceGeoms);
        std::vector<StoredForceVisual> storedVisuals;
        for (const StoredForceEntry& entry : app.recall.entries()) {
            StoredForceVisual visual;
            visual.pointWorld = app.recall.pointWorld(*app.data, entry);
            visual.forceWorld = app.recall.forceWorld(*app.model, *app.data, entry);
            visual.active = entry.active;
            storedVisuals.push_back(visual);
        }
        appendGeomsToScene(app.scene,
                           makeStoredForceGeoms(storedVisuals, app.forceVizSettings));
        std::vector<MassSphereVisual> sphereVisuals;
        for (const MassAttachment& attachment : app.massAttachments.attachments()) {
            MassSphereVisual visual;
            visual.centerWorld = app.massAttachments.centerWorld(*app.data, attachment);
            visual.radius = attachment.radius;
            sphereVisuals.push_back(visual);
        }
        appendGeomsToScene(app.scene,
                           makeMassSphereGeoms(sphereVisuals, app.forceVizSettings));

        const mjrRect viewport{0, 0, framebufferWidth, framebufferHeight};
        mjr_render(viewport, &app.scene, &app.context);
        ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    mjv_freeScene(&app.scene);
    mjr_freeContext(&app.context);
    glfwDestroyWindow(window);
    glfwTerminate();
    mj_deleteData(app.data);
    mj_deleteModel(app.model);
    return 0;
}
