#include "mujoco_force_exertion/fr3_pinocchio.hpp"

#include <pinocchio/multibody.hpp>

#include <Eigen/Geometry>

namespace mujoco_force_exertion {
namespace {

struct JointRow {
    double x, y, z;
    double qw, qx, qy, qz;
};

struct InertiaRow {
    double mass;
    double cx, cy, cz;
    double qw, qx, qy, qz;
    double ixx, iyy, izz;
};

// Body placements from the Menagerie FR3 MJCF. The quaternions 1 ±1 0 0 are
// ±90 degree rotations about x after MJCF normalization.
constexpr JointRow kJointRows[7] = {
    {0.0, 0.0, 0.333, 1.0, 0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0},
    {0.0, -0.316, 0.0, 1.0, 1.0, 0.0, 0.0},
    {0.0825, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0},
    {-0.0825, 0.384, 0.0, 1.0, -1.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0},
    {0.088, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0},
};

constexpr InertiaRow kInertiaRows[7] = {
    {2.92747, 4.128e-07, -0.0181251, -0.0386036,
     0.998098, -0.0605364, 0.00380499, 0.0110109,
     0.0239286, 0.0227246, 0.00610634},
    {2.93554, 0.00318289, -0.0743222, 0.00881461,
     0.502599, 0.584437, -0.465998, 0.434366,
     0.0629567, 0.0411924, 0.0246371},
    {2.2449, 0.0407016, -0.00482006, -0.0289731,
     0.921025, -0.244161, 0.155272, 0.260745,
     0.0267409, 0.0189869, 0.0171587},
    {2.6156, -0.0459101, 0.0630493, -0.00851879,
     0.438018, 0.803311, 0.00937812, 0.403414,
     0.05139, 0.0372717, 0.0160047},
    {2.32712, -0.00160396, 0.0292536, -0.0972966,
     0.919031, 0.125604, 0.0751531, -0.366003,
     0.0579335, 0.0449144, 0.0130634},
    {1.81704, 0.0597131, -0.0410295, -0.0101693,
     0.621301, 0.552665, 0.510011, 0.220081,
     0.0175039, 0.0161123, 0.00193529},
    {0.627143, 0.00452258, 0.00862619, -0.0161633,
     0.727579, 0.0978688, -0.24906, 0.63168,
     0.000223836, 0.000223642, 5.64132e-07},
};

} // namespace

pinocchio::Model makeFr3PinocchioModel() {
    pinocchio::Model model;
    model.name = "Franka FR3 (Menagerie-compatible)";

    pinocchio::JointIndex parent = 0;
    for (int i = 0; i < 7; ++i) {
        const JointRow& row = kJointRows[i];
        const Eigen::Quaterniond jointQuat(row.qw, row.qx, row.qy, row.qz);
        const pinocchio::SE3 placement(
            jointQuat.normalized().toRotationMatrix(),
            Eigen::Vector3d(row.x, row.y, row.z));

        const pinocchio::JointIndex jointId = model.addJoint(
            parent,
            pinocchio::JointModelRZ(),
            placement,
            "fr3_joint" + std::to_string(i + 1));
        model.addJointFrame(jointId);

        const InertiaRow& in = kInertiaRows[i];
        const Eigen::Quaterniond inertiaQuat(in.qw, in.qx, in.qy, in.qz);
        const Eigen::Matrix3d R = inertiaQuat.normalized().toRotationMatrix();
        const Eigen::Matrix3d inertia =
            R * Eigen::Vector3d(in.ixx, in.iyy, in.izz).asDiagonal() * R.transpose();
        model.appendBodyToJoint(
            jointId,
            pinocchio::Inertia(in.mass,
                               Eigen::Vector3d(in.cx, in.cy, in.cz),
                               inertia),
            pinocchio::SE3::Identity());
        parent = jointId;
    }

    model.armature << 0.195, 0.195, 0.195, 0.195, 0.074, 0.074, 0.074;
    return model;
}

} // namespace mujoco_force_exertion
