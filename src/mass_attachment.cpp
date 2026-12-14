#include "mujoco_force_exertion/mass_attachment.hpp"

#include "mujoco_force_exertion/surface_utils.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>

namespace mujoco_force_exertion {
namespace {

// Inertial properties of one body expressed in MuJoCo's layout: the inertia
// frame is centred at the centre of mass, oriented along the principal axes,
// and offset from the body frame by (ipos, iquat).
struct InertiaState {
    double mass = 0.0;
    Eigen::Vector3d ipos = Eigen::Vector3d::Zero();
    Eigen::Quaterniond iquat = Eigen::Quaterniond::Identity();
    Eigen::Vector3d inertiaDiag = Eigen::Vector3d::Zero();
};

Eigen::Matrix3d parallelAxisTensor(const Eigen::Vector3d& d) {
    return d.squaredNorm() * Eigen::Matrix3d::Identity() - d * d.transpose();
}

// Compose the current rigid-body inertia with an added uniform solid sphere
// whose centre is given in body-frame coordinates. The composition happens in
// the body inertia frame (where the old centre of mass is the origin):
//   c1    = mp / (m0 + mp) * p
//   I_c1  = I0 + m0 S(c1) + mp (2/5 r^2 E + S(p - c1))
// with S(d) = |d|^2 E - d d^T. The resulting tensor generally has
// off-diagonal terms, so it is re-diagonalized and the principal frame is
// rotated accordingly.
void composeSphere(InertiaState& state,
                   const Eigen::Vector3d& centerBody,
                   double sphereMass,
                   double sphereRadius) {
    const Eigen::Matrix3d Ri = state.iquat.toRotationMatrix();
    const Eigen::Vector3d p = Ri.transpose() * (centerBody - state.ipos);

    const double m0 = state.mass;
    const double m1 = m0 + sphereMass;
    if (m1 < 1e-12)
        return;

    const Eigen::Vector3d c1 = (sphereMass / m1) * p;
    const Eigen::Matrix3d diagonalInertia = state.inertiaDiag.asDiagonal().toDenseMatrix();
    Eigen::Matrix3d inertia =
        diagonalInertia + m0 * parallelAxisTensor(c1) +
        sphereMass * (2.0 / 5.0 * sphereRadius * sphereRadius *
                          Eigen::Matrix3d::Identity() +
                      parallelAxisTensor(p - c1));
    // Numerically the tensor is symmetric up to roundoff; averaging removes
    // the antisymmetric residue before diagonalization.
    inertia = 0.5 * (inertia + inertia.transpose());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(inertia);
    Eigen::Vector3d eigenvalues = solver.eigenvalues();
    Eigen::Matrix3d axes = solver.eigenvectors();
    // Eigenvector signs are arbitrary; enforce a proper rotation so the
    // principal frame can be represented by a quaternion.
    if (axes.determinant() < 0.0)
        axes.col(0) = -axes.col(0);
    for (int i = 0; i < 3; ++i)
        eigenvalues[i] = std::max(1e-12, eigenvalues[i]);

    state.ipos += Ri * c1;
    state.iquat = Eigen::Quaterniond(Ri * axes);
    state.iquat.normalize();
    state.inertiaDiag = eigenvalues;
    state.mass = m1;
}

void writeState(mjModel& model, int body, const InertiaState& state) {
    model.body_mass[body] = state.mass;
    for (int i = 0; i < 3; ++i) {
        model.body_ipos[3 * body + i] = state.ipos[i];
        model.body_inertia[3 * body + i] = state.inertiaDiag[i];
    }
    model.body_iquat[4 * body] = state.iquat.w();
    model.body_iquat[4 * body + 1] = state.iquat.x();
    model.body_iquat[4 * body + 2] = state.iquat.y();
    model.body_iquat[4 * body + 3] = state.iquat.z();
}

} // namespace

int MassAttachmentManager::attach(mjModel& model,
                                  mjData& data,
                                  int body,
                                  const Eigen::Vector3d& localPoint,
                                  const Eigen::Vector3d& normalLocal,
                                  double mass,
                                  double radius) {
    if (body <= 0 || body >= model.nbody || mass <= 0.0 || radius <= 0.0)
        return -1;

    if (!baselines_.count(body)) {
        BodyBaseline baseline;
        baseline.mass = model.body_mass[body];
        baseline.ipos = {model.body_ipos[3 * body], model.body_ipos[3 * body + 1],
                         model.body_ipos[3 * body + 2]};
        baseline.iquat = Eigen::Quaterniond(model.body_iquat[4 * body],
                                            model.body_iquat[4 * body + 1],
                                            model.body_iquat[4 * body + 2],
                                            model.body_iquat[4 * body + 3]);
        baseline.inertia = {model.body_inertia[3 * body],
                            model.body_inertia[3 * body + 1],
                            model.body_inertia[3 * body + 2]};
        baselines_[body] = baseline;
    }

    MassAttachment attachment;
    attachment.id = nextId_++;
    attachment.body = body;
    attachment.localPoint = localPoint;
    attachment.localCenter = localPoint;
    if (normalLocal.norm() > 1e-12)
        attachment.localCenter += normalLocal.normalized() * radius;
    attachment.mass = mass;
    attachment.radius = radius;
    attachments_.push_back(attachment);

    recomposeBody(model, data, body);
    return attachment.id;
}

bool MassAttachmentManager::remove(mjModel& model, mjData& data, int id) {
    const auto it = std::find_if(
        attachments_.begin(), attachments_.end(),
        [id](const MassAttachment& a) { return a.id == id; });
    if (it == attachments_.end())
        return false;
    const int body = it->body;
    attachments_.erase(it);
    recomposeBody(model, data, body);
    return true;
}

void MassAttachmentManager::clear(mjModel& model, mjData& data) {
    // Collect the affected bodies first because recomposeBody may erase the
    // baseline once the last attachment of a body is gone.
    std::vector<int> bodies;
    for (const MassAttachment& attachment : attachments_) {
        if (std::find(bodies.begin(), bodies.end(), attachment.body) == bodies.end())
            bodies.push_back(attachment.body);
    }
    attachments_.clear();
    for (const int body : bodies)
        recomposeBody(model, data, body);
}

void MassAttachmentManager::recomposeBody(mjModel& model, mjData& data, int body) {
    const auto baselineIt = baselines_.find(body);
    if (baselineIt == baselines_.end())
        return;

    // Recompute from the memorized original inertial properties plus the
    // remaining attachments. Starting from the baseline each time keeps
    // removal exact: once the last attachment of a body is gone the original
    // values are restored bit-for-bit.
    InertiaState state;
    state.mass = baselineIt->second.mass;
    state.ipos = baselineIt->second.ipos;
    state.iquat = baselineIt->second.iquat;
    state.inertiaDiag = baselineIt->second.inertia;

    bool anyRemaining = false;
    for (const MassAttachment& attachment : attachments_) {
        if (attachment.body != body)
            continue;
        anyRemaining = true;
        composeSphere(state, attachment.localCenter, attachment.mass,
                      attachment.radius);
    }

    writeState(model, body, state);
    if (!anyRemaining)
        baselines_.erase(baselineIt);

    // Recompute the model constants that depend on the inertial properties
    // (subtree masses, composite rigid-body inertia layout, ...).
    mj_setConst(&model, &data);
}

double MassAttachmentManager::totalAttachedMass() const {
    double total = 0.0;
    for (const MassAttachment& attachment : attachments_)
        total += attachment.mass;
    return total;
}

Eigen::Vector3d MassAttachmentManager::centerWorld(
    const mjData& data, const MassAttachment& attachment) const {
    return bodyToWorldPoint(data, attachment.body, attachment.localCenter);
}

} // namespace mujoco_force_exertion
