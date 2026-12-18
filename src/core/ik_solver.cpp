#include "g2/core/ik_solver.hpp"

#include <Eigen/Cholesky>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace g2 {
namespace {

Eigen::Vector3d rotationError(const Eigen::Matrix3d& target, const Eigen::Matrix3d& current) {
  const Eigen::AngleAxisd aa(target * current.transpose());
  double angle = aa.angle();
  Eigen::Vector3d axis = aa.axis();
  if (angle > M_PI) {
    angle = 2.0 * M_PI - angle;
    axis = -axis;
  }
  return axis * angle;
}

}  // namespace

IkSolver::IkSolver(const RobotModel& model, IkOptions options) : model_(model), options_(options) {}

Vector7 IkSolver::lowerBound() const {
  return model_.armLowerLimits().array() + options_.limit_margin;
}

Vector7 IkSolver::upperBound() const {
  return model_.armUpperLimits().array() - options_.limit_margin;
}

Vector7 IkSolver::clampToLimits(const Vector7& q) const {
  return q.cwiseMax(lowerBound()).cwiseMin(upperBound());
}

void IkSolver::poseError(const Pose& target, const Eigen::VectorXd& q_full, const Vector7& q_arm,
                         double& position_error, double& rotation_error) const {
  Eigen::VectorXd q = q_full;
  model_.setArm(q, q_arm);
  const Pose current = model_.tcpPose(q);
  position_error = (target.translation() - current.translation()).norm();
  rotation_error = rotationError(target.linear(), current.linear()).norm();
}

IkResult IkSolver::solveFrom(const Pose& target, const Eigen::VectorXd& q_full, const Vector7& seed,
                             int max_iterations, const Vector7* preferred, double position_tolerance,
                             double rotation_tolerance, bool use_nullspace) const {
  IkResult result;
  const double pos_tol = position_tolerance > 0.0 ? position_tolerance : options_.position_tolerance;
  const double rot_tol = rotation_tolerance > 0.0 ? rotation_tolerance : options_.rotation_tolerance;
  Eigen::VectorXd q = q_full;
  Vector7 qa = clampToLimits(seed);
  const Vector7 lower = lowerBound();
  const Vector7 upper = upperBound();
  const Vector7 pref = preferred ? *preferred : seed;
  const double w = options_.rotation_weight;
  const double lambda2 = options_.damping * options_.damping;

  for (int it = 0; it <= max_iterations; ++it) {
    model_.setArm(q, qa);
    const Pose current = model_.tcpPose(q);
    const Eigen::Vector3d ep = target.translation() - current.translation();
    const Eigen::Vector3d er = rotationError(target.linear(), current.linear());
    result.position_error = ep.norm();
    result.rotation_error = er.norm();
    result.iterations = it;
    if (result.position_error < pos_tol && result.rotation_error < rot_tol) {
      result.success = true;
      break;
    }
    if (it == max_iterations) break;

    Matrix6x7 jac = model_.tcpJacobian(q, /*local=*/false);
    jac.bottomRows<3>() *= w;
    Eigen::Matrix<double, 6, 1> err;
    err.head<3>() = ep;
    err.tail<3>() = w * er;

    const Eigen::Matrix<double, 6, 6> jjt =
        jac * jac.transpose() + lambda2 * Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(jjt);
    const Eigen::Matrix<double, kArmDof, 6> jpinv = jac.transpose() * ldlt.solve(Eigen::Matrix<double, 6, 6>::Identity());
    Vector7 dq = jpinv * err;
    if (use_nullspace) {
      const Matrix7 nullspace = Matrix7::Identity() - jpinv * jac;
      Vector7 away = Vector7::Zero();  // joint-limit avoidance (linear ramp inside limit_zone)
      for (int i = 0; i < kArmDof; ++i) {
        const double d_lo = qa[i] - lower[i];
        const double d_hi = upper[i] - qa[i];
        if (d_lo < options_.limit_zone) away[i] += (options_.limit_zone - d_lo) / options_.limit_zone;
        if (d_hi < options_.limit_zone) away[i] -= (options_.limit_zone - d_hi) / options_.limit_zone;
      }
      dq += nullspace * (options_.nullspace_gain * (pref - qa) + options_.limit_gain * away);
    }

    const double largest = dq.cwiseAbs().maxCoeff();
    if (largest > options_.max_step) dq *= options_.max_step / largest;
    qa = (qa + dq).cwiseMax(lower).cwiseMin(upper);
  }
  result.q = qa;
  return result;
}

double IkSolver::limitMargin(const Vector7& q) const {
  return std::min((q - lowerBound()).minCoeff(), (upperBound() - q).minCoeff());
}

Vector7 IkSolver::nullspaceStep(const Eigen::VectorXd& q_full, const Vector7& q_arm, const Vector7& preferred,
                                double max_step) const {
  Eigen::VectorXd q = q_full;
  model_.setArm(q, q_arm);
  const Matrix6x7 jac = model_.tcpJacobian(q, /*local=*/false);
  // Exact projector onto the nullspace of the Jacobian (rank-revealing SVD).
  const Eigen::JacobiSVD<Matrix6x7> svd(jac, Eigen::ComputeFullV);
  const Eigen::Matrix<double, kArmDof, kArmDof> v = svd.matrixV();
  int rank = 0;
  const double sigma_max = svd.singularValues()(0);
  for (int i = 0; i < svd.singularValues().size(); ++i) {
    if (svd.singularValues()(i) > 1e-6 * std::max(1.0, sigma_max)) ++rank;
  }
  const auto vn = v.rightCols(kArmDof - rank);
  const Matrix7 nullspace = vn * vn.transpose();
  const Vector7 lower = lowerBound();
  const Vector7 upper = upperBound();
  Vector7 away = Vector7::Zero();
  for (int i = 0; i < kArmDof; ++i) {
    const double d_lo = q_arm[i] - lower[i];
    const double d_hi = upper[i] - q_arm[i];
    if (d_lo < options_.limit_zone) away[i] += (options_.limit_zone - d_lo) / options_.limit_zone;
    if (d_hi < options_.limit_zone) away[i] -= (options_.limit_zone - d_hi) / options_.limit_zone;
  }
  Vector7 step = nullspace * (away + 0.2 * (preferred - q_arm));
  const double largest = step.cwiseAbs().maxCoeff();
  if (largest > max_step) step *= max_step / largest;
  return step;
}

IkResult IkSolver::solve(const Pose& target, const Eigen::VectorXd& q_full, const Vector7& reference,
                         const Vector7* preferred) const {
  std::vector<Vector7> seeds;
  seeds.push_back(clampToLimits(reference));
  if (preferred) seeds.push_back(clampToLimits(*preferred));
  const Vector7 lower = lowerBound();
  const Vector7 upper = upperBound();
  seeds.push_back(0.5 * (lower + upper));
  std::mt19937 rng(options_.rng_seed);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  for (int s = 0; s < options_.random_seeds; ++s) {
    Vector7 q;
    for (int i = 0; i < kArmDof; ++i) q[i] = lower[i] + uni(rng) * (upper[i] - lower[i]);
    seeds.push_back(q);
  }

  IkResult best;
  double best_cost = std::numeric_limits<double>::infinity();
  IkResult closest_failure;
  double closest_failure_err = std::numeric_limits<double>::infinity();
  for (const auto& seed : seeds) {
    const IkResult r = solveFrom(target, q_full, seed, options_.max_iterations, preferred);
    if (r.success) {
      // Prefer solutions close to the reference that keep away from the joint limits.
      const double margin = limitMargin(r.q);
      const double cost = (r.q - reference).norm() + 2.0 * std::max(0.0, options_.limit_zone - margin);
      if (cost < best_cost) {
        best_cost = cost;
        best = r;
      }
    } else {
      const double err = r.position_error + options_.rotation_weight * r.rotation_error;
      if (err < closest_failure_err) {
        closest_failure_err = err;
        closest_failure = r;
      }
    }
  }
  return best.success ? best : closest_failure;
}

IkResult IkSolver::solveAny(const std::vector<Pose>& targets, const Eigen::VectorXd& q_full,
                            const Vector7& reference, double candidate_penalty) const {
  IkResult best;
  double best_cost = std::numeric_limits<double>::infinity();
  IkResult fallback;
  for (size_t i = 0; i < targets.size(); ++i) {
    IkResult r = solve(targets[i], q_full, reference);
    r.target_index = static_cast<int>(i);
    if (r.success) {
      const double cost = (r.q - reference).norm() + candidate_penalty * static_cast<double>(i);
      if (cost < best_cost) {
        best_cost = cost;
        best = r;
      }
    } else if (i == 0) {
      fallback = r;
    }
  }
  return best.success ? best : fallback;
}

}  // namespace g2
