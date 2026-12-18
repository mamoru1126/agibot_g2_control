#include "g2/core/trajectory.hpp"

#include "g2/core/geometry.hpp"
#include "g2/core/logging.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace g2 {

double SampledTrajectory::maxJointSpeed() const {
  double v = 0.0;
  for (size_t i = 1; i < points.size(); ++i) {
    v = std::max(v, (points[i] - points[i - 1]).cwiseAbs().maxCoeff() / dt);
  }
  return v;
}

void SampledTrajectory::append(const SampledTrajectory& other) {
  if (other.points.empty()) return;
  size_t start = 0;
  if (!points.empty() && (points.back() - other.points.front()).cwiseAbs().maxCoeff() < 1e-9) {
    start = 1;
  }
  points.insert(points.end(), other.points.begin() + static_cast<long>(start), other.points.end());
}

double minimumJerkDuration(const Vector7& q0, const Vector7& q1, const JointMoveLimits& limits) {
  // s(t) = 10 t^3 - 15 t^4 + 6 t^5: peak velocity 1.875 d/T, peak acceleration 5.7735 d/T^2.
  const double d = (q1 - q0).cwiseAbs().maxCoeff();
  const double t_vel = 1.875 * d / std::max(limits.max_velocity, 1e-6);
  const double t_acc = std::sqrt(5.7735 * d / std::max(limits.max_acceleration, 1e-6));
  return std::max({limits.min_duration, t_vel, t_acc});
}

SampledTrajectory planJointMove(const Vector7& q0, const Vector7& q1, const JointMoveLimits& limits,
                                double dt) {
  SampledTrajectory traj;
  traj.dt = dt;
  const double duration = minimumJerkDuration(q0, q1, limits);
  const int steps = std::max(1, static_cast<int>(std::ceil(duration / dt)));
  traj.points.reserve(static_cast<size_t>(steps) + 1);
  for (int k = 0; k <= steps; ++k) {
    const double s = minimumJerk(static_cast<double>(k) / steps);
    traj.points.push_back(q0 + s * (q1 - q0));
  }
  return traj;
}

SampledTrajectory planHold(const Vector7& q, double duration, double dt) {
  SampledTrajectory traj;
  traj.dt = dt;
  const int steps = std::max(1, static_cast<int>(std::ceil(duration / dt)));
  traj.points.assign(static_cast<size_t>(steps) + 1, q);
  return traj;
}

CartesianPlanResult planCartesianLine(const RobotModel& model, const IkSolver& ik,
                                      const Eigen::VectorXd& q_full, const Vector7& q_start,
                                      const Pose& goal, const CartesianMoveOptions& options, double dt) {
  CartesianPlanResult result;
  Eigen::VectorXd q = q_full;
  model.setArm(q, q_start);
  const Pose start = model.tcpPose(q);

  const double distance = (goal.translation() - start.translation()).norm();
  const double angle = rotationAngle(start.linear(), goal.linear());
  // Average speed of a minimum-jerk profile is half its peak; use average-speed limits here.
  double duration = std::max({options.min_duration, distance / std::max(options.linear_speed, 1e-6),
                              angle / std::max(options.angular_speed, 1e-6)});

  for (int attempt = 0; attempt < 3; ++attempt) {
    const int steps = std::max(1, static_cast<int>(std::ceil(duration / dt)));
    SampledTrajectory traj;
    traj.dt = dt;
    traj.points.reserve(static_cast<size_t>(steps) + 1);
    traj.points.push_back(q_start);
    Vector7 prev = q_start;
    bool ok = true;
    for (int k = 1; k <= steps; ++k) {
      const double s = minimumJerk(static_cast<double>(k) / steps);
      const Pose target = interpolatePose(start, goal, s);
      // Bounded self-motion away from joint limits, then converge on the pose without nullspace terms.
      const Vector7 seed = ik.clampToLimits(prev + ik.nullspaceStep(q_full, prev, q_start, options.nullspace_step));
      const IkResult r = ik.solveFrom(target, q_full, seed, options.ik_iterations, nullptr,
                                      options.ik_position_tolerance, options.ik_rotation_tolerance,
                                      /*use_nullspace=*/false);
      // Near-singular configurations converge slowly: accept a small residual.
      const bool acceptable = r.success || (r.position_error < ik.options().position_tolerance &&
                                            r.rotation_error < ik.options().rotation_tolerance);
      if (!acceptable) {
        std::ostringstream os;
        os << "IK failed at s=" << s << " (position error " << r.position_error << " m, rotation error "
           << r.rotation_error << " rad)";
        G2_DEBUG("cartesian line IK failure: q=" << r.q.transpose() << " lower-dist="
                 << (r.q - ik.lowerBound()).transpose() << " upper-dist=" << (ik.upperBound() - r.q).transpose());
        result.error = os.str();
        ok = false;
        break;
      }
      if ((r.q - prev).cwiseAbs().maxCoeff() > options.max_joint_step) {
        std::ostringstream os;
        os << "joint jump " << (r.q - prev).cwiseAbs().maxCoeff() << " rad at s=" << s
           << " (singularity or branch change)";
        result.error = os.str();
        ok = false;
        break;
      }
      traj.points.push_back(r.q);
      prev = r.q;
    }
    if (!ok) return result;

    const double peak = traj.maxJointSpeed();
    if (logLevel() == LogLevel::kDebug) {
      size_t worst = 1;
      int joint = 0;
      double step = 0.0;
      for (size_t i = 1; i < traj.points.size(); ++i) {
        int j = 0;
        const double d = (traj.points[i] - traj.points[i - 1]).cwiseAbs().maxCoeff(&j);
        if (d > step) {
          step = d;
          worst = i;
          joint = j;
        }
      }
      G2_DEBUG("cartesian line: " << traj.points.size() << " samples, peak joint speed " << peak << " rad/s (joint "
                                  << joint + 1 << ", sample " << worst << "), q_start " << q_start.transpose()
                                  << ", q_goal " << traj.points.back().transpose());
    }
    if (peak <= options.limits.max_velocity * 1.02) {
      result.success = true;
      result.error.clear();
      result.trajectory = std::move(traj);
      return result;
    }
    // Too fast in joint space (e.g. near a singularity): slow down and resample.
    duration *= std::clamp(peak / options.limits.max_velocity * 1.15, 1.2, 4.0);
  }
  result.error = "joint velocity limit could not be met";
  return result;
}

}  // namespace g2
