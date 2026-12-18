#include <pinocchio/fwd.hpp>  // must come first (Boost configuration)

#include "g2/core/robot_model.hpp"

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

namespace g2 {

namespace pin = pinocchio;

struct RobotModel::Impl {
  RobotModelOptions options;
  pin::Model model;
  std::unique_ptr<pin::Data> data;  // mutable workspace (RobotModel is not thread-safe)
  std::vector<std::string> joint_names;  // in q order (one entry per model joint)
  std::array<int, kArmDof> arm_q{};
  std::array<int, kArmDof> arm_v{};
  pin::FrameIndex tcp_frame_id = 0;
  pin::JointIndex wrist_joint_id = 0;
  pin::SE3 wrist_M_tcp = pin::SE3::Identity();
  pin::Inertia wrist_inertia_original = pin::Inertia::Zero();
  double payload_mass = 0.0;
  Vector7 arm_lower = Vector7::Zero();
  Vector7 arm_upper = Vector7::Zero();

  static Pose toPose(const pin::SE3& m) {
    Pose p = Pose::Identity();
    p.linear() = m.rotation();
    p.translation() = m.translation();
    return p;
  }

  void checkConfiguration(const Eigen::VectorXd& q) const {
    if (q.size() != model.nq) {
      throw std::invalid_argument("RobotModel: configuration has size " + std::to_string(q.size()) +
                                  ", expected " + std::to_string(model.nq));
    }
  }
};

std::vector<std::string> RobotModel::defaultKeepJoints() {
  std::vector<std::string> keep = {"idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3",
                                   "idx04_body_joint4", "idx05_body_joint5", "idx11_head_joint1",
                                   "idx12_head_joint2", "idx13_head_joint3"};
  for (const auto& n : leftArmJointNames()) keep.push_back(n);
  for (const auto& n : rightArmJointNames()) keep.push_back(n);
  return keep;
}

namespace {

std::string readFile(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("RobotModel: cannot open URDF '" + path + "'");
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

// Adds <link name=tcp_frame/> + fixed joint to the URDF text if the link is missing.
std::string withTcpFrame(std::string xml, const RobotModelOptions& options) {
  if (xml.find("<link name=\"" + options.tcp_frame + "\"") != std::string::npos) return xml;
  if (xml.find("<link name=\"" + options.tcp_parent_frame + "\"") == std::string::npos) {
    throw std::runtime_error("RobotModel: URDF has neither '" + options.tcp_frame + "' nor '" +
                             options.tcp_parent_frame + "'");
  }
  const Eigen::Vector3d xyz = options.tcp_offset.translation();
  const Eigen::Vector3d ypr = options.tcp_offset.linear().eulerAngles(2, 1, 0);  // R = Rz(y) Ry(p) Rx(r)
  std::ostringstream os;
  os << std::setprecision(12) << "  <link name=\"" << options.tcp_frame << "\" />\n"
     << "  <joint name=\"" << options.tcp_frame << "_fixed_joint\" type=\"fixed\">\n"
     << "    <origin xyz=\"" << xyz.x() << " " << xyz.y() << " " << xyz.z() << "\" rpy=\"" << ypr[2] << " "
     << ypr[1] << " " << ypr[0] << "\" />\n"
     << "    <parent link=\"" << options.tcp_parent_frame << "\" />\n"
     << "    <child link=\"" << options.tcp_frame << "\" />\n"
     << "  </joint>\n";
  const size_t pos = xml.rfind("</robot>");
  if (pos == std::string::npos) throw std::runtime_error("RobotModel: malformed URDF (no </robot>)");
  xml.insert(pos, os.str());
  return xml;
}

}  // namespace

RobotModel::RobotModel(const RobotModelOptions& options) : impl_(std::make_unique<Impl>()) {
  Impl& m = *impl_;
  m.options = options;

  pin::Model full;
  pin::urdf::buildModelFromXML(withTcpFrame(readFile(options.urdf_path), options), full);

  std::vector<std::string> keep = options.keep_joints.empty() ? defaultKeepJoints() : options.keep_joints;
  // The arm must always be part of the model.
  for (const auto& n : leftArmJointNames()) {
    if (std::find(keep.begin(), keep.end(), n) == keep.end()) keep.push_back(n);
  }
  const std::set<std::string> keep_set(keep.begin(), keep.end());
  for (const auto& n : keep_set) {
    if (!full.existJointName(n)) {
      throw std::runtime_error("RobotModel: joint '" + n + "' not found in " + options.urdf_path);
    }
  }

  Eigen::VectorXd q_ref = pin::neutral(full);
  std::vector<pin::JointIndex> locked;
  for (pin::JointIndex j = 1; j < static_cast<pin::JointIndex>(full.njoints); ++j) {
    const std::string& name = full.names[j];
    if (keep_set.count(name) == 0) {
      locked.push_back(j);
    }
    const auto it = options.lock_values.find(name);
    if (it != options.lock_values.end() && full.joints[j].nq() == 1) {
      q_ref[full.idx_qs[j]] = it->second;
    }
  }
  m.model = pin::buildReducedModel(full, locked, q_ref);
  m.data = std::make_unique<pin::Data>(m.model);

  for (pin::JointIndex j = 1; j < static_cast<pin::JointIndex>(m.model.njoints); ++j) {
    if (m.model.joints[j].nq() != 1 || m.model.joints[j].nv() != 1) {
      throw std::runtime_error("RobotModel: only 1-DoF joints are supported in the reduced model ('" +
                               m.model.names[j] + "')");
    }
    m.joint_names.push_back(m.model.names[j]);
  }

  const auto& arm_names = leftArmJointNames();
  for (int i = 0; i < kArmDof; ++i) {
    const pin::JointIndex j = m.model.getJointId(arm_names[static_cast<size_t>(i)]);
    m.arm_q[static_cast<size_t>(i)] = m.model.idx_qs[j];
    m.arm_v[static_cast<size_t>(i)] = m.model.idx_vs[j];
    m.arm_lower[i] = m.model.lowerPositionLimit[m.model.idx_qs[j]];
    m.arm_upper[i] = m.model.upperPositionLimit[m.model.idx_qs[j]];
  }

  if (!m.model.existFrame(options.tcp_frame)) {
    throw std::runtime_error("RobotModel: TCP frame '" + options.tcp_frame + "' not found");
  }
  m.tcp_frame_id = m.model.getFrameId(options.tcp_frame);
  m.wrist_joint_id = m.model.getJointId(arm_names.back());
  m.wrist_inertia_original = m.model.inertias[m.wrist_joint_id];

  // Constant transform from the wrist joint frame to the TCP frame.
  const Eigen::VectorXd q0 = pin::neutral(m.model);
  pin::framesForwardKinematics(m.model, *m.data, q0);
  m.wrist_M_tcp = m.data->oMi[m.wrist_joint_id].actInv(m.data->oMf[m.tcp_frame_id]);
}

RobotModel::~RobotModel() = default;
RobotModel::RobotModel(RobotModel&&) noexcept = default;
RobotModel& RobotModel::operator=(RobotModel&&) noexcept = default;

int RobotModel::nq() const { return impl_->model.nq; }
int RobotModel::nv() const { return impl_->model.nv; }
const std::vector<std::string>& RobotModel::jointNames() const { return impl_->joint_names; }

int RobotModel::jointIndex(const std::string& name) const {
  if (!impl_->model.existJointName(name)) return -1;
  return impl_->model.idx_qs[impl_->model.getJointId(name)];
}

Eigen::VectorXd RobotModel::neutralConfiguration() const { return pin::neutral(impl_->model); }

void RobotModel::setNamed(Eigen::VectorXd& q, const std::vector<std::string>& names,
                          const Eigen::VectorXd& values) const {
  impl_->checkConfiguration(q);
  const size_t n = std::min(names.size(), static_cast<size_t>(values.size()));
  for (size_t i = 0; i < n; ++i) {
    const int idx = jointIndex(names[i]);
    if (idx >= 0) q[idx] = values[static_cast<Eigen::Index>(i)];
  }
}

void RobotModel::setNamed(Eigen::VectorXd& q, const std::map<std::string, double>& values) const {
  impl_->checkConfiguration(q);
  for (const auto& [name, value] : values) {
    const int idx = jointIndex(name);
    if (idx >= 0) q[idx] = value;
  }
}

Vector7 RobotModel::arm(const Eigen::VectorXd& q) const {
  impl_->checkConfiguration(q);
  Vector7 out;
  for (int i = 0; i < kArmDof; ++i) out[i] = q[impl_->arm_q[static_cast<size_t>(i)]];
  return out;
}

void RobotModel::setArm(Eigen::VectorXd& q, const Vector7& arm_q) const {
  impl_->checkConfiguration(q);
  for (int i = 0; i < kArmDof; ++i) q[impl_->arm_q[static_cast<size_t>(i)]] = arm_q[i];
}

Vector7 RobotModel::armTangent(const Eigen::VectorXd& v) const {
  Vector7 out;
  for (int i = 0; i < kArmDof; ++i) out[i] = v[impl_->arm_v[static_cast<size_t>(i)]];
  return out;
}

void RobotModel::setArmTangent(Eigen::VectorXd& v, const Vector7& arm_v) const {
  for (int i = 0; i < kArmDof; ++i) v[impl_->arm_v[static_cast<size_t>(i)]] = arm_v[i];
}

Vector7 RobotModel::armLowerLimits() const { return impl_->arm_lower; }
Vector7 RobotModel::armUpperLimits() const { return impl_->arm_upper; }

Vector7 RobotModel::armEffortLimits() const {
  Vector7 out;
  for (int i = 0; i < kArmDof; ++i) out[i] = impl_->model.effortLimit[impl_->arm_v[static_cast<size_t>(i)]];
  return out;
}

void RobotModel::restrictArmLimits(const Vector7& lower, const Vector7& upper) {
  impl_->arm_lower = impl_->arm_lower.cwiseMax(lower);
  impl_->arm_upper = impl_->arm_upper.cwiseMin(upper);
}

bool RobotModel::hasFrame(const std::string& frame) const { return impl_->model.existFrame(frame); }

Pose RobotModel::framePose(const Eigen::VectorXd& q, const std::string& frame) const {
  impl_->checkConfiguration(q);
  if (!impl_->model.existFrame(frame)) {
    throw std::invalid_argument("RobotModel: unknown frame '" + frame + "'");
  }
  const pin::FrameIndex id = impl_->model.getFrameId(frame);
  pin::framesForwardKinematics(impl_->model, *impl_->data, q);
  return Impl::toPose(impl_->data->oMf[id]);
}

int RobotModel::frameIndex(const std::string& frame) const {
  if (!impl_->model.existFrame(frame)) return -1;
  return static_cast<int>(impl_->model.getFrameId(frame));
}

void RobotModel::framePoses(const Eigen::VectorXd& q, const std::vector<int>& frames,
                            std::vector<Pose>& poses) const {
  impl_->checkConfiguration(q);
  pin::framesForwardKinematics(impl_->model, *impl_->data, q);
  poses.resize(frames.size());
  for (size_t i = 0; i < frames.size(); ++i) {
    const int id = frames[i];
    if (id < 0 || id >= static_cast<int>(impl_->model.frames.size())) {
      throw std::invalid_argument("RobotModel::framePoses: invalid frame index");
    }
    poses[i] = Impl::toPose(impl_->data->oMf[static_cast<pin::FrameIndex>(id)]);
  }
}

Pose RobotModel::relativePose(const Eigen::VectorXd& q, const std::string& from,
                              const std::string& to) const {
  impl_->checkConfiguration(q);
  for (const auto* f : {&from, &to}) {
    if (!impl_->model.existFrame(*f)) {
      throw std::invalid_argument("RobotModel: unknown frame '" + *f + "'");
    }
  }
  pin::framesForwardKinematics(impl_->model, *impl_->data, q);
  const pin::SE3& a = impl_->data->oMf[impl_->model.getFrameId(from)];
  const pin::SE3& b = impl_->data->oMf[impl_->model.getFrameId(to)];
  return Impl::toPose(a.actInv(b));
}

Pose RobotModel::tcpPose(const Eigen::VectorXd& q) const {
  impl_->checkConfiguration(q);
  pin::framesForwardKinematics(impl_->model, *impl_->data, q);
  return Impl::toPose(impl_->data->oMf[impl_->tcp_frame_id]);
}

const std::string& RobotModel::tcpFrame() const { return impl_->options.tcp_frame; }

Matrix6x7 RobotModel::tcpJacobian(const Eigen::VectorXd& q, bool local) const {
  impl_->checkConfiguration(q);
  Eigen::Matrix<double, 6, Eigen::Dynamic> j(6, impl_->model.nv);
  j.setZero();
  pin::computeFrameJacobian(impl_->model, *impl_->data, q, impl_->tcp_frame_id,
                            local ? pin::LOCAL : pin::LOCAL_WORLD_ALIGNED, j);
  Matrix6x7 out;
  for (int i = 0; i < kArmDof; ++i) out.col(i) = j.col(impl_->arm_v[static_cast<size_t>(i)]);
  return out;
}

Eigen::VectorXd RobotModel::gravity(const Eigen::VectorXd& q) const {
  impl_->checkConfiguration(q);
  return pin::computeGeneralizedGravity(impl_->model, *impl_->data, q);
}

Vector7 RobotModel::armGravity(const Eigen::VectorXd& q) const { return armTangent(gravity(q)); }

Eigen::VectorXd RobotModel::inverseDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                            const Eigen::VectorXd& a) const {
  impl_->checkConfiguration(q);
  return pin::rnea(impl_->model, *impl_->data, q, v, a);
}

Eigen::MatrixXd RobotModel::massMatrix(const Eigen::VectorXd& q) const {
  impl_->checkConfiguration(q);
  pin::crba(impl_->model, *impl_->data, q);
  Eigen::MatrixXd mass = impl_->data->M;
  // CRBA only fills the upper triangle.
  mass.triangularView<Eigen::StrictlyLower>() = mass.transpose().triangularView<Eigen::StrictlyLower>();
  return mass;
}

Matrix7 RobotModel::armMassMatrix(const Eigen::VectorXd& q) const {
  const Eigen::MatrixXd mass = massMatrix(q);
  Matrix7 out;
  for (int r = 0; r < kArmDof; ++r) {
    for (int c = 0; c < kArmDof; ++c) {
      out(r, c) = mass(impl_->arm_v[static_cast<size_t>(r)], impl_->arm_v[static_cast<size_t>(c)]);
    }
  }
  return out;
}

Eigen::VectorXd RobotModel::forwardDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                            const Eigen::VectorXd& tau) const {
  impl_->checkConfiguration(q);
  return pin::aba(impl_->model, *impl_->data, q, v, tau);
}

void RobotModel::setPayload(double mass, const Eigen::Vector3d& com_in_tcp) {
  Impl& m = *impl_;
  if (mass <= 0.0) {
    clearPayload();
    return;
  }
  const pin::SE3 tcp_M_com(Eigen::Matrix3d::Identity(), com_in_tcp);
  const pin::Inertia payload = pin::Inertia::FromSphere(mass, 0.04);
  m.model.inertias[m.wrist_joint_id] = m.wrist_inertia_original + (m.wrist_M_tcp * tcp_M_com).act(payload);
  m.payload_mass = mass;
}

void RobotModel::clearPayload() {
  impl_->model.inertias[impl_->wrist_joint_id] = impl_->wrist_inertia_original;
  impl_->payload_mass = 0.0;
}

double RobotModel::payloadMass() const { return impl_->payload_mass; }

const RobotModelOptions& RobotModel::options() const { return impl_->options; }

}  // namespace g2
