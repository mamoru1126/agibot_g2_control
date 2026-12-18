#include "g2/robot/gdk_robot.hpp"

#include "g2/core/logging.hpp"

#include "gdk/gdk.h"

#include <opencv2/imgproc.hpp>
#ifdef G2_HAVE_IMGCODECS
#include <opencv2/imgcodecs.hpp>
#endif

#include <chrono>
#include <cstring>
#include <iterator>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <utility>

namespace g2 {
namespace {

namespace gdk = agibot::gdk;
using SteadyClock = std::chrono::steady_clock;

// ---------------------------------------------------------------- DataView access
// GDK 4.2.5 documents Image::data_view only as a "raw pixel data view". The accessors below cover
// the usual layouts (data()/size(), data/size members, ptr/len, begin()/end()); adapt `bytesOf`
// if your GDK header uses something else.
template <typename T, typename = void>
struct HasDataSizeMethods : std::false_type {};
template <typename T>
struct HasDataSizeMethods<T, std::void_t<decltype(std::declval<const T&>().data()), decltype(std::declval<const T&>().size())>>
    : std::true_type {};
template <typename T, typename = void>
struct HasDataSizeMembers : std::false_type {};
template <typename T>
struct HasDataSizeMembers<T, std::void_t<decltype(std::declval<const T&>().data + 0), decltype(std::declval<const T&>().size + 0)>>
    : std::true_type {};
template <typename T, typename = void>
struct HasPtrLenMembers : std::false_type {};
template <typename T>
struct HasPtrLenMembers<T, std::void_t<decltype(std::declval<const T&>().ptr + 0), decltype(std::declval<const T&>().len + 0)>>
    : std::true_type {};
template <typename T, typename = void>
struct HasBeginEnd : std::false_type {};
template <typename T>
struct HasBeginEnd<T, std::void_t<decltype(&*std::declval<const T&>().begin()), decltype(std::declval<const T&>().end())>>
    : std::true_type {};
template <typename>
inline constexpr bool kAlwaysFalse = false;

template <typename View>
std::pair<const uint8_t*, size_t> bytesOf(const View& v) {
  if constexpr (HasDataSizeMethods<View>::value) {
    using Elem = std::remove_cv_t<std::remove_pointer_t<decltype(v.data())>>;
    constexpr size_t kElem = std::is_void_v<Elem> ? 1 : sizeof(std::conditional_t<std::is_void_v<Elem>, char, Elem>);
    return {reinterpret_cast<const uint8_t*>(v.data()), static_cast<size_t>(v.size()) * kElem};
  } else if constexpr (HasDataSizeMembers<View>::value) {
    return {reinterpret_cast<const uint8_t*>(v.data), static_cast<size_t>(v.size)};
  } else if constexpr (HasPtrLenMembers<View>::value) {
    return {reinterpret_cast<const uint8_t*>(v.ptr), static_cast<size_t>(v.len)};
  } else if constexpr (HasBeginEnd<View>::value) {
    const auto* first = &*v.begin();
    return {reinterpret_cast<const uint8_t*>(first), static_cast<size_t>(std::distance(v.begin(), v.end())) * sizeof(*first)};
  } else {
    static_assert(kAlwaysFalse<View>, "Unknown gdk::DataView layout: adapt bytesOf() in gdk_robot.cpp");
    return {nullptr, 0};
  }
}

const char* resName(gdk::GDKRes r) {
  switch (r) {
    case gdk::GDKRes::kSuccess:
      return "kSuccess";
    case gdk::GDKRes::kInvalidInput:
      return "kInvalidInput";
    case gdk::GDKRes::kInvalidOutput:
      return "kInvalidOutput";
    case gdk::GDKRes::kTimeout:
      return "kTimeout";
    case gdk::GDKRes::kNotInitialized:
      return "kNotInitialized";
    case gdk::GDKRes::kAlreadyInitialized:
      return "kAlreadyInitialized";
    default:
      return "error";
  }
}

bool ok(gdk::GDKRes r, const char* what) {
  if (r == gdk::GDKRes::kSuccess) return true;
  G2_WARN("GDK " << what << " 失敗: " << resName(r) << " (" << static_cast<int>(r) << ")");
  return false;
}

Pose toPose(const gdk::Transform& t) {
  Pose p = Pose::Identity();
  p.linear() = Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z).normalized().toRotationMatrix();
  p.translation() = Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
  return p;
}

Pose mountPose(const CameraConfig& c) {
  Pose p = Pose::Identity();
  p.linear() = c.rotation.toRotationMatrix();
  p.translation() = c.translation;
  return p;
}

// Uncompressed or encoded colour image -> BGR.
cv::Mat toBgr(const gdk::Image& img) {
  const auto [data, size] = bytesOf(img.data_view);
  if (data == nullptr || size == 0) return {};
  const int w = static_cast<int>(img.width);
  const int h = static_cast<int>(img.height);
  if (img.encoding != gdk::Image::Encoding::UNCOMPRESSED) {
#ifdef G2_HAVE_IMGCODECS
    const cv::Mat buf(1, static_cast<int>(size), CV_8UC1, const_cast<uint8_t*>(data));
    return cv::imdecode(buf, cv::IMREAD_COLOR);
#else
    G2_ERROR("圧縮画像のデコードには OpenCV imgcodecs が必要です");
    return {};
#endif
  }
  using CF = gdk::Image::ColorFormat;
  const auto wrap = [&](int type, size_t channels) -> cv::Mat {
    if (size < static_cast<size_t>(w) * h * channels) return {};
    return cv::Mat(h, w, type, const_cast<uint8_t*>(data));
  };
  cv::Mat out;
  switch (img.color_format) {
    case CF::RGB:
      if (auto m = wrap(CV_8UC3, 3); !m.empty()) cv::cvtColor(m, out, cv::COLOR_RGB2BGR);
      break;
    case CF::BGR:
      if (auto m = wrap(CV_8UC3, 3); !m.empty()) out = m.clone();
      break;
    case CF::RGBA:
      if (auto m = wrap(CV_8UC4, 4); !m.empty()) cv::cvtColor(m, out, cv::COLOR_RGBA2BGR);
      break;
    case CF::BGRA:
      if (auto m = wrap(CV_8UC4, 4); !m.empty()) cv::cvtColor(m, out, cv::COLOR_BGRA2BGR);
      break;
    case CF::GRAY8:
      if (auto m = wrap(CV_8UC1, 1); !m.empty()) cv::cvtColor(m, out, cv::COLOR_GRAY2BGR);
      break;
    case CF::NV12:
      if (size >= static_cast<size_t>(w) * h * 3 / 2) {
        cv::cvtColor(cv::Mat(h * 3 / 2, w, CV_8UC1, const_cast<uint8_t*>(data)), out, cv::COLOR_YUV2BGR_NV12);
      }
      break;
    case CF::NV21:
      if (size >= static_cast<size_t>(w) * h * 3 / 2) {
        cv::cvtColor(cv::Mat(h * 3 / 2, w, CV_8UC1, const_cast<uint8_t*>(data)), out, cv::COLOR_YUV2BGR_NV21);
      }
      break;
    default:
      G2_ERROR("未対応のカラーフォーマット: " << static_cast<int>(img.color_format));
  }
  return out;
}

// Depth image -> metres (CV_32FC1, 0 = invalid).
cv::Mat toDepth(const gdk::Image& img, double scale, double max_depth) {
  const auto [data, size] = bytesOf(img.data_view);
  if (data == nullptr || size == 0) return {};
  const int w = static_cast<int>(img.width);
  const int h = static_cast<int>(img.height);
  if (img.encoding != gdk::Image::Encoding::UNCOMPRESSED) {
#ifdef G2_HAVE_IMGCODECS
    const cv::Mat buf(1, static_cast<int>(size), CV_8UC1, const_cast<uint8_t*>(data));
    const cv::Mat raw = cv::imdecode(buf, cv::IMREAD_UNCHANGED);
    if (raw.type() == CV_16UC1) return depthToMeters(raw, scale, max_depth);
#endif
    G2_ERROR("圧縮された深度画像には対応していません");
    return {};
  }
  if (img.bit_depth == 32 && size >= static_cast<size_t>(w) * h * 4) {
    cv::Mat out(h, w, CV_32FC1);
    std::memcpy(out.data, data, static_cast<size_t>(w) * h * 4);
    cv::patchNaNs(out, 0.0);
    cv::threshold(out, out, max_depth, 0.0, cv::THRESH_TOZERO_INV);
    return out;
  }
  if (size >= static_cast<size_t>(w) * h * 2) {
    const cv::Mat raw(h, w, CV_16UC1, const_cast<uint8_t*>(data));
    return depthToMeters(raw, scale, max_depth);
  }
  return {};
}

std::optional<CameraIntrinsics> toIntrinsics(const gdk::CameraIntrinsic& in, int width, int height) {
  if (in.intrinsic.size() < 4) return std::nullopt;
  CameraIntrinsics k;
  k.width = width;
  k.height = height;
  k.fx = in.intrinsic[0];
  k.fy = in.intrinsic[1];
  k.cx = in.intrinsic[2];
  k.cy = in.intrinsic[3];
  k.distortion.assign(in.distortion.begin(), in.distortion.end());
  return k;
}

}  // namespace

struct GdkRobot::Impl {
  AppConfig config;
  bool initialized = false;
  std::unique_ptr<gdk::Robot> robot;
  std::unique_ptr<gdk::Camera> camera;
  std::unique_ptr<gdk::TF> tf;
  SteadyClock::time_point t0 = SteadyClock::now();
  std::vector<double> right_arm_hold;
  std::optional<Pose> head_mount, hand_mount;                    // colour optical frame in the parent link
  std::optional<Pose> head_color_T_depth, hand_color_T_depth;
  std::optional<gdk::CameraIntrinsic> head_color_k, head_depth_k, hand_color_k, hand_depth_k;
};

GdkRobot::GdkRobot(const AppConfig& config) : impl_(std::make_unique<Impl>()) { impl_->config = config; }

GdkRobot::~GdkRobot() { disconnect(); }

bool GdkRobot::connect(std::string* error) {
  Impl& m = *impl_;
  if (m.initialized) return true;
  const gdk::GDKRes init = gdk::GDKInit();
  if (init != gdk::GDKRes::kSuccess && init != gdk::GDKRes::kAlreadyInitialized) {
    if (error) *error = std::string("GDKInit failed: ") + resName(init);
    return false;
  }
  m.initialized = true;
  m.robot = std::make_unique<gdk::Robot>();
  m.camera = std::make_unique<gdk::Camera>(std::vector<gdk::CameraType>{
      gdk::CameraType::kHeadColor, gdk::CameraType::kHeadDepth, gdk::CameraType::kHandLeftColor,
      gdk::CameraType::kHandLeftDepth});
  m.tf = std::make_unique<gdk::TF>();
  std::this_thread::sleep_for(std::chrono::seconds(1));  // the objects connect asynchronously (DDS)
  m.t0 = SteadyClock::now();

  gdk::JointStates js;
  if (!ok(m.robot->GetJointStates(js), "GetJointStates")) {
    if (error) *error = "GetJointStates に失敗しました (ロボットとの接続を確認してください)";
    return false;
  }
  std::unordered_map<std::string, double> pos;
  for (const auto& s : js.states) pos[s.name] = s.motor_position;
  for (const auto& n : leftArmJointNames()) {
    if (!pos.count(n)) {
      if (error) *error = "関節 " + n + " が GetJointStates に含まれていません";
      return false;
    }
  }
  m.right_arm_hold.clear();
  for (const auto& n : rightArmJointNames()) m.right_arm_hold.push_back(pos.count(n) ? pos[n] : 0.0);

  // Calibrated extrinsics (fall back to the configuration file).
  gdk::Transform t;
  if (ok(m.tf->GetTfFromSensor(gdk::SensorExtrinsicType::kHeadRGBDToHeadLink3, t), "GetTfFromSensor(head)")) {
    m.head_mount = toPose(t);
  }
  if (ok(m.tf->GetTfFromSensor(gdk::SensorExtrinsicType::kLeftHandRGBDToArmLEndLink, t), "GetTfFromSensor(hand)")) {
    m.hand_mount = toPose(t);
  }
  if (ok(m.tf->GetTfFromSensor(gdk::SensorExtrinsicType::kHeadDepthToHeadColor, t), "GetTfFromSensor(head depth)")) {
    m.head_color_T_depth = toPose(t);
  }
  if (ok(m.tf->GetTfFromSensor(gdk::SensorExtrinsicType::kLeftHandDepthToLeftHandColor, t),
         "GetTfFromSensor(hand depth)")) {
    m.hand_color_T_depth = toPose(t);
  }
  gdk::CameraIntrinsic k;
  if (ok(m.camera->GetCameraIntrinsic(gdk::CameraType::kHeadColor, k), "GetCameraIntrinsic(head color)")) m.head_color_k = k;
  if (ok(m.camera->GetCameraIntrinsic(gdk::CameraType::kHeadDepth, k), "GetCameraIntrinsic(head depth)")) m.head_depth_k = k;
  if (ok(m.camera->GetCameraIntrinsic(gdk::CameraType::kHandLeftColor, k), "GetCameraIntrinsic(hand color)")) m.hand_color_k = k;
  if (ok(m.camera->GetCameraIntrinsic(gdk::CameraType::kHandLeftDepth, k), "GetCameraIntrinsic(hand depth)")) m.hand_depth_k = k;
  if (!m.head_mount) G2_WARN("頭カメラの外部パラメータを GDK から取得できないため設定ファイルの値を使います");
  if (!m.hand_mount) G2_WARN("手先カメラの外部パラメータを GDK から取得できないため設定ファイルの値を使います");

  const RobotHealth h = health();
  if (!h.ok) {
    if (error) *error = h.message;
    return false;
  }
  return true;
}

void GdkRobot::disconnect() {
  Impl& m = *impl_;
  if (!m.initialized) return;
  m.camera.reset();
  m.tf.reset();
  m.robot.reset();
  gdk::GDKRelease();
  m.initialized = false;
}

bool GdkRobot::readState(RobotState& state) {
  gdk::JointStates js;
  if (!impl_->robot || impl_->robot->GetJointStates(js) != gdk::GDKRes::kSuccess) return false;
  state.stamp = static_cast<double>(js.timestamp) * 1e-9;
  state.joints.clear();
  for (const auto& s : js.states) state.joints[s.name] = JointReading{s.motor_position, s.motor_velocity, s.effort};
  return true;
}

bool GdkRobot::readGripper(GripperState& state) {
  gdk::DualEndState es;
  if (!impl_->robot || impl_->robot->GetEndState(es) != gdk::GDKRes::kSuccess) return false;
  if (es.left_end_state.end_states.empty()) return false;
  const auto& motor = es.left_end_state.end_states.front();
  state.position = motor.position;
  state.velocity = motor.velocity;
  state.effort = motor.effort;
  state.valid = true;
  return true;
}

RobotHealth GdkRobot::health() {
  RobotHealth h;
  gdk::WholeBodyStatus st;
  if (!impl_->robot || impl_->robot->GetWholeBodyStatus(st) != gdk::GDKRes::kSuccess) {
    h.ok = false;
    h.message = "GetWholeBodyStatus failed";
    return h;
  }
  if (st.left_arm_estop) {
    h.ok = false;
    h.message = "left arm emergency stop";
  } else if (st.left_arm_error != 0) {
    h.ok = false;
    h.message = "left arm error code " + std::to_string(static_cast<long long>(st.left_arm_error));
  } else if (st.left_end_error != 0) {
    h.ok = false;
    h.message = "left gripper error code " + std::to_string(static_cast<long long>(st.left_end_error));
  }
  return h;
}

std::optional<std::pair<Vector7, Vector7>> GdkRobot::leftArmLimits() {
  std::unordered_map<std::string, gdk::JointLimit> limits;
  if (!impl_->robot || impl_->robot->GetJointLimits(limits) != gdk::GDKRes::kSuccess) return std::nullopt;
  Vector7 lo, hi;
  for (int i = 0; i < kArmDof; ++i) {
    const auto it = limits.find(leftArmJointNames()[static_cast<size_t>(i)]);
    if (it == limits.end()) return std::nullopt;
    lo[i] = it->second.min;
    hi[i] = it->second.max;
  }
  return std::make_pair(lo, hi);
}

bool GdkRobot::setControlMode(ControlMode mode) {
  return impl_->robot && ok(impl_->robot->SetControlMode(static_cast<uint8_t>(mode)), "SetControlMode");
}

bool GdkRobot::setJointImpedance(const Vector7& kp) {
  if (!impl_->robot) return false;
  std::vector<gdk::Impedance> imps(kArmDof);
  for (int i = 0; i < kArmDof; ++i) imps[static_cast<size_t>(i)].kp = kp[i];
  return ok(impl_->robot->SetJointImpedance(imps, 0), "SetJointImpedance");
}

bool GdkRobot::setPayload(double mass, const Eigen::Vector3d& com_in_flange) {
  if (!impl_->robot) return false;
  gdk::PayloadInfo info;
  info.left_arm.mass = mass;
  info.left_arm.center_of_mass = {com_in_flange.x(), com_in_flange.y(), com_in_flange.z()};
  const double inertia = mass > 0.0 ? 0.4 * mass * 0.035 * 0.035 : 0.0;  // ~solid sphere of 3.5 cm radius
  info.left_arm.inertia = {inertia, 0.0, 0.0, 0.0, inertia, 0.0, 0.0, 0.0, inertia};
  return ok(impl_->robot->SetPayload(info), "SetPayload");
}

bool GdkRobot::servoLeftArm(const Vector7& q, double control_period) {
  if (!impl_->robot) return false;
  std::vector<double> positions(q.data(), q.data() + kArmDof);
  positions.insert(positions.end(), impl_->right_arm_hold.begin(), impl_->right_arm_hold.end());
  return ok(impl_->robot->MoveArmJointServo(positions, control_period, 0), "MoveArmJointServo");
}

bool GdkRobot::commandGripper(double position, double velocity) {
  if (!impl_->robot) return false;
  return ok(impl_->robot->MoveEndEffectorJoint({position}, {velocity}, impl_->config.gripper.group),
            "MoveEndEffectorJoint");
}

CameraMount GdkRobot::cameraMount(CameraId camera) const {
  const bool head = camera == CameraId::kHead;
  const CameraConfig& c = head ? impl_->config.head_camera : impl_->config.hand_camera;
  const std::optional<Pose>& calib = head ? impl_->head_mount : impl_->hand_mount;
  return CameraMount{c.parent_frame, calib ? *calib : mountPose(c)};
}

bool GdkRobot::captureRgbd(CameraId camera, RgbdFrame& frame, double timeout) {
  Impl& m = *impl_;
  if (!m.camera) return false;
  const bool head = camera == CameraId::kHead;
  const CameraConfig& c = head ? m.config.head_camera : m.config.hand_camera;
  const gdk::CameraType color_type = head ? gdk::CameraType::kHeadColor : gdk::CameraType::kHandLeftColor;
  const gdk::CameraType depth_type = head ? gdk::CameraType::kHeadDepth : gdk::CameraType::kHandLeftDepth;
  const float timeout_ms = static_cast<float>(timeout * 1000.0);

  auto color = std::make_shared<gdk::Image>();
  if (!ok(m.camera->GetLatestImage(color_type, timeout_ms, color), "GetLatestImage(color)") || !color) return false;
  auto depth = std::make_shared<gdk::Image>();
  if (!ok(m.camera->GetNearestImage(depth_type, color->timestamp_ns, timeout_ms, depth), "GetNearestImage(depth)") ||
      !depth) {
    if (!head) {
      G2_ERROR("手先の深度画像を取得できません。手先深度カメラは GDK の develop モードで有効になります "
               "(docs/real_robot.md を参照)");
    }
    return false;
  }

  frame.color = toBgr(*color);
  cv::Mat depth_m = toDepth(*depth, c.depth_scale, c.max_depth);
  if (frame.color.empty() || depth_m.empty()) {
    G2_ERROR(cameraName(camera) << ": 画像の変換に失敗しました");
    return false;
  }
  const auto& ck_raw = head ? m.head_color_k : m.hand_color_k;
  const auto& dk_raw = head ? m.head_depth_k : m.hand_depth_k;
  CameraIntrinsics color_k = intrinsicsFromConfig(c);
  if (ck_raw) {
    if (auto k = toIntrinsics(*ck_raw, frame.color.cols, frame.color.rows)) color_k = *k;
  }
  color_k.width = frame.color.cols;
  color_k.height = frame.color.rows;
  CameraIntrinsics depth_k = color_k;
  if (dk_raw) {
    if (auto k = toIntrinsics(*dk_raw, depth_m.cols, depth_m.rows)) depth_k = *k;
  }
  depth_k.width = depth_m.cols;
  depth_k.height = depth_m.rows;
  const std::optional<Pose>& color_T_depth = head ? m.head_color_T_depth : m.hand_color_T_depth;
  // Register the depth image to the colour camera (no-op geometry when already aligned).
  frame.depth = registerDepthToColor(depth_m, depth_k, color_k, color_T_depth ? *color_T_depth : Pose::Identity());
  frame.intrinsics = color_k;
  frame.stamp = static_cast<double>(color->timestamp_ns) * 1e-9;
  return true;
}

double GdkRobot::now() { return std::chrono::duration<double>(SteadyClock::now() - impl_->t0).count(); }

bool GdkRobot::sleepUntil(double t) {
  std::this_thread::sleep_until(impl_->t0 + std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(t)));
  return true;
}

}  // namespace g2
