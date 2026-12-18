#include "g2/robot/scene.hpp"

#include "g2/core/robot_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace g2 {
namespace {

Pose translation(double x, double y, double z) {
  Pose p = Pose::Identity();
  p.translation() = Eigen::Vector3d(x, y, z);
  return p;
}

OrientedBox boxFromBounds(const Eigen::Vector3d& lo, const Eigen::Vector3d& hi) {
  OrientedBox b;
  b.pose = translation(0.5 * (lo.x() + hi.x()), 0.5 * (lo.y() + hi.y()), 0.5 * (lo.z() + hi.z()));
  b.half = 0.5 * (hi - lo);
  return b;
}

cv::Vec3b shade(const Eigen::Vector3d& rgb, const Eigen::Vector3d& normal, const Eigen::Vector3d& light) {
  const double lambert = std::max(0.0, normal.normalized().dot(light));
  const double k = 0.45 + 0.55 * lambert;
  const auto c = [&](double v) { return static_cast<uint8_t>(std::clamp(v * k, 0.0, 255.0)); };
  return cv::Vec3b(c(rgb.z()), c(rgb.y()), c(rgb.x()));  // BGR
}

}  // namespace

bool OrientedBox::contains(const Eigen::Vector3d& p, double margin) const {
  const Eigen::Vector3d local = pose.inverse() * p;
  return std::abs(local.x()) <= half.x() + margin && std::abs(local.y()) <= half.y() + margin &&
         std::abs(local.z()) <= half.z() + margin;
}

std::optional<double> OrientedBox::intersect(const Eigen::Vector3d& origin, const Eigen::Vector3d& dir,
                                             Eigen::Vector3d* normal, double* t_exit) const {
  const Eigen::Matrix3d r = pose.linear();
  const Eigen::Vector3d o = r.transpose() * (origin - pose.translation());
  const Eigen::Vector3d d = r.transpose() * dir;
  double t_min = -std::numeric_limits<double>::infinity();
  double t_max = std::numeric_limits<double>::infinity();
  int axis = -1;
  double sign = 0.0;
  for (int i = 0; i < 3; ++i) {
    if (std::abs(d[i]) < 1e-12) {
      if (std::abs(o[i]) > half[i]) return std::nullopt;
      continue;
    }
    double t1 = (-half[i] - o[i]) / d[i];
    double t2 = (half[i] - o[i]) / d[i];
    double s = -1.0;  // entering through the -half face
    if (t1 > t2) {
      std::swap(t1, t2);
      s = 1.0;
    }
    if (t1 > t_min) {
      t_min = t1;
      axis = i;
      sign = s;
    }
    t_max = std::min(t_max, t2);
  }
  if (t_max < std::max(t_min, 0.0)) return std::nullopt;
  if (t_exit) *t_exit = t_max;
  if (normal && axis >= 0) {
    Eigen::Vector3d n = Eigen::Vector3d::Zero();
    n[axis] = sign;
    *normal = r * n;
  }
  return t_min;
}

std::vector<Eigen::Vector3d> OrientedBox::samplePoints(int n_per_axis) const {
  std::vector<Eigen::Vector3d> pts;
  const int n = std::max(2, n_per_axis);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      for (int k = 0; k < n; ++k) {
        const Eigen::Vector3d s(-1.0 + 2.0 * i / (n - 1), -1.0 + 2.0 * j / (n - 1), -1.0 + 2.0 * k / (n - 1));
        pts.push_back(pose * half.cwiseProduct(s));
      }
    }
  }
  return pts;
}

double BunGeometry::radiusAt(double z_above_bottom) const {
  if (z_above_bottom < 0.0 || z_above_bottom > height) return 0.0;
  const double s = z_above_bottom / height;
  return 0.5 * diameter * std::sqrt(std::max(0.0, 1.0 - s * s));
}

std::optional<double> BunGeometry::intersect(const Eigen::Vector3d& origin, const Eigen::Vector3d& dir,
                                             Eigen::Vector3d* normal) const {
  const double a2 = 0.25 * diameter * diameter;
  const double h2 = height * height;
  const Eigen::Vector3d o = origin - bottom;
  const double qa = (dir.x() * dir.x() + dir.y() * dir.y()) / a2 + dir.z() * dir.z() / h2;
  const double qb = 2.0 * (o.x() * dir.x() + o.y() * dir.y()) / a2 + 2.0 * o.z() * dir.z() / h2;
  const double qc = (o.x() * o.x() + o.y() * o.y()) / a2 + o.z() * o.z() / h2 - 1.0;
  const double disc = qb * qb - 4.0 * qa * qc;
  if (disc < 0.0 || qa <= 0.0) return std::nullopt;
  const double sq = std::sqrt(disc);
  for (const double t : {(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)}) {
    if (t <= 0.0) continue;
    const Eigen::Vector3d p = o + t * dir;
    if (p.z() < 0.0) continue;
    if (normal) *normal = Eigen::Vector3d(p.x() / a2, p.y() / a2, p.z() / h2).normalized();
    return t;
  }
  return std::nullopt;
}

std::vector<Eigen::Vector3d> BunGeometry::surfacePoints() const {
  std::vector<Eigen::Vector3d> pts;
  for (int i = 0; i < 12; ++i) {
    const double ang = 2.0 * M_PI * i / 12.0;
    const Eigen::Vector2d dir(std::cos(ang), std::sin(ang));
    const double r0 = 0.49 * diameter;
    pts.push_back(bottom + Eigen::Vector3d(r0 * dir.x(), r0 * dir.y(), 0.002));
    const double r1 = radiusAt(0.5 * height);
    pts.push_back(bottom + Eigen::Vector3d(r1 * dir.x(), r1 * dir.y(), 0.5 * height));
  }
  pts.push_back(bottom + Eigen::Vector3d(0.0, 0.0, height));
  return pts;
}

std::vector<OrientedBox> omnipickerCollisionBoxes() {
  return {
      boxFromBounds({-0.071, -0.031, -0.087}, {0.062, 0.031, 0.012}),   // fingers (open)
      boxFromBounds({-0.040, -0.029, -0.130}, {0.040, 0.029, -0.047}),  // gripper base
      boxFromBounds({-0.054, -0.125, -0.141}, {0.024, -0.029, -0.052}),  // wrist camera
      boxFromBounds({-0.047, -0.047, -0.145}, {0.047, 0.047, -0.125}),  // flange / camera bracket
  };
}

double torsoLeftForearmSeparation(const RobotModel& model, const Eigen::VectorXd& q) {
  // Bounds enclose the pinned model's visual and collision shapes. Keep the larger visual
  // envelope until a narrow-phase check covering both representations is available.
  OrientedBox torso = boxFromBounds({-0.201, -0.166, -0.016}, {0.148, 0.166, 0.567});
  OrientedBox forearm = boxFromBounds({-0.056, -0.081, 0.102}, {0.054, 0.081, 0.342});
  torso.pose = model.framePose(q, "body_link5") * torso.pose;
  forearm.pose = model.framePose(q, "arm_l_link5") * forearm.pose;

  const Eigen::Vector3d delta = forearm.pose.translation() - torso.pose.translation();
  double separation = -std::numeric_limits<double>::infinity();
  const auto test_axis = [&](const Eigen::Vector3d& axis) {
    const double length = axis.norm();
    if (length < 1e-12) return;
    const Eigen::Vector3d n = axis / length;
    const double a = (torso.pose.linear().transpose() * n).cwiseAbs().dot(torso.half);
    const double b = (forearm.pose.linear().transpose() * n).cwiseAbs().dot(forearm.half);
    separation = std::max(separation, std::abs(n.dot(delta)) - a - b);
  };
  for (int i = 0; i < 3; ++i) {
    test_axis(torso.pose.linear().col(i));
    test_axis(forearm.pose.linear().col(i));
    for (int j = 0; j < 3; ++j) {
      test_axis(torso.pose.linear().col(i).cross(forearm.pose.linear().col(j)));
    }
  }
  return separation;
}

Scene::Scene(const AppConfig& config) : table_height_(config.scene.table_height) {
  const SceneConfig& sc = config.scene;
  table_.pose = translation(sc.table_center.x(), sc.table_center.y(), sc.table_height - 0.025);
  table_.half = Eigen::Vector3d(0.5 * sc.table_size.x(), 0.5 * sc.table_size.y(), 0.025);

  const ToasterConfig& t = config.toaster;
  Pose toaster = Pose::Identity();
  toaster.linear() = Eigen::AngleAxisd(t.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  toaster.translation() = t.base_center;
  const double front = 0.5 * t.body_size.x();
  body_.pose = toaster * translation(0.0, 0.0, 0.5 * t.body_size.z());
  body_.half = 0.5 * t.body_size;
  cavity_.pose = toaster * translation(front - 0.5 * t.cavity_size.x(), t.cavity_lateral_offset,
                                       t.cavity_floor_height + 0.5 * t.cavity_size.z());
  cavity_.half = 0.5 * t.cavity_size;
  opening_ = cavity_;
  opening_.pose = toaster * translation(front - 0.5 * t.cavity_size.x() + 0.025, t.cavity_lateral_offset,
                                        t.cavity_floor_height + 0.5 * t.cavity_size.z());
  opening_.half.x() += 0.025;
  door_.pose = toaster * translation(front + 0.5 * t.door_length, t.cavity_lateral_offset,
                                     t.cavity_floor_height - 0.005 - 0.5 * t.door_thickness);
  door_.half = Eigen::Vector3d(0.5 * t.door_length, 0.5 * t.cavity_size.y() + 0.01, 0.5 * t.door_thickness);
  rack_z_ = t.base_center.z() + t.cavity_floor_height + t.rack_height;
}

bool Scene::overTable(const Eigen::Vector2d& xy) const {
  const Eigen::Vector3d local = table_.pose.inverse() * Eigen::Vector3d(xy.x(), xy.y(), table_.pose.translation().z());
  return std::abs(local.x()) <= table_.half.x() && std::abs(local.y()) <= table_.half.y();
}

bool Scene::insideCavity(const Eigen::Vector3d& p, double margin) const { return cavity_.contains(p, -margin); }

bool Scene::insideObstacle(const Eigen::Vector3d& p, double margin, std::string* what) const {
  if (table_.contains(p, margin)) {
    if (what) *what = "table";
    return true;
  }
  if (body_.contains(p, margin) && !opening_.contains(p, -margin)) {
    if (what) *what = "toaster";
    return true;
  }
  if (door_.contains(p, margin)) {
    if (what) *what = "toaster door";
    return true;
  }
  return false;
}

double Scene::supportHeight(const Eigen::Vector2d& xy, double object_radius) const {
  (void)object_radius;
  const Eigen::Vector3d probe(xy.x(), xy.y(), rack_z_ + 0.01);
  if (cavity_.contains(probe)) return rack_z_;
  const Eigen::Vector3d top_probe(xy.x(), xy.y(), body_.pose.translation().z());
  if (body_.contains(top_probe)) return body_.pose.translation().z() + body_.half.z();
  if (overTable(xy)) return table_height_;
  return 0.0;
}

void Scene::render(const CameraIntrinsics& k, const Pose& base_T_optical, const BunGeometry* bun, double depth_noise,
                   std::mt19937& rng, cv::Mat& color, cv::Mat& depth) const {
  color.create(k.height, k.width, CV_8UC3);
  depth.create(k.height, k.width, CV_32FC1);
  const cv::Mat rays = computeRayMap(k);
  const Eigen::Matrix3d r = base_T_optical.linear();
  const Eigen::Vector3d o = base_T_optical.translation();
  const Eigen::Vector3d light = Eigen::Vector3d(0.3, 0.2, 0.93).normalized();
  const Eigen::Vector3d front_normal = body_.pose.linear() * Eigen::Vector3d::UnitX();
  std::normal_distribution<double> noise(0.0, depth_noise);

  const Eigen::Vector3d floor_rgb(110, 110, 110), table_rgb(178, 172, 160), toaster_rgb(38, 38, 40),
      interior_rgb(18, 18, 18), door_rgb(55, 55, 58), bun_rgb(196, 130, 60), sky_rgb(200, 200, 205);

  for (int v = 0; v < k.height; ++v) {
    const auto* ray = rays.ptr<cv::Vec2f>(v);
    auto* col = color.ptr<cv::Vec3b>(v);
    auto* dep = depth.ptr<float>(v);
    for (int u = 0; u < k.width; ++u) {
      const Eigen::Vector3d d = r * Eigen::Vector3d(ray[u][0], ray[u][1], 1.0);  // t == optical depth
      double best = std::numeric_limits<double>::infinity();
      Eigen::Vector3d rgb = sky_rgb;
      Eigen::Vector3d n = Eigen::Vector3d::UnitZ();

      if (d.z() < -1e-9) {
        const double t = -o.z() / d.z();
        if (t > 0.0 && t < best) {
          best = t;
          rgb = floor_rgb;
          n = Eigen::Vector3d::UnitZ();
        }
      }
      Eigen::Vector3d hit_n;
      if (const auto t = table_.intersect(o, d, &hit_n); t && *t > 0.0 && *t < best) {
        best = *t;
        rgb = table_rgb;
        n = hit_n;
      }
      double t_exit = 0.0;
      if (const auto t = body_.intersect(o, d, &hit_n, &t_exit); t && *t > 0.0 && *t < best) {
        const Eigen::Vector3d p = o + *t * d;
        if (hit_n.dot(front_normal) > 0.9 && opening_.contains(p, 1e-4)) {
          double cav_exit = 0.0;
          if (cavity_.intersect(o, d, nullptr, &cav_exit) && cav_exit > *t && cav_exit < best) {
            best = cav_exit;
            rgb = interior_rgb;
            n = -d.normalized();
          }
        } else {
          best = *t;
          rgb = toaster_rgb;
          n = hit_n;
        }
      }
      if (const auto t = door_.intersect(o, d, &hit_n); t && *t > 0.0 && *t < best) {
        best = *t;
        rgb = door_rgb;
        n = hit_n;
      }
      if (bun) {
        if (const auto t = bun->intersect(o, d, &hit_n); t && *t < best) {
          best = *t;
          rgb = bun_rgb;
          n = hit_n;
        }
      }
      if (std::isfinite(best) && best < 10.0) {
        col[u] = shade(rgb, n, light);
        const double z = best + (depth_noise > 0.0 ? noise(rng) : 0.0);
        dep[u] = static_cast<float>(std::max(0.0, z));
      } else {
        col[u] = cv::Vec3b(static_cast<uint8_t>(sky_rgb.z()), static_cast<uint8_t>(sky_rgb.y()),
                           static_cast<uint8_t>(sky_rgb.x()));
        dep[u] = 0.0f;
      }
    }
  }
}

}  // namespace g2
