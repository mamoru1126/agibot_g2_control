// Static world of the bread-to-toaster scene (table, NT-D700-like toaster with an open door) for the
// mock backend: collision queries and a simple ray-cast RGB-D renderer.
#pragma once

#include "g2/core/config.hpp"
#include "g2/core/types.hpp"
#include "g2/perception/camera.hpp"

#include <opencv2/core.hpp>

#include <optional>
#include <random>
#include <string>
#include <vector>

namespace g2 {

class RobotModel;

struct OrientedBox {
  Pose pose = Pose::Identity();                    // box centre in the parent frame
  Eigen::Vector3d half = Eigen::Vector3d::Zero();  // half extents

  bool contains(const Eigen::Vector3d& p, double margin = 0.0) const;
  // Ray (origin + t * dir) entry distance and outward normal (parent frame).
  std::optional<double> intersect(const Eigen::Vector3d& origin, const Eigen::Vector3d& dir,
                                  Eigen::Vector3d* normal = nullptr, double* t_exit = nullptr) const;
  std::vector<Eigen::Vector3d> samplePoints(int n_per_axis = 3) const;  // in the parent frame
};

// Dome-shaped bun: ((x-cx)^2 + (y-cy)^2)/a^2 + (z-z0)^2/h^2 <= 1, z >= z0.
struct BunGeometry {
  Eigen::Vector3d bottom = Eigen::Vector3d::Zero();  // centre of the flat bottom
  double diameter = 0.068;
  double height = 0.052;

  double radiusAt(double z_above_bottom) const;
  std::optional<double> intersect(const Eigen::Vector3d& origin, const Eigen::Vector3d& dir,
                                  Eigen::Vector3d* normal = nullptr) const;
  std::vector<Eigen::Vector3d> surfacePoints() const;
};

// Collision geometry of the OmniPicker + wrist camera in the TCP frame (from the convex meshes of
// genie_sim_robot_model, fingers fully open).
std::vector<OrientedBox> omnipickerCollisionBoxes();

// Lower bound on the separation of bounding boxes enclosing the G2 torso and left forearm.
double torsoLeftForearmSeparation(const RobotModel& model, const Eigen::VectorXd& q);

class Scene {
 public:
  explicit Scene(const AppConfig& config);

  double tableHeight() const { return table_height_; }
  bool overTable(const Eigen::Vector2d& xy) const;
  bool insideCavity(const Eigen::Vector3d& p, double margin = 0.0) const;
  // Table slab, toaster body (minus the cavity) and the open door.
  bool insideObstacle(const Eigen::Vector3d& p, double margin = 0.0, std::string* what = nullptr) const;
  // Height a released object comes to rest on at (x, y): rack, table or floor.
  double supportHeight(const Eigen::Vector2d& xy, double object_radius) const;
  double rackHeight() const { return rack_z_; }
  const OrientedBox& toasterBody() const { return body_; }
  const OrientedBox& cavity() const { return cavity_; }

  void render(const CameraIntrinsics& k, const Pose& base_T_optical, const BunGeometry* bun, double depth_noise,
              std::mt19937& rng, cv::Mat& color, cv::Mat& depth) const;

 private:
  double table_height_;
  OrientedBox table_;
  OrientedBox body_;
  OrientedBox cavity_;
  OrientedBox opening_;  // cavity extended through the front wall
  OrientedBox door_;
  double rack_z_;
};

}  // namespace g2
