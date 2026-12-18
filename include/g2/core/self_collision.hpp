// Self-collision model of the G2 built from the URDF collision geometry of genie_sim_robot_model:
// sphere sets for the arm links and convex hulls (STL) for the torso, head and right gripper.
//
// Bodies are split into "moving" (the commanded left arm and everything attached to it, such as the
// gripper or the carried bun) and "static" (torso, head, right arm: they do not move while the
// left arm moves, but their actual joint positions are used). Moving bodies are checked against
// static bodies and against each other, except for the pairs listed as allowed (links that touch
// by design, e.g. the shoulder and the torso, or neighbouring links).
//
// Every shape is inflated by a padding (see the YAML file) so that it also covers the visual mesh
// of its link; check() reports the smallest clearance between inflated shapes.
//
// Contact pairs (YAML contact_pairs) are pairs that stay so close by design that their padded
// shapes always overlap (the upper arm at the shoulder and the torso), but that can still really
// collide. They are checked without padding: with a planning margin set (planner), they report
// (shape clearance - their required clearance + margin), so that the planner's margin test checks
// the required clearance; otherwise (contact detection of the mock) the plain shape clearance.
#pragma once

#include "g2/core/geometry.hpp"

#include <Eigen/Core>
#include <array>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace g2 {

class RobotModel;

struct CollisionSphere {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  double radius = 0.0;
};

// Convex polytope in its own frame.
class ConvexHull {
 public:
  ConvexHull() = default;
  ConvexHull(std::vector<Eigen::Vector3d> vertices, std::vector<std::array<int, 3>> triangles);

  // Signed distance of a point (negative inside). The value is exact when it is below
  // `exact_below`; above that it may be a lower bound (cheaper).
  double signedDistance(const Eigen::Vector3d& p,
                        double exact_below = std::numeric_limits<double>::infinity()) const;
  bool contains(const Eigen::Vector3d& p) const { return signedDistance(p, 0.0) <= 0.0; }

  const std::vector<Eigen::Vector3d>& vertices() const { return vertices_; }
  const std::vector<std::array<int, 3>>& triangles() const { return triangles_; }
  const Eigen::Vector3d& center() const { return center_; }
  double radius() const { return radius_; }

 private:
  std::vector<Eigen::Vector3d> vertices_;
  std::vector<std::array<int, 3>> triangles_;
  std::vector<Eigen::Vector3d> normals_;  // outward unit normals, one per triangle
  std::vector<double> offsets_;           // normal . p <= offset inside
  Eigen::Vector3d center_ = Eigen::Vector3d::Zero();
  double radius_ = 0.0;
};

// Binary or ASCII STL describing a closed convex surface. Throws std::runtime_error.
ConvexHull loadConvexStl(const std::string& path);
// Box with the given size, posed in the parent frame.
ConvexHull boxHull(const Pose& pose, const Eigen::Vector3d& size);
// Spheres covering a box (every point of the box lies inside one of the spheres).
std::vector<CollisionSphere> coverBox(const Pose& pose, const Eigen::Vector3d& size, double max_cell);

struct SelfCollisionResult {
  double clearance = std::numeric_limits<double>::infinity();  // between padded shapes [m]
  std::string body_a;               // moving body
  std::string body_b;               // other body
  Eigen::Vector3d point = Eigen::Vector3d::Zero();  // world point near the closest approach
  // Contact pair (see above): clearance between the shapes without padding and the required one.
  bool contact_pair = false;
  double shape_clearance = std::numeric_limits<double>::infinity();
  double required_clearance = 0.0;
  bool collides(double margin = 0.0) const { return clearance < margin; }
};

class SelfCollisionModel {
 public:
  // Loads the collision description (YAML; mesh paths relative to the file) and resolves the
  // link frames in `model`. Throws std::runtime_error on errors.
  SelfCollisionModel(const std::string& yaml_path, const RobotModel& model);
  ~SelfCollisionModel();
  SelfCollisionModel(SelfCollisionModel&&) noexcept;
  SelfCollisionModel& operator=(SelfCollisionModel&&) noexcept;
  SelfCollisionModel(const SelfCollisionModel&) = delete;
  SelfCollisionModel& operator=(const SelfCollisionModel&) = delete;

  // Adds (or replaces) a moving body made of spheres rigidly attached to `frame` (e.g. the
  // gripper boxes in the TCP frame, or the carried bun). Its pairs with the arm links listed in
  // `ignore_with` are not checked.
  void attach(const std::string& name, const std::string& frame, std::vector<CollisionSphere> spheres,
              double padding, const std::vector<std::string>& ignore_with = {});
  void detach(const std::string& name);
  bool hasBody(const std::string& name) const;

  // Smallest clearance over all checked pairs for the full model configuration q.
  // - stop_below: the search stops at the first pair below it (the result then holds that pair,
  //   not necessarily the global minimum).
  // - cap: pairs that are certainly farther apart than `cap` are skipped; the reported clearance
  //   is then min(true minimum, cap). Use it when only small clearances matter.
  SelfCollisionResult check(const Eigen::VectorXd& q,
                            double stop_below = -std::numeric_limits<double>::infinity(),
                            double cap = std::numeric_limits<double>::infinity()) const;

  // Clearance of every checked pair (diagnostics and tests).
  std::vector<SelfCollisionResult> pairClearances(const Eigen::VectorXd& q) const;

  // Upper bound on how far any point of a moving body can be from the axes of the commanded
  // joints [m] (used to bound the motion between trajectory samples).
  double movingReach() const;
  // Padding added to the spheres / hulls of the file (they cover the visual meshes).
  double spherePadding() const;
  double hullPadding() const;
  std::vector<std::string> bodyNames() const;
  std::vector<std::pair<std::string, std::string>> checkedPairs() const;

  // Planner mode for the contact pairs: they then report (shape clearance - required clearance +
  // margin). Without it they report the plain shape clearance (contact detection).
  void setPlanningMargin(double margin);
  // Contact pairs of the file with their required clearance [m].
  std::vector<std::pair<std::pair<std::string, std::string>, double>> contactPairs() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace g2
