#include "g2/core/self_collision.hpp"

#include "g2/core/robot_model.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace g2 {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

// Squared distance from p to triangle (a, b, c) (Ericson, Real-Time Collision Detection 5.1.5).
double pointTriangleDistanceSq(const Eigen::Vector3d& p, const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                               const Eigen::Vector3d& c) {
  const Eigen::Vector3d ab = b - a, ac = c - a, ap = p - a;
  const double d1 = ab.dot(ap), d2 = ac.dot(ap);
  if (d1 <= 0.0 && d2 <= 0.0) return ap.squaredNorm();
  const Eigen::Vector3d bp = p - b;
  const double d3 = ab.dot(bp), d4 = ac.dot(bp);
  if (d3 >= 0.0 && d4 <= d3) return bp.squaredNorm();
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double v = d1 / (d1 - d3);
    return (p - (a + v * ab)).squaredNorm();
  }
  const Eigen::Vector3d cp = p - c;
  const double d5 = ab.dot(cp), d6 = ac.dot(cp);
  if (d6 >= 0.0 && d5 <= d6) return cp.squaredNorm();
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double w = d2 / (d2 - d6);
    return (p - (a + w * ac)).squaredNorm();
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return (p - (b + w * (c - b))).squaredNorm();
  }
  const double denom = 1.0 / (va + vb + vc);
  const double v = vb * denom, w = vc * denom;
  return (p - (a + ab * v + ac * w)).squaredNorm();
}

std::string resolvePath(const std::string& base_dir, const std::string& path) {
  if (path.empty() || path[0] == '/') return path;
  return base_dir + "/" + path;
}

Eigen::Vector3d vec3(const YAML::Node& n, const std::string& what) {
  if (!n || !n.IsSequence() || n.size() != 3) throw std::runtime_error(what + ": expected [x, y, z]");
  return Eigen::Vector3d(n[0].as<double>(), n[1].as<double>(), n[2].as<double>());
}

Pose poseFromXyzRpy(const Eigen::Vector3d& xyz, const Eigen::Vector3d& rpy) {
  // URDF convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)
  const Eigen::Matrix3d r = (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
                             Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                             Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
                                .toRotationMatrix();
  Pose pose = Pose::Identity();
  pose.linear() = r;
  pose.translation() = xyz;
  return pose;
}

}  // namespace

// ------------------------------------------------------------------------------------------ hull

ConvexHull::ConvexHull(std::vector<Eigen::Vector3d> vertices, std::vector<std::array<int, 3>> triangles)
    : vertices_(std::move(vertices)) {
  if (vertices_.size() < 4) throw std::runtime_error("ConvexHull: needs at least 4 vertices");
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto& v : vertices_) centroid += v;
  centroid /= static_cast<double>(vertices_.size());
  for (const auto& t : triangles) {
    for (int i : t) {
      if (i < 0 || i >= static_cast<int>(vertices_.size())) throw std::runtime_error("ConvexHull: bad index");
    }
    const Eigen::Vector3d& a = vertices_[static_cast<size_t>(t[0])];
    Eigen::Vector3d n = (vertices_[static_cast<size_t>(t[1])] - a).cross(vertices_[static_cast<size_t>(t[2])] - a);
    const double len = n.norm();
    if (len < 1e-12) continue;  // degenerate facet
    n /= len;
    std::array<int, 3> tri = t;
    if (n.dot(a - centroid) < 0.0) {  // orient outwards
      n = -n;
      std::swap(tri[1], tri[2]);
    }
    triangles_.push_back(tri);
    normals_.push_back(n);
    offsets_.push_back(n.dot(a));
  }
  if (triangles_.size() < 4) throw std::runtime_error("ConvexHull: not a closed surface");
  // The distance bounds below are only valid for convex shapes: every vertex must lie on the inner
  // side of every facet plane.
  for (size_t i = 0; i < normals_.size(); ++i) {
    for (const auto& v : vertices_) {
      if (normals_[i].dot(v) - offsets_[i] > 1e-6) {
        throw std::runtime_error("ConvexHull: the surface is not convex");
      }
    }
  }
  Eigen::Vector3d lo = vertices_.front(), hi = vertices_.front();
  for (const auto& v : vertices_) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  center_ = 0.5 * (lo + hi);
  radius_ = 0.0;
  for (const auto& v : vertices_) radius_ = std::max(radius_, (v - center_).norm());
}

double ConvexHull::signedDistance(const Eigen::Vector3d& p, double exact_below) const {
  double max_plane = -kInf;
  for (size_t i = 0; i < normals_.size(); ++i) {
    max_plane = std::max(max_plane, normals_[i].dot(p) - offsets_[i]);
  }
  // Inside a convex polytope the distance to the boundary is the distance to the nearest facet
  // plane; outside, the largest plane distance is a lower bound of the true distance.
  if (max_plane <= 0.0 || max_plane >= exact_below) return max_plane;
  double best = kInf;
  for (const auto& t : triangles_) {
    best = std::min(best, pointTriangleDistanceSq(p, vertices_[static_cast<size_t>(t[0])],
                                                  vertices_[static_cast<size_t>(t[1])],
                                                  vertices_[static_cast<size_t>(t[2])]));
  }
  return std::sqrt(best);
}

ConvexHull loadConvexStl(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot open STL: " + path);
  const std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  std::vector<Eigen::Vector3d> corners;
  if (data.size() >= 84) {
    std::uint32_t count = 0;
    std::memcpy(&count, data.data() + 80, sizeof(count));
    if (84 + static_cast<size_t>(count) * 50 == data.size()) {
      for (std::uint32_t i = 0; i < count; ++i) {
        const char* f = data.data() + 84 + static_cast<size_t>(i) * 50 + 12;  // skip the normal
        for (int k = 0; k < 3; ++k) {
          float xyz[3];
          std::memcpy(xyz, f + 12 * k, sizeof(xyz));
          corners.emplace_back(xyz[0], xyz[1], xyz[2]);
        }
      }
    }
  }
  if (corners.empty()) {  // ASCII STL
    std::istringstream ss(data);
    std::string word;
    while (ss >> word) {
      if (word == "vertex") {
        double x, y, z;
        ss >> x >> y >> z;
        corners.emplace_back(x, y, z);
      }
    }
  }
  if (corners.size() < 12 || corners.size() % 3 != 0) throw std::runtime_error("invalid STL: " + path);
  // Weld duplicate corners (1 um grid).
  std::vector<Eigen::Vector3d> vertices;
  std::vector<std::array<int, 3>> triangles;
  std::unordered_map<std::string, int> index;
  const auto weld = [&](const Eigen::Vector3d& v) {
    std::ostringstream key;
    key << std::llround(v.x() * 1e6) << ',' << std::llround(v.y() * 1e6) << ',' << std::llround(v.z() * 1e6);
    const auto [it, inserted] = index.emplace(key.str(), static_cast<int>(vertices.size()));
    if (inserted) vertices.push_back(v);
    return it->second;
  };
  for (size_t i = 0; i < corners.size(); i += 3) {
    triangles.push_back({weld(corners[i]), weld(corners[i + 1]), weld(corners[i + 2])});
  }
  return ConvexHull(std::move(vertices), std::move(triangles));
}

ConvexHull boxHull(const Pose& pose, const Eigen::Vector3d& size) {
  std::vector<Eigen::Vector3d> v;
  for (int i = 0; i < 8; ++i) {
    const Eigen::Vector3d corner(i & 1 ? 0.5 : -0.5, i & 2 ? 0.5 : -0.5, i & 4 ? 0.5 : -0.5);
    v.push_back(pose * corner.cwiseProduct(size));
  }
  const std::vector<std::array<int, 3>> t = {{0, 1, 3}, {0, 3, 2}, {4, 6, 7}, {4, 7, 5}, {0, 4, 5}, {0, 5, 1},
                                             {2, 3, 7}, {2, 7, 6}, {0, 2, 6}, {0, 6, 4}, {1, 5, 7}, {1, 7, 3}};
  return ConvexHull(std::move(v), t);
}

std::vector<CollisionSphere> coverBox(const Pose& pose, const Eigen::Vector3d& size, double max_cell) {
  if (max_cell <= 0.0) throw std::invalid_argument("coverBox: max_cell must be positive");
  int n[3];
  Eigen::Vector3d cell;
  for (int i = 0; i < 3; ++i) {
    n[i] = std::max(1, static_cast<int>(std::ceil(size[i] / max_cell - 1e-9)));
    cell[i] = size[i] / n[i];
  }
  const double radius = 0.5 * cell.norm();
  std::vector<CollisionSphere> out;
  for (int x = 0; x < n[0]; ++x) {
    for (int y = 0; y < n[1]; ++y) {
      for (int z = 0; z < n[2]; ++z) {
        const Eigen::Vector3d local = -0.5 * size + Eigen::Vector3d((x + 0.5) * cell[0], (y + 0.5) * cell[1],
                                                                    (z + 0.5) * cell[2]);
        out.push_back({pose * local, radius});
      }
    }
  }
  return out;
}

// ------------------------------------------------------------------------------------------ model

struct SelfCollisionModel::Impl {
  struct Body {
    std::string name;
    std::string frame;
    int frame_id = -1;
    bool moving = false;
    std::vector<CollisionSphere> spheres;
    std::vector<ConvexHull> hulls;
    double sphere_padding = 0.0;
    double hull_padding = 0.0;
    Eigen::Vector3d bound_center = Eigen::Vector3d::Zero();  // local bounding sphere incl. padding
    double bound_radius = 0.0;
  };

  struct Pair {
    size_t a = 0;               // moving body
    size_t b = 0;               // other body
    bool contact = false;       // contact pair: no padding
    double required = 0.0;      // contact pair: required shape clearance [m]
  };

  const RobotModel* model = nullptr;
  std::vector<Body> bodies;
  std::set<std::pair<std::string, std::string>> allowed;
  std::map<std::pair<std::string, std::string>, double> contact;  // contact pair -> required clearance
  std::vector<Pair> pairs;
  std::vector<int> frame_ids;                    // unique frames for FK
  double reach = 1.0;
  double sphere_padding = 0.0;
  double hull_padding = 0.0;
  bool planning = false;
  double planning_margin = 0.0;

  // Value added to the shape clearance of a contact pair.
  double shift(const Pair& p) const { return p.contact && planning ? planning_margin - p.required : 0.0; }

  // Clearance of one pair, only refined while it can beat `best` (which it updates).
  void pairClearance(const std::vector<Pose>& body_pose, const std::vector<Eigen::Vector3d>& bound,
                     const Pair& pair, SelfCollisionResult& best) const;

  static std::pair<std::string, std::string> key(const std::string& a, const std::string& b) {
    return a < b ? std::make_pair(a, b) : std::make_pair(b, a);
  }

  static void updateBound(Body& b) {
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(kInf), hi = Eigen::Vector3d::Constant(-kInf);
    for (const auto& s : b.spheres) {
      lo = lo.cwiseMin(s.center);
      hi = hi.cwiseMax(s.center);
    }
    for (const auto& h : b.hulls) {
      lo = lo.cwiseMin(h.center());
      hi = hi.cwiseMax(h.center());
    }
    b.bound_center = 0.5 * (lo + hi);
    b.bound_radius = 0.0;
    for (const auto& s : b.spheres) {
      b.bound_radius = std::max(b.bound_radius, (s.center - b.bound_center).norm() + s.radius + b.sphere_padding);
    }
    for (const auto& h : b.hulls) {
      b.bound_radius = std::max(b.bound_radius, (h.center() - b.bound_center).norm() + h.radius() + b.hull_padding);
    }
  }

  void rebuild() {
    pairs.clear();
    std::map<int, int> unique;
    frame_ids.clear();
    for (const auto& b : bodies) {
      if (unique.emplace(b.frame_id, static_cast<int>(frame_ids.size())).second) frame_ids.push_back(b.frame_id);
    }
    for (size_t i = 0; i < bodies.size(); ++i) {
      if (!bodies[i].moving) continue;
      for (size_t j = 0; j < bodies.size(); ++j) {
        if (i == j || (bodies[j].moving && j < i)) continue;
        const auto k = key(bodies[i].name, bodies[j].name);
        if (allowed.count(k)) continue;
        Pair p;
        p.a = i;
        p.b = j;
        const auto c = contact.find(k);
        if (c != contact.end()) {
          p.contact = true;
          p.required = c->second;
        }
        pairs.push_back(p);
      }
    }
  }

  size_t frameSlot(int frame_id) const {
    return static_cast<size_t>(std::find(frame_ids.begin(), frame_ids.end(), frame_id) - frame_ids.begin());
  }
};

SelfCollisionModel::SelfCollisionModel(const std::string& yaml_path, const RobotModel& model)
    : impl_(std::make_unique<Impl>()) {
  impl_->model = &model;
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const std::exception& e) {
    throw std::runtime_error("cannot read collision model " + yaml_path + ": " + e.what());
  }
  const std::string dir = yaml_path.find('/') == std::string::npos ? "." : yaml_path.substr(0, yaml_path.rfind('/'));
  const double sphere_pad = root["sphere_padding"].as<double>(0.0);
  const double hull_pad = root["hull_padding"].as<double>(0.0);
  impl_->reach = root["moving_reach"].as<double>(1.0);
  impl_->sphere_padding = sphere_pad;
  impl_->hull_padding = hull_pad;
  std::set<std::string> moving;
  for (const auto& n : root["moving_links"]) moving.insert(n.as<std::string>());
  if (!root["links"] || !root["links"].IsMap()) throw std::runtime_error(yaml_path + ": 'links' is missing");
  for (const auto& entry : root["links"]) {
    Impl::Body body;
    body.name = entry.first.as<std::string>();
    body.frame = body.name;
    body.frame_id = model.frameIndex(body.frame);
    if (body.frame_id < 0) continue;  // link not in this model (e.g. other end effector)
    body.moving = moving.count(body.name) > 0;
    body.sphere_padding = sphere_pad;
    body.hull_padding = hull_pad;
    const YAML::Node& n = entry.second;
    for (const auto& s : n["spheres"]) {
      if (s.size() != 4) throw std::runtime_error(body.name + ": sphere needs [x, y, z, r]");
      body.spheres.push_back({Eigen::Vector3d(s[0].as<double>(), s[1].as<double>(), s[2].as<double>()),
                              s[3].as<double>()});
    }
    for (const auto& m : n["meshes"]) body.hulls.push_back(loadConvexStl(resolvePath(dir, m.as<std::string>())));
    for (const auto& b : n["boxes"]) {
      const Eigen::Vector3d rpy = b["rpy"] ? vec3(b["rpy"], body.name + " rpy") : Eigen::Vector3d::Zero();
      body.hulls.push_back(boxHull(poseFromXyzRpy(vec3(b["center"], body.name + " center"), rpy),
                                   vec3(b["size"], body.name + " size")));
    }
    if (body.moving && !body.hulls.empty()) {
      throw std::runtime_error(body.name + ": moving links must be described by spheres");
    }
    if (body.spheres.empty() && body.hulls.empty()) continue;
    Impl::updateBound(body);
    impl_->bodies.push_back(std::move(body));
  }
  for (const auto& p : root["allowed_pairs"]) {
    if (p.size() != 2) throw std::runtime_error(yaml_path + ": allowed pair needs two names");
    impl_->allowed.insert(Impl::key(p[0].as<std::string>(), p[1].as<std::string>()));
  }
  for (const auto& p : root["contact_pairs"]) {
    const YAML::Node& links = p["links"];
    if (!links || links.size() != 2) throw std::runtime_error(yaml_path + ": contact pair needs links: [a, b]");
    const auto k = Impl::key(links[0].as<std::string>(), links[1].as<std::string>());
    const double required = p["clearance"].as<double>(0.0);
    if (!std::isfinite(required) || required < 0.0) {
      throw std::runtime_error(yaml_path + ": contact pair clearance must be >= 0");
    }
    if (impl_->allowed.count(k)) {
      throw std::runtime_error(yaml_path + ": " + k.first + " / " + k.second + " is both allowed and a contact pair");
    }
    impl_->contact[k] = required;
  }
  for (const auto& name : moving) {
    if (!hasBody(name)) throw std::runtime_error(yaml_path + ": moving link '" + name + "' not found in the model");
  }
  impl_->rebuild();
}

SelfCollisionModel::~SelfCollisionModel() = default;
SelfCollisionModel::SelfCollisionModel(SelfCollisionModel&&) noexcept = default;
SelfCollisionModel& SelfCollisionModel::operator=(SelfCollisionModel&&) noexcept = default;

void SelfCollisionModel::attach(const std::string& name, const std::string& frame,
                                std::vector<CollisionSphere> spheres, double padding,
                                const std::vector<std::string>& ignore_with) {
  detach(name);
  Impl::Body body;
  body.name = name;
  body.frame = frame;
  body.frame_id = impl_->model->frameIndex(frame);
  if (body.frame_id < 0) throw std::runtime_error("SelfCollisionModel::attach: unknown frame " + frame);
  body.moving = true;
  body.spheres = std::move(spheres);
  body.sphere_padding = padding;
  if (body.spheres.empty()) return;
  Impl::updateBound(body);
  impl_->bodies.push_back(std::move(body));
  for (const auto& other : ignore_with) impl_->allowed.insert(Impl::key(name, other));
  impl_->rebuild();
}

void SelfCollisionModel::detach(const std::string& name) {
  const auto it = std::remove_if(impl_->bodies.begin(), impl_->bodies.end(),
                                 [&](const Impl::Body& b) { return b.name == name && b.frame != b.name; });
  if (it == impl_->bodies.end()) return;
  impl_->bodies.erase(it, impl_->bodies.end());
  impl_->rebuild();
}

bool SelfCollisionModel::hasBody(const std::string& name) const {
  return std::any_of(impl_->bodies.begin(), impl_->bodies.end(), [&](const Impl::Body& b) { return b.name == name; });
}

double SelfCollisionModel::movingReach() const { return impl_->reach; }
double SelfCollisionModel::spherePadding() const { return impl_->sphere_padding; }
double SelfCollisionModel::hullPadding() const { return impl_->hull_padding; }

std::vector<std::string> SelfCollisionModel::bodyNames() const {
  std::vector<std::string> out;
  for (const auto& b : impl_->bodies) out.push_back(b.name);
  return out;
}

std::vector<std::pair<std::string, std::string>> SelfCollisionModel::checkedPairs() const {
  std::vector<std::pair<std::string, std::string>> out;
  for (const auto& p : impl_->pairs) out.emplace_back(impl_->bodies[p.a].name, impl_->bodies[p.b].name);
  return out;
}

void SelfCollisionModel::setPlanningMargin(double margin) {
  impl_->planning = true;
  impl_->planning_margin = margin;
}

std::vector<std::pair<std::pair<std::string, std::string>, double>> SelfCollisionModel::contactPairs() const {
  return {impl_->contact.begin(), impl_->contact.end()};
}

// Contact pairs use no padding and add shift() to the shape clearance.
void SelfCollisionModel::Impl::pairClearance(const std::vector<Pose>& body_pose,
                                             const std::vector<Eigen::Vector3d>& bound, const Pair& pair,
                                             SelfCollisionResult& best) const {
  const Body& a = bodies[pair.a];
  const Body& b = bodies[pair.b];
  const double shift = this->shift(pair);
  const double a_pad = pair.contact ? 0.0 : a.sphere_padding;
  const double b_sphere_pad = pair.contact ? 0.0 : b.sphere_padding;
  const double b_hull_pad = pair.contact ? 0.0 : b.hull_padding;
  const double coarse = (bound[pair.a] - bound[pair.b]).norm() - a.bound_radius - b.bound_radius + shift;
  if (coarse >= best.clearance) return;
  const auto update = [&](double d, const Eigen::Vector3d& point) {
    if (d >= best.clearance) return;
    best.clearance = d;
    best.body_a = a.name;
    best.body_b = b.name;
    best.point = point;
    best.contact_pair = pair.contact;
    best.shape_clearance = pair.contact ? d - shift : kInf;
    best.required_clearance = pair.contact ? pair.required : 0.0;
  };
  const Pose& pa = body_pose[pair.a];
  const Pose& pb = body_pose[pair.b];
  const Pose b_inv = pb.inverse();
  for (const auto& sa : a.spheres) {
    const Eigen::Vector3d ca = pa * sa.center;
    const double ra = sa.radius + a_pad;
    for (const auto& sb : b.spheres) {
      const Eigen::Vector3d cb = pb * sb.center;
      update((ca - cb).norm() - ra - sb.radius - b_sphere_pad + shift, 0.5 * (ca + cb));
    }
    if (b.hulls.empty()) continue;
    const Eigen::Vector3d local = b_inv * ca;
    for (const auto& h : b.hulls) {
      const double limit = best.clearance - shift + ra + b_hull_pad;
      if ((local - h.center()).norm() - h.radius() >= limit) continue;
      update(h.signedDistance(local, limit) - ra - b_hull_pad + shift, ca);
    }
  }
}

SelfCollisionResult SelfCollisionModel::check(const Eigen::VectorXd& q, double stop_below, double cap) const {
  const Impl& m = *impl_;
  std::vector<Pose> poses;
  m.model->framePoses(q, m.frame_ids, poses);
  std::vector<Pose> body_pose(m.bodies.size());
  std::vector<Eigen::Vector3d> bound(m.bodies.size());
  for (size_t i = 0; i < m.bodies.size(); ++i) {
    body_pose[i] = poses[m.frameSlot(m.bodies[i].frame_id)];
    bound[i] = body_pose[i] * m.bodies[i].bound_center;
  }
  SelfCollisionResult result;
  result.clearance = cap;
  for (const auto& pair : m.pairs) {
    m.pairClearance(body_pose, bound, pair, result);
    if (result.clearance < stop_below) return result;
  }
  return result;
}

std::vector<SelfCollisionResult> SelfCollisionModel::pairClearances(const Eigen::VectorXd& q) const {
  const Impl& m = *impl_;
  std::vector<Pose> poses;
  m.model->framePoses(q, m.frame_ids, poses);
  std::vector<Pose> body_pose(m.bodies.size());
  std::vector<Eigen::Vector3d> bound(m.bodies.size());
  for (size_t i = 0; i < m.bodies.size(); ++i) {
    body_pose[i] = poses[m.frameSlot(m.bodies[i].frame_id)];
    bound[i] = body_pose[i] * m.bodies[i].bound_center;
  }
  std::vector<SelfCollisionResult> out;
  for (const auto& pair : m.pairs) {
    SelfCollisionResult r;
    r.body_a = m.bodies[pair.a].name;
    r.body_b = m.bodies[pair.b].name;
    r.contact_pair = pair.contact;
    r.required_clearance = pair.contact ? pair.required : 0.0;
    m.pairClearance(body_pose, bound, pair, r);
    out.push_back(r);
  }
  return out;
}

}  // namespace g2
