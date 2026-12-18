#!/usr/bin/env python3
"""Which G2 link pairs would PhysX self-collision check, and which of them touch by construction?

Reads the mesh-bearing URDF made by scripts/setup_g2_model.sh and evaluates every pair of links that
have collision geometry and are NOT parent and child in the URDF tree (PhysX never collides a link
with its parent in an articulation). The shapes are the ones PhysX gets from the Isaac Sim URDF
importer (collision_type "Convex Hull"): spheres and boxes as they are, each collision mesh as its
convex hull, cylinders as circumscribed 24-sided prisms. Mimic joints follow their master joint, and
the <loop_joint> elements (removed by the launcher, PhysX gets no closed chains) are reported.

Configurations:
  initial     the scene's initial pose (scene.initial_joints, left gripper open, right gripper closed)
  grippers    both grippers swept from open to closed
  left_arm    random left-arm joints and left-gripper openings, everything else at the initial pose
              (what moves in the task)
  whole_body  random waist, head, wheel-steering, arm and gripper joints within their limits

Every pair gets the first matching category:
  rigid       no joint with a degree of freedom between the two links (only fixed joints), shapes
              overlap: they can never move into each other, so filtering hides no collision
  loop        joined by a <loop_joint> (a pin of the closed finger linkage on the real gripper),
              shapes overlap at least sometimes
  linkage     two links of the same jaw linkage (one degree of freedom: every joint follows the
              gripper's master joint through <mimic>), shapes overlap at some opening: the relative
              pose is fixed by the opening, an overlap comes from the convex hulls of thin links.
              Links of the two different jaws are never in this category (finger-finger contact).
  always      shapes overlap in every evaluated configuration: PhysX would push them apart all the time
  static      only joints that the scene holds (waist, head, right arm; not the left arm and gripper)
              between them, overlapping in the initial pose and in at least 90 % of the whole-body
              samples (a joint housing): no relative motion in this scene
  initial     shapes overlap in the initial pose otherwise -> fix the pose or the geometry, do NOT
              filter (the script exits with status 1)
  sometimes   shapes overlap only in some configurations: real collisions, must stay enabled
  clear       never overlapping in the evaluated configurations

rigid, loop, linkage, always and static are the filter candidates; `--yaml` writes them with their
evidence. The result is a review aid: PhysX cooks hulls with more than `hullVertexLimit` vertices
(default 64) into a slightly larger shape, and the sampled configurations are not exhaustive.

Usage (repository root; needs numpy, scipy and PyYAML):
    python3 scripts/analyze_physx_self_collision.py
    python3 scripts/analyze_physx_self_collision.py --yaml sim/isaac/physx_filtered_pairs.yaml
"""

import argparse
import math
import os
import struct
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.spatial import ConvexHull as QHull

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
EPS = 1e-9


# ----------------------------------------------------------------------------------- math
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, angle):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def transform(rot, trans):
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = trans
    return t


def origin_of(el):
    if el is None:
        return np.eye(4)
    xyz = [float(v) for v in el.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in el.get("rpy", "0 0 0").split()]
    return transform(rpy_matrix(*rpy), xyz)


def load_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0] if len(data) >= 84 else 0
    if 84 + 50 * n == len(data):
        rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
        return rec["v"].reshape(-1, 3).astype(float)
    pts = [[float(x) for x in line.split()[1:4]] for line in data.decode(errors="ignore").splitlines()
           if line.strip().startswith("vertex")]
    return np.array(pts, float)


# ----------------------------------------------------------------------------------- convex shapes
class Convex:
    """Convex polytope in a frame: vertices, outward planes n.x <= d, boundary triangles and edges."""

    def __init__(self, points=None):
        if points is None:
            return
        points = np.asarray(points, float)
        h = QHull(points)
        n, d = h.equations[:, :3], -h.equations[:, 3]
        _, keep = np.unique(np.round(np.hstack([n, d[:, None]]), 9), axis=0, return_index=True)
        edges = {(min(a, b), max(a, b)) for s in h.simplices for a, b in ((s[0], s[1]), (s[1], s[2]), (s[2], s[0]))}
        edges = np.array(sorted(edges))
        self.v = points[h.vertices]
        self.n, self.d = n[keep], d[keep]
        self.lo = (self.v @ self.n.T).min(axis=0)  # extent of the hull along each face normal: [lo, d]
        self.tri = points[h.simplices]
        self.e0, self.e1 = points[edges[:, 0]], points[edges[:, 1]]
        self.center = 0.5 * (self.v.min(axis=0) + self.v.max(axis=0))
        self.radius = float(np.linalg.norm(self.v - self.center, axis=1).max())
        self.hull_vertices = len(h.vertices)

    @staticmethod
    def box(size):
        h = 0.5 * np.asarray(size, float)
        return Convex(np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h)

    @staticmethod
    def prism(radius, length, sides=24):
        r = radius / math.cos(math.pi / sides)  # circumscribed
        ring = [(r * math.cos(2 * math.pi * k / sides), r * math.sin(2 * math.pi * k / sides)) for k in range(sides)]
        return Convex(np.array([[x, y, z] for x, y in ring for z in (-0.5 * length, 0.5 * length)]))

    def transformed(self, t):
        out = Convex()
        r, p = t[:3, :3], t[:3, 3]
        out.v = self.v @ r.T + p
        out.n = self.n @ r.T
        out.d = self.d + out.n @ p
        out.lo = self.lo + out.n @ p
        out.tri = self.tri @ r.T + p
        out.e0, out.e1 = self.e0 @ r.T + p, self.e1 @ r.T + p
        out.center = r @ self.center + p
        out.radius = self.radius
        out.hull_vertices = self.hull_vertices
        return out


def point_triangles_distance(q, tri):
    """Exact distance from point q to the closest of the triangles tri (M,3,3)."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    ab, ac = b - a, c - a
    n = np.cross(ab, ac)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-300)
    d_plane = np.einsum("ij,ij->i", q - a, n)
    v2 = q - d_plane[:, None] * n - a
    d00, d01, d11 = (np.einsum("ij,ij->i", ab, ab), np.einsum("ij,ij->i", ab, ac), np.einsum("ij,ij->i", ac, ac))
    d20, d21 = np.einsum("ij,ij->i", v2, ab), np.einsum("ij,ij->i", v2, ac)
    den = np.maximum(d00 * d11 - d01 * d01, 1e-300)
    v = (d11 * d20 - d01 * d21) / den
    w = (d00 * d21 - d01 * d20) / den
    best = np.where((v >= 0) & (w >= 0) & (v + w <= 1), np.abs(d_plane), np.inf)
    for x, y in ((a, b), (b, c), (c, a)):
        e = y - x
        t = np.clip(np.einsum("ij,ij->i", q - x, e) / np.maximum(np.einsum("ij,ij->i", e, e), 1e-300), 0, 1)
        best = np.minimum(best, np.linalg.norm(q - (x + t[:, None] * e), axis=1))
    return float(best.min())


def sphere_convex(c, r, h):
    """Signed distance sphere-convex: < 0 overlap (depth), > 0 clearance (exact near contact)."""
    m = float((h.n @ c - h.d).max())
    if m <= 0.0 or m - r > 0.05:
        return m - r  # inside: exact depth; far: lower bound of the clearance
    return point_triangles_distance(c, h.tri) - r


def segments_hit(h, p0, p1):
    """Does any segment p0->p1 pass through the convex h? (Cyrus-Beck clipping)"""
    d = p1 - p0
    t = np.clip(np.einsum("ij,ij->i", h.center - p0, d) / np.maximum(np.einsum("ij,ij->i", d, d), 1e-300), 0, 1)
    near = np.linalg.norm(p0 + t[:, None] * d - h.center, axis=1) <= h.radius
    if not near.any():
        return False
    p0, d = p0[near], d[near]
    num = h.d[None, :] - p0 @ h.n.T
    den = d @ h.n.T
    with np.errstate(divide="ignore", invalid="ignore"):
        ratio = num / den
    t_lo = np.maximum(0.0, np.where(den < -EPS, ratio, -np.inf).max(axis=1))
    t_hi = np.minimum(1.0, np.where(den > EPS, ratio, np.inf).min(axis=1))
    blocked = ((np.abs(den) <= EPS) & (num < -EPS)).any(axis=1)
    return bool(((t_hi - t_lo > EPS) & ~blocked).any())


def convex_convex(a, b):
    """(overlap, value): overlapping -> value <= 0 (minus the smallest overlap of the projections on
    the face normals: an upper bound of the penetration depth); separate -> value >= 0 (lower bound
    of the clearance from the face normals, 0 if only an edge-edge axis separates them)."""
    b_on_a = b.v @ a.n.T   # projections of b on the face normals of a (a itself spans [a.lo, a.d])
    a_on_b = a.v @ b.n.T
    overlaps = np.concatenate([
        np.minimum(a.d, b_on_a.max(axis=0)) - np.maximum(a.lo, b_on_a.min(axis=0)),
        np.minimum(b.d, a_on_b.max(axis=0)) - np.maximum(b.lo, a_on_b.min(axis=0))])
    if overlaps.min() < -EPS:
        return False, float(-overlaps.min())
    inside = min(float((a_on_b - b.d).max(axis=1).min()), float((b_on_a - a.d).max(axis=1).min()))
    if inside < -EPS or segments_hit(b, a.e0, a.e1) or segments_hit(a, b.e0, b.e1):
        return True, -float(overlaps.min())
    return False, 0.0


# ----------------------------------------------------------------------------------- robot
class Robot:
    def __init__(self, urdf):
        root = ET.parse(urdf).getroot()
        self.joints = {}
        self.parent_joint = {}
        for j in root.findall("joint"):
            axis, mimic, limit = j.find("axis"), j.find("mimic"), j.find("limit")
            self.joints[j.get("name")] = {
                "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                "origin": origin_of(j.find("origin")),
                "axis": [float(v) for v in axis.get("xyz").split()] if axis is not None else [1.0, 0.0, 0.0],
                "mimic": (mimic.get("joint"), float(mimic.get("multiplier", 1)), float(mimic.get("offset", 0)))
                if mimic is not None else None,
                "limit": (float(limit.get("lower", 0)), float(limit.get("upper", 0))) if limit is not None else None,
            }
            self.parent_joint[j.find("child").get("link")] = j.get("name")
        self.loops = [(lj.get("name"), lj.find("link1").get("link"), lj.find("link2").get("link"))
                      for lj in root.findall("loop_joint")]
        children = set(self.parent_joint)
        self.root = next(l.get("name") for l in root.findall("link") if l.get("name") not in children)
        self.order = []
        frontier = [self.root]
        while frontier:
            link = frontier.pop(0)
            for name, j in self.joints.items():
                if j["parent"] == link:
                    self.order.append(name)
                    frontier.append(j["child"])
        self.spheres, self.hulls = {}, {}
        for link in root.findall("link"):
            spheres, hulls = [], []
            for c in link.findall("collision"):
                g = c.find("geometry")[0]
                o = origin_of(c.find("origin"))
                if g.tag == "sphere":
                    spheres.append((o[:3, 3], float(g.get("radius"))))
                elif g.tag == "mesh":
                    fn = g.get("filename")
                    if not os.path.isabs(fn):
                        raise SystemExit(f"mesh path is not absolute ({fn}); use the URDF of scripts/setup_g2_model.sh")
                    if g.get("scale") not in (None, "1 1 1", "1.0 1.0 1.0"):
                        raise SystemExit(f"mesh scale is not supported: {fn}")
                    hulls.append(Convex(load_stl(fn)).transformed(o))
                elif g.tag == "box":
                    hulls.append(Convex.box([float(v) for v in g.get("size").split()]).transformed(o))
                elif g.tag == "cylinder":
                    hulls.append(Convex.prism(float(g.get("radius")), float(g.get("length"))).transformed(o))
            if spheres or hulls:
                self.spheres[link.get("name")] = spheres
                self.hulls[link.get("name")] = hulls

    def chain(self, link):
        """Joint names from the root down to link."""
        out = []
        while link in self.parent_joint:
            out.append(self.parent_joint[link])
            link = self.joints[out[-1]]["parent"]
        return out[::-1]

    def adjacent(self, a, b):
        pa, pb = self.parent_joint.get(a), self.parent_joint.get(b)
        return (pa is not None and self.joints[pa]["parent"] == b) or (pb is not None and self.joints[pb]["parent"] == a)

    def path(self, a, b):
        """Joints on the tree path between links a and b."""
        ca, cb = self.chain(a), self.chain(b)
        k = 0
        while k < min(len(ca), len(cb)) and ca[k] == cb[k]:
            k += 1
        return ca[k:] + cb[k:]

    def rigidly_connected(self, a, b):
        """Only fixed joints on the tree path between a and b."""
        return all(self.joints[j]["type"] == "fixed" for j in self.path(a, b))

    def followers(self, master):
        return {n for n, j in self.joints.items() if j["mimic"] is not None and j["mimic"][0] == master}

    def same_jaw(self, a, b):
        """Both links belong to one jaw of a gripper driven by one master joint (mimic linkage), or one
        of them is the gripper base and the other a link of its jaws: the path between them has only the
        master and its mimic followers and does not pass through the base from one jaw to the other."""
        for master in {j["mimic"][0] for j in self.joints.values() if j["mimic"] is not None}:
            mechanism = {master} | self.followers(master)
            base = self.joints[master]["parent"]
            path = self.path(a, b)
            if not path or not all(j in mechanism for j in path):
                continue
            through_base = sum(1 for j in path if self.joints[j]["parent"] == base) > 1
            if not through_base:
                return True
        return False

    def movable(self):
        return [n for n, j in self.joints.items() if j["type"] in ("revolute", "prismatic") and j["mimic"] is None]

    def fk(self, q):
        poses = {self.root: np.eye(4)}
        for name in self.order:
            j = self.joints[name]
            value = q.get(name, 0.0)
            if j["mimic"] is not None:
                master, k, off = j["mimic"]
                value = k * q.get(master, 0.0) + off
            t = poses[j["parent"]] @ j["origin"]
            if j["type"] in ("revolute", "continuous"):
                t = t @ transform(axis_angle(j["axis"], value), np.zeros(3))
            elif j["type"] == "prismatic":
                t = t @ transform(np.eye(3), value * np.asarray(j["axis"], float))
            poses[j["child"]] = t
        return poses

    def place(self, poses):
        """World shapes {link: (spheres, hulls, bound center, bound radius)}."""
        out = {}
        for link in self.spheres:
            t = poses[link]
            spheres = [(t[:3, :3] @ c + t[:3, 3], r) for c, r in self.spheres[link]]
            hulls = [h.transformed(t) for h in self.hulls[link]]
            items = [(c, r) for c, r in spheres] + [(h.center, h.radius) for h in hulls]
            center = np.mean([c for c, _ in items], axis=0)
            radius = max(np.linalg.norm(c - center) + r for c, r in items)
            out[link] = (spheres, hulls, center, radius)
        return out


NEAR = 0.1  # shape pairs closer than this (bounding spheres) are evaluated, farther ones use the bound


def evaluate_pair(sa, sb):
    """(overlap, value) for two links: overlapping -> deepest overlap (<= 0), else the clearance (> 0;
    exact for sphere pairs and near sphere-hull pairs, a lower bound for hull-hull pairs)."""
    results = []
    (spa, hla, _, _), (spb, hlb, _, _) = sa, sb
    for ca, ra in spa:
        for cb, rb in spb:
            d = float(np.linalg.norm(ca - cb)) - ra - rb
            results.append((d < 0.0, d))
        for h in hlb:
            gap = float(np.linalg.norm(ca - h.center)) - h.radius - ra
            d = gap if gap > NEAR else sphere_convex(ca, ra, h)
            results.append((d < 0.0, d))
    for cb, rb in spb:
        for h in hla:
            gap = float(np.linalg.norm(cb - h.center)) - h.radius - rb
            d = gap if gap > NEAR else sphere_convex(cb, rb, h)
            results.append((d < 0.0, d))
    for ha in hla:
        for hb in hlb:
            gap = float(np.linalg.norm(ha.center - hb.center)) - ha.radius - hb.radius
            results.append((False, gap) if gap > NEAR else convex_convex(ha, hb))
    hits = [v for o, v in results if o]
    return (True, min(hits)) if hits else (False, min(v for _, v in results))


# ----------------------------------------------------------------------------------- analysis
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", default=os.path.join(REPO, "build/g2_model/g2_crs_omnipicker.urdf"))
    ap.add_argument("--config", default=os.path.join(REPO, "config/g2_bread_to_toaster.yaml"))
    ap.add_argument("--left-arm-samples", type=int, default=1500)
    ap.add_argument("--whole-body-samples", type=int, default=600)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--yaml", help="write the filter candidates (rigid, loop, linkage, always, static) to this YAML file")
    ap.add_argument("--verify", metavar="YAML",
                    help="exit with status 1 unless this filter file lists exactly the filter candidates")
    args = ap.parse_args()
    if not os.path.isfile(args.urdf):
        raise SystemExit(f"URDF not found: {args.urdf} (run scripts/setup_g2_model.sh)")

    t_start = time.time()
    cfg = yaml.safe_load(open(args.config, encoding="utf-8"))
    robot = Robot(args.urdf)
    links = sorted(robot.spheres)
    pairs = [(a, b) for i, a in enumerate(links) for b in links[i + 1:] if not robot.adjacent(a, b)]
    loop_of = {}
    for name, l1, l2 in robot.loops:
        loop_of[tuple(sorted((l1, l2)))] = name

    gripper = cfg["gripper"]
    left_master = gripper.get("sim_joint", "idx31_gripper_l_inner_joint1")
    right_master = left_master.replace("idx31_gripper_l", "idx71_gripper_r")
    g_open = float(gripper.get("sim_scale", 1.0)) * float(gripper["open_position"]) + float(gripper.get("sim_offset", 0.0))
    g_closed = float(gripper.get("sim_scale", 1.0)) * float(gripper["closed_position"]) + float(gripper.get("sim_offset", 0.0))
    init = {k: float(v) for k, v in (cfg["scene"]["initial_joints"] or {}).items()}
    init.setdefault(left_master, g_open)
    init.setdefault(right_master, 0.0)

    rng = np.random.default_rng(args.seed)
    left = [n for n in robot.movable() if "_arm_l_" in n]
    whole = [n for n in robot.movable() if robot.joints[n]["limit"] is not None]

    def sample(names, base):
        q = dict(base)
        for n in names:
            lo, hi = robot.joints[n]["limit"]
            q[n] = rng.uniform(lo, hi)
        return q

    families = {"initial": [init], "grippers": [], "left_arm": [], "whole_body": []}
    for g in np.linspace(g_open, g_closed, 9):
        families["grippers"].append({**init, left_master: g, right_master: g})
    for _ in range(args.left_arm_samples):
        q = sample(left, init)
        q[left_master] = rng.uniform(min(g_open, g_closed), max(g_open, g_closed))
        families["left_arm"].append(q)
    for _ in range(args.whole_body_samples):
        families["whole_body"].append(sample(whole, init))

    # pairs whose relative pose depends on the left arm or the left gripper
    left_links = {l for l in links if any(j in left or j == left_master for j in robot.chain(l))}
    stats = {p: {f: [0, 0] for f in families} for p in pairs}
    initial = {}
    deepest = {p: 0.0 for p in pairs}
    shallowest = {p: -math.inf for p in pairs}
    for family, configs in families.items():
        for q in configs:
            shapes = robot.place(robot.fk(q))
            for p in pairs:
                a, b = p
                if family == "left_arm" and a not in left_links and b not in left_links:
                    overlap, value = initial[p]
                else:
                    sa, sb = shapes[a], shapes[b]
                    if np.linalg.norm(sa[2] - sb[2]) - sa[3] - sb[3] > 0.0:
                        overlap, value = False, float(np.linalg.norm(sa[2] - sb[2]) - sa[3] - sb[3])
                    else:
                        overlap, value = evaluate_pair(sa, sb)
                if family == "initial":
                    initial[p] = (overlap, value)
                stats[p][family][1] += 1
                if overlap:
                    stats[p][family][0] += 1
                    deepest[p] = min(deepest[p], value)
                    shallowest[p] = max(shallowest[p], value)

    commanded = set(left) | {left_master} | robot.followers(left_master)
    rows = []
    for p in pairs:
        s = stats[p]
        hits = sum(v[0] for v in s.values())
        total = sum(v[1] for v in s.values())
        init_overlap, init_value = initial[p]
        whole_share = s["whole_body"][0] / max(1, s["whole_body"][1])
        if robot.rigidly_connected(*p) and hits:
            cat = "rigid"
        elif tuple(sorted(p)) in loop_of and hits:
            cat = "loop"
        elif robot.same_jaw(*p) and hits:
            cat = "linkage"
        elif hits == total:
            cat = "always"
        elif init_overlap and whole_share >= 0.9 and not any(j in commanded for j in robot.path(*p)):
            cat = "static"
        elif init_overlap:
            cat = "initial"
        elif hits:
            cat = "sometimes"
        else:
            cat = "clear"
        rows.append((cat, p, s, init_overlap, init_value))

    def pct(s, family):
        k, n = s[family]
        return f"{100.0 * k / n:5.1f}%" if n else "    -"

    print(f"links with collision geometry: {len(links)}, non-adjacent pairs: {len(pairs)}, "
          f"configurations: {sum(len(c) for c in families.values())}, {time.time() - t_start:.0f} s")
    big = sorted({(l, h.hull_vertices) for l in links for h in robot.hulls[l] if h.hull_vertices > 64})
    if big:
        print("hulls above the PhysX default hullVertexLimit (64): " + ", ".join(f"{l} {n}" for l, n in big))
    order = ["rigid", "loop", "linkage", "always", "static", "initial", "sometimes"]
    titles = {
        "rigid": "rigid: only fixed joints between them, shapes overlap (filter)",
        "loop": "loop: pinned by a removed <loop_joint> (filter)",
        "linkage": "linkage: links of one jaw linkage (filter)",
        "always": "always: overlapping in every configuration (filter, review the reason)",
        "static": "static: joint housing, no relative motion in this scene (filter, review the reason)",
        "initial": "initial: overlapping in the initial pose (FIX the pose or geometry, do not filter)",
        "sometimes": "sometimes: real collisions (keep enabled)",
    }
    print("\ncolumns: initial pose [mm] (< 0: overlap depth, upper bound for hull pairs; > 0: clearance, lower "
          "bound for hull pairs), overlap share in grippers / left_arm / whole_body, deepest overlap [mm]")
    for cat in order:
        sel = [r for r in rows if r[0] == cat]
        if not sel:
            continue
        print(f"\n# {titles[cat]}: {len(sel)}")
        sel.sort(key=lambda r: (-(r[2]['left_arm'][0] + r[2]['whole_body'][0]), r[1]))
        for _, (a, b), s, io, iv in sel:
            extra = f"  loop {loop_of[tuple(sorted((a, b)))]}" if tuple(sorted((a, b))) in loop_of else ""
            print(f"  {a:26s} {b:26s} {iv * 1000:8.1f} {pct(s, 'grippers')} {pct(s, 'left_arm')} "
                  f"{pct(s, 'whole_body')} {deepest[(a, b)] * 1000:8.1f}{extra}")
    for name, l1, l2 in robot.loops:
        if not any(r[1] == tuple(sorted((l1, l2))) and r[0] == "loop" for r in rows):
            print(f"note: loop joint {name} ({l1} - {l2}) never overlaps in the evaluated configurations")

    reasons = {
        "rigid": "固定関節だけでつながり相対運動がない (取り付け部)",
        "loop": "実機ではピン (URDF の loop_joint、PhysX には渡らない) で結合している指リンク機構",
        "linkage": "同じ指の 1 自由度リンク機構 (全関節が mimic で主関節に従う)。相対姿勢は開度だけで決まり、"
                   "重なりは細いリンクの凸包による。別の指どうしの組は除外しない",
        "always": "評価したすべての姿勢で重なる (関節の収納部)",
        "static": "このシーンで初期姿勢に保持する関節だけでつながり相対運動がない関節収納部",
    }
    candidates = [r for r in rows if r[0] in reasons]
    status = 1 if any(r[0] == "initial" for r in rows) else 0
    if args.yaml:
        with open(args.yaml, "w", encoding="utf-8") as f:
            f.write("# PhysX の自己衝突から除外するリンクの組。scripts/analyze_physx_self_collision.py が URDF の衝突形状から\n")
            f.write("# 生成する (--yaml)。関節でつながる親子リンクは PhysX が自動で除外するので含めない。\n")
            f.write(f"# 評価姿勢: 初期姿勢、グリッパー開閉 {len(families['grippers'])}、左腕ランダム {args.left_arm_samples}、"
                    f"全身ランダム {args.whole_body_samples} (seed {args.seed})\n")
            f.write("# evidence: 初期姿勢での重なり、重なりの深さの範囲、重なった姿勢の割合 (開閉 / 左腕 / 全身)、間の関節\n")
            f.write("filtered_pairs:\n")
            for cat, (a, b), s, io, iv in candidates:
                joints = [j for j in robot.path(a, b) if robot.joints[j]["type"] != "fixed"]
                lo, hi = max(0.0, -shallowest[(a, b)] * 1000), max(0.0, -deepest[(a, b)] * 1000)
                depth = "0.1 mm 未満" if hi < 0.05 else f"{lo:.1f}-{hi:.1f} mm"
                f.write(f"  - links: [{a}, {b}]\n")
                f.write(f"    category: {cat}\n")
                f.write(f"    reason: {reasons[cat]}\n")
                f.write(f"    evidence: \"初期 {iv * 1000:.1f} mm, 重なり {depth}, 開閉 {pct(s, 'grippers').strip()}, "
                        f"左腕 {pct(s, 'left_arm').strip()}, 全身 {pct(s, 'whole_body').strip()}, "
                        f"間の関節 {', '.join(joints) if joints else 'なし (固定)'}\"\n")
        print(f"\nwritten: {args.yaml}")
    if args.verify:
        with open(args.verify, encoding="utf-8") as f:
            listed = {tuple(sorted(e["links"])) for e in (yaml.safe_load(f) or {}).get("filtered_pairs", [])}
        wanted = {tuple(sorted(r[1])) for r in candidates}
        for p in sorted(wanted - listed):
            print(f"verify: missing in {args.verify}: {p[0]} {p[1]}")
        for p in sorted(listed - wanted):
            print(f"verify: not a filter candidate: {p[0]} {p[1]}")
        if wanted != listed:
            status = 1
        else:
            print(f"verify: {args.verify} lists the {len(wanted)} filter candidates")
    return status


if __name__ == "__main__":
    sys.exit(main())
