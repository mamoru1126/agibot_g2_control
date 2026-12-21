#!/usr/bin/env python3
# Copyright (c) 2026 mamoru1126
"""Isaac Sim 6.2 scene for the AgiBot G2 bread-to-toaster task.

Builds the scene (G2 with OmniPicker grippers, table, round bun, NT-D700-like oven toaster with the
door open, head / left-wrist RGB-D cameras), publishes it over ROS 2 and applies the joint commands
of the C++ application (g2_bread_to_toaster_isaac).

Run with the Python bundled with Isaac Sim (3.12), without sourcing a system ROS 2 installation:
Isaac Sim then loads its bundled ROS 2 libraries (Humble on Ubuntu 22.04, Jazzy on 24.04 and in the
official container) and Fast DDS.

    docker compose run --rm isaac                                   # official container (docs/isaac_sim.md)
    ~/isaacsim/python.sh sim/isaac/run_g2_toaster_scene.py          # workstation install

ROS 2 interface (prefix = sim.topic_prefix, default /g2_sim):
    /clock                                  rosgraph_msgs/Clock
    <prefix>/joint_states                   sensor_msgs/JointState (all joints)
    <prefix>/joint_command                  sensor_msgs/JointState: position = drive target,
                                            effort = gravity feed-forward (applied every physics step)
    <prefix>/joint_gains                    sensor_msgs/JointState: position = stiffness [N m/rad],
                                            velocity = damping [N m s/rad]
    <prefix>/{head,hand_left}/{rgb,depth,camera_info}

The application never commands torque directly; the effort field carries the gravity compensation
computed by the simulated G2 controller, mirroring the real robot (GDK 4.2.5 has no torque API).

PhysX self-collision of the robot is off by default (isaac.self_collision). With --self-collision on
the URDF is imported with allow_self_collision into its own USD cache, the reviewed link pairs of
sim/isaac/physx_filtered_pairs.yaml are filtered (UsdPhysics.FilteredPairsAPI), and the contacts of
the robot links are logged. --check runs staged checks without the application (docs/isaac_sim.md).
"""

import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default=os.path.join(REPO, "config", "g2_bread_to_toaster.yaml"))
    p.add_argument("--urdf", default=None, help="robot URDF with meshes (default: isaac.robot_urdf)")
    p.add_argument("--robot-usd", default=None, help="use an already converted robot USD")
    p.add_argument("--usd-cache", default=None,
                   help="URDF->USD output folder (default: build/g2_usd); with self-collision on, its subfolder "
                        "self_collision")
    p.add_argument("--headless", action="store_true", help="run without a window")
    p.add_argument("--livestream", action="store_true",
                   help="headless with WebRTC livestream (Isaac Sim WebRTC Streaming Client, 127.0.0.1)")
    p.add_argument("--physics-hz", type=float, default=None)
    p.add_argument("--render-hz", type=float, default=None)
    p.add_argument("--bun-offset", type=float, nargs=2, default=(0.0, 0.0), metavar=("DX", "DY"))
    p.add_argument("--camera-skip", type=int, default=None,
                   help="publish camera topics every N+1 rendered frames (default: isaac.camera_frame_skip)")
    p.add_argument("--self-collision", choices=("on", "off"), default=None,
                   help="PhysX self-collision of the robot (default: isaac.self_collision, off)")
    p.add_argument("--filtered-pairs", default=os.path.join(HERE, "physx_filtered_pairs.yaml"),
                   help="link pairs that PhysX must not collide (used with self-collision on)")
    p.add_argument("--hull-vertex-limit", type=int, default=None,
                   help="physxConvexHullCollision:hullVertexLimit of the robot mesh colliders (PhysX default 64, "
                        "max 255; larger hulls are cooked into a slightly larger shape)")
    p.add_argument("--contact-log", action="store_true",
                   help="log the contacts of the robot links (always on with self-collision or --check)")
    p.add_argument("--check", choices=("static", "grippers", "arm", "probe", "all"), default=None,
                   help="staged checks without the application (sim/isaac/self_collision_checks.yaml); "
                        "writes the --report and exits with 0 when every stage passes")
    p.add_argument("--check-config", default=os.path.join(HERE, "self_collision_checks.yaml"))
    p.add_argument("--report", default=None,
                   help="JSON report: settings, attributes and contacts (--check default: <G2_REPORT_DIR or "
                        "build/self_collision_check>/<time>-<on|off>.json)")
    args = p.parse_args()
    if args.hull_vertex_limit is not None and not 4 <= args.hull_vertex_limit <= 255:
        p.error("--hull-vertex-limit must be between 4 and 255")
    return args


ARGS = parse_args()
sys.path.insert(0, HERE)
import self_collision_tools as sct  # noqa: E402  (no Isaac Sim imports)

from isaacsim import SimulationApp  # noqa: E402

if ARGS.livestream:  # same settings as standalone_examples/api/isaacsim.simulation_app/livestream.py
    simulation_app = SimulationApp({"width": 1280, "height": 720, "window_width": 1920, "window_height": 1080,
                                    "headless": True, "hide_ui": False})
else:
    simulation_app = SimulationApp({"headless": ARGS.headless})

import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.usd  # noqa: E402
try:
    import yaml  # noqa: E402
except ImportError:  # pragma: no cover
    print("[g2_scene] PyYAML is missing: ~/isaacsim/python.sh -m pip install pyyaml", flush=True)
    simulation_app.close()
    sys.exit(1)
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

for _ext in ("isaacsim.ros2.core", "isaacsim.ros2.bridge", "isaacsim.ros2.nodes", "isaacsim.sensors.physics.nodes",
             "isaacsim.core.nodes", "isaacsim.asset.importer.urdf"):
    try:
        enable_extension(_ext)
    except Exception:  # noqa: BLE001  (an extension that does not exist in this release is skipped)
        pass
if ARGS.livestream:
    simulation_app.set_setting("/app/window/drawMouse", True)
    enable_extension("omni.kit.livestream.app")
simulation_app.update()

from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

DEG = 180.0 / math.pi
LEFT_ARM = [f"idx2{i}_arm_l_joint{i}" for i in range(1, 8)]
GRAPH = "/World/G2Graph"


def log(msg):
    print(f"[g2_scene] {msg}", flush=True)


# --------------------------------------------------------------------------- configuration
def load_config(path):
    with open(path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    base = os.path.dirname(os.path.abspath(path))
    return cfg, base


CFG, CFG_DIR = load_config(ARGS.config)
ISAAC = CFG.get("isaac", {}) or {}
SIM = CFG.get("sim", {}) or {}
SCENE = CFG.get("scene", {}) or {}
PREFIX = SIM.get("topic_prefix", "/g2_sim")
SELF_COLLISION = (ARGS.self_collision == "on") if ARGS.self_collision else bool(ISAAC.get("self_collision", False))
CONTACT_LOG = SELF_COLLISION or ARGS.contact_log or ARGS.check is not None or ARGS.report is not None
USD_CACHE = ARGS.usd_cache or os.path.join(REPO, "build", "g2_usd")
if SELF_COLLISION:  # its own import (allow_self_collision), kept next to the default one
    USD_CACHE = os.path.join(USD_CACHE, "self_collision")
ROBOT_ROOT = "/World/G2"
PHYSICS_HZ = ARGS.physics_hz or float(ISAAC.get("physics_hz", 240))
RENDER_HZ = ARGS.render_hz or float(ISAAC.get("render_hz", 60))
CAMERA_SKIP = ARGS.camera_skip if ARGS.camera_skip is not None else int(ISAAC.get("camera_frame_skip", 5))


def resolve(path):
    return path if os.path.isabs(path) else os.path.normpath(os.path.join(CFG_DIR, path))


# --------------------------------------------------------------------------- helpers
def quat_xyzw_to_matrix(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def matrix_to_quatd(r):
    m = Gf.Matrix3d(*[float(v) for v in r.T.flatten()])  # Gf matrices are row-vector convention
    return m.ExtractRotation().GetQuat()


def set_local_pose(prim, translation, quat):
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*[float(v) for v in translation]))
    xf.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(quat)


def make_material(stage, path, rgb, roughness=0.6, friction=None):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    if friction is not None:
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(friction)
        api.CreateDynamicFrictionAttr(friction)
        api.CreateRestitutionAttr(0.0)
    return mat


def bind(prim, mat, physics=False):
    binding = UsdShade.MaterialBindingAPI.Apply(prim)
    binding.Bind(mat)
    if physics:
        binding.Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


def add_box(stage, path, center, size, mat, collision=True):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube)
    xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in center]))
    xf.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in size]))
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    bind(cube.GetPrim(), mat, physics=collision)
    return cube


# --------------------------------------------------------------------------- robot
def clean_urdf(urdf_path, out_path):
    """Prepare a PhysX-compatible copy without Genie Sim extensions and massless frame links."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    for el in root.findall("loop_joint"):
        root.remove(el)
    for link in root.findall("link"):
        for el in link.findall("collision_checking"):
            link.remove(el)
        if link.find("inertial") is None:
            inertial = ET.SubElement(link, "inertial")
            ET.SubElement(inertial, "mass", {"value": "0.1"})
            ET.SubElement(inertial, "inertia", {
                "ixx": "0.0001", "ixy": "0", "ixz": "0",
                "iyy": "0.0001", "iyz": "0", "izz": "0.0001",
            })
    tree.write(out_path, encoding="utf-8", xml_declaration=True)
    return out_path


URDF_PREPROCESS_VERSION = 5


def convert_urdf(urdf_path, out_dir, allow_self_collision):
    """URDF -> USD with the Isaac Sim 6.x importer; the result is cached per URDF modification time and
    import settings. Returns (usd path, import settings)."""
    os.makedirs(out_dir, exist_ok=True)
    cache_file = os.path.join(out_dir, "import_cache.json")
    stamp = os.path.getmtime(urdf_path)
    settings = {"fix_base": True, "merge_fixed_joints": False, "merge_mesh": False, "collision_from_visuals": False,
                "allow_self_collision": bool(allow_self_collision)}
    try:
        with open(cache_file, "r", encoding="utf-8") as f:
            cache = json.load(f)
        if (cache.get("urdf") == urdf_path and cache.get("mtime") == stamp and
                cache.get("preprocess_version") == URDF_PREPROCESS_VERSION and
                cache.get("import_settings") == settings and os.path.isfile(cache.get("usd", ""))):
            log(f"cached robot USD: {cache['usd']} (import settings {settings})")
            return cache["usd"], settings
    except (OSError, ValueError):
        pass

    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    cleaned = clean_urdf(urdf_path, os.path.join(out_dir, "g2_sim.urdf"))
    config = URDFImporterConfig(urdf_path=cleaned, usd_path=out_dir, **settings)
    usd_path = URDFImporter(config).import_urdf()
    log(f"URDF -> USD: {usd_path} (import settings {settings})")
    with open(cache_file, "w", encoding="utf-8") as f:
        json.dump({
            "urdf": urdf_path,
            "mtime": stamp,
            "preprocess_version": URDF_PREPROCESS_VERSION,
            "import_settings": settings,
            "usd": usd_path,
        }, f)
    return usd_path, settings


def reference_robot(stage, usd_path, prim_path):
    """Reference the robot asset; uses its default prim, or its first root prim if none is set."""
    layer = Sdf.Layer.FindOrOpen(usd_path)
    if layer is None:
        raise RuntimeError(f"cannot open {usd_path}")
    prim = stage.DefinePrim(prim_path, "Xform")
    if layer.defaultPrim:
        prim.GetReferences().AddReference(usd_path)
    elif layer.rootPrims:
        prim.GetReferences().AddReference(usd_path, layer.rootPrims[0].path)
    else:
        raise RuntimeError(f"{usd_path} has no root prim")
    physics_variant = prim.GetVariantSets().GetVariantSet("Physics")
    if "physx" in physics_variant.GetVariantNames():
        if not physics_variant.SetVariantSelection("physx"):
            raise RuntimeError(f"could not select the PhysX variant in {usd_path}")
    return prim


def find_prims_by_name(stage, root, names):
    """Link prims by name: rigid bodies first, then plain Xforms (frames without mass)."""
    candidates = {}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        name = prim.GetName()
        if name not in names:
            continue
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            rank = 0
        elif prim.IsA(UsdGeom.Xform):
            rank = 1
        else:
            rank = 2
        if name not in candidates or rank < candidates[name][0]:
            candidates[name] = (rank, prim)
    return {name: prim for name, (_, prim) in candidates.items()}


def articulation_root(stage, root):
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return prim.GetPath().pathString
    raise RuntimeError(f"no ArticulationRootAPI under {root}")


def joint_prims(stage, root):
    joints = {}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
            joints[prim.GetName()] = prim
    return joints


def set_drive(prim, stiffness_si, damping_si, max_force=None, target_si=None):
    """Joint drive in USD units (angular: per degree)."""
    angular = prim.IsA(UsdPhysics.RevoluteJoint)
    token = "angular" if angular else "linear"
    k = math.pi / 180.0 if angular else 1.0
    drive = UsdPhysics.DriveAPI.Apply(prim, token)
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(float(stiffness_si * k))
    drive.CreateDampingAttr(float(damping_si * k))
    if max_force is not None:
        drive.CreateMaxForceAttr(float(max_force))
    if target_si is not None:
        drive.CreateTargetPositionAttr(float(target_si * (DEG if angular else 1.0)))


def mimic_followers(urdf_path, master):
    """Follower joints of `master` in the URDF: {name: (multiplier, offset)}."""
    out = {}
    try:
        root = ET.parse(urdf_path).getroot()
    except Exception as exc:  # noqa: BLE001
        log(f"cannot parse URDF for mimic joints: {exc}")
        return out
    for j in root.findall("joint"):
        m = j.find("mimic")
        if m is not None and m.get("joint") == master:
            out[j.get("name")] = (float(m.get("multiplier", 1.0)), float(m.get("offset", 0.0)))
    return out


def has_physx_mimic(prim):
    return any("MimicJoint" in s and "Newton" not in s for s in prim.GetAppliedSchemas())


# --------------------------------------------------------------------------- self-collision
def owning_body(prim):
    while prim and prim.IsValid():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return prim
        prim = prim.GetParent()
    return None


def inspect_robot(stage, art_root):
    """Collision-related attributes of the robot as composed on the stage (logged and reported)."""
    root = stage.GetPrimAtPath(ROBOT_ROOT)
    art = stage.GetPrimAtPath(art_root)
    bodies, colliders_of, approximations, hull_limits = [], {}, {}, {}
    joints, filtered, parent_child, outside, collision_enabled = 0, [], [], [], []
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies.append(prim.GetName())
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            body = owning_body(prim)
            name = body.GetName() if body else "(no rigid body)"
            colliders_of[name] = colliders_of.get(name, 0) + 1
            if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                kind = str(UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get())
            else:
                kind = prim.GetTypeName()
            approximations[kind] = approximations.get(kind, 0) + 1
            if prim.HasAPI(PhysxSchema.PhysxConvexHullCollisionAPI):
                limit = PhysxSchema.PhysxConvexHullCollisionAPI(prim).GetHullVertexLimitAttr().Get()
                hull_limits[str(limit)] = hull_limits.get(str(limit), 0) + 1
        if prim.IsA(UsdPhysics.Joint):
            joints += 1
            joint = UsdPhysics.Joint(prim)
            ends = [t.name for t in joint.GetBody0Rel().GetTargets()[:1] + joint.GetBody1Rel().GetTargets()[:1]]
            if joint.GetCollisionEnabledAttr().Get():
                collision_enabled.append(prim.GetName())
            if len(ends) == 2:
                if joint.GetExcludeFromArticulationAttr().Get():
                    outside.append([prim.GetName()] + ends)
                else:
                    parent_child.append(ends)
        if prim.HasAPI(UsdPhysics.FilteredPairsAPI):
            for target in UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().GetTargets():
                filtered.append([prim.GetName(), target.name])
    # Parent/child pairs are known only after all colliders are counted.
    parent_child = [p for p in parent_child if p[0] in colliders_of and p[1] in colliders_of]
    enabled, authored = None, False
    if art.HasAPI(PhysxSchema.PhysxArticulationAPI):
        attr = PhysxSchema.PhysxArticulationAPI(art).GetEnabledSelfCollisionsAttr()
        enabled, authored = attr.Get(), attr.HasAuthoredValue()
    return {
        "articulation_root": art_root,
        "enabled_self_collisions": enabled,
        "enabled_self_collisions_authored": authored,
        "rigid_bodies": len(bodies),
        "bodies_with_colliders": len([b for b in colliders_of if b != "(no rigid body)"]),
        "colliders": sum(colliders_of.values()),
        "collider_approximations": approximations,
        "hull_vertex_limits": hull_limits,
        "joints": joints,
        "joints_with_collision_enabled": collision_enabled,
        "joints_excluded_from_articulation": outside,
        "parent_child_pairs_with_colliders": parent_child,
        "filtered_pairs": filtered,
    }


def apply_filtered_pairs(stage, entries):
    """Filters the reviewed link pairs on the rigid bodies of the robot (fails if one is missing)."""
    names = {n for e in entries for n in e["links"]}
    links = find_prims_by_name(stage, ROBOT_ROOT, names)
    missing = sorted(n for n in names if n not in links or not links[n].HasAPI(UsdPhysics.RigidBodyAPI))
    if missing:
        raise RuntimeError(f"filtered-pair links are not rigid bodies of the robot: {missing}")
    for e in entries:
        a, b = (links[n] for n in e["links"])
        UsdPhysics.FilteredPairsAPI.Apply(a).CreateFilteredPairsRel().AddTarget(b.GetPath())
    return [e["links"] for e in entries]


def set_hull_vertex_limit(stage, limit):
    changed, skipped = 0, 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_ROOT), Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)):
        if not prim.HasAPI(UsdPhysics.MeshCollisionAPI):
            continue
        if prim.IsInstanceProxy():
            skipped += 1
            continue
        PhysxSchema.PhysxConvexHullCollisionAPI.Apply(prim).CreateHullVertexLimitAttr(int(limit))
        changed += 1
    log(f"hullVertexLimit {limit} on {changed} mesh colliders" + (f", {skipped} instance proxies skipped" if skipped else ""))


def enable_contact_reports(stage):
    count = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_ROOT)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
            count += 1
    return count


def vector_norm(v):
    try:
        return math.sqrt(float(v.x) ** 2 + float(v.y) ** 2 + float(v.z) ** 2)
    except AttributeError:
        return math.sqrt(sum(float(c) ** 2 for c in v))


def write_report(path, report):
    text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False, default=str)
    try:
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(text + "\n")
        log(f"report: {path}")
    except OSError as exc:  # e.g. a read-only mount: keep the content in the log
        log(f"cannot write the report {path} ({exc}); its content follows\n{text}")


# --------------------------------------------------------------------------- scene objects
def build_table(stage):
    h = float(SCENE.get("table_height", 0.80))
    cx, cy = SCENE.get("table_center", [0.75, 0.10])
    sx, sy = SCENE.get("table_size", [0.70, 1.00])
    mat = make_material(stage, "/World/Looks/Table", (0.70, 0.68, 0.63), friction=0.8)
    add_box(stage, "/World/Table", (cx, cy, h / 2.0), (sx, sy, h), mat)


def build_toaster(stage):
    t = CFG["toaster"]
    bx, by, bz = t["base_center"]
    yaw = float(t["yaw"])
    depth, width, height = t["body_size"]
    cd, cw, ch = t["cavity_size"]
    floor = float(t["cavity_floor_height"])
    lat = float(t["cavity_lateral_offset"])
    rack = float(t["rack_height"])
    door_len = float(t.get("door_length", 0.12))
    door_th = float(t.get("door_thickness", 0.02))
    root = UsdGeom.Xform.Define(stage, "/World/Toaster")
    set_local_pose(root.GetPrim(), (bx, by, bz), Gf.Quatd(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
    body = make_material(stage, "/World/Looks/ToasterBody", (0.05, 0.05, 0.055), roughness=0.4, friction=0.6)
    metal = make_material(stage, "/World/Looks/ToasterRack", (0.55, 0.55, 0.55), roughness=0.3, friction=0.6)
    front = depth / 2.0
    back = front - cd
    y0, y1 = lat - cw / 2.0, lat + cw / 2.0
    p = "/World/Toaster/"
    # Shell around the cavity (local frame: x towards the door, z up from the table).
    add_box(stage, p + "Bottom", (0.0, 0.0, floor / 2.0), (depth, width, floor), body)
    add_box(stage, p + "Top", (0.0, 0.0, (floor + ch + height) / 2.0), (depth, width, height - floor - ch), body)
    add_box(stage, p + "Back", ((-depth / 2.0 + back) / 2.0, 0.0, floor + ch / 2.0), (back + depth / 2.0, width, ch), body)
    add_box(stage, p + "WallMinusY", ((back + front) / 2.0, (-width / 2.0 + y0) / 2.0, floor + ch / 2.0),
            (cd, y0 + width / 2.0, ch), body)
    add_box(stage, p + "WallPlusY", ((back + front) / 2.0, (y1 + width / 2.0) / 2.0, floor + ch / 2.0),
            (cd, width / 2.0 - y1, ch), body)
    # Rack (thin plate) and the open drop-down door.
    add_box(stage, p + "Rack", ((back + front) / 2.0, lat, floor + rack - 0.0015), (cd - 0.01, cw - 0.01, 0.003), metal)
    add_box(stage, p + "Door", (front + door_len / 2.0, lat, floor - 0.005 - door_th / 2.0),
            (door_len, cw + 0.02, door_th), body)


def build_bun(stage):
    d = float(SCENE.get("bun_diameter", 0.068))
    h = float(SCENE.get("bun_height", 0.052))
    mass = float(SCENE.get("bun_mass", 0.04))
    x, y = SCENE.get("bun_xy", [0.55, 0.30])
    x += ARGS.bun_offset[0]
    y += ARGS.bun_offset[1]
    z = float(SCENE.get("table_height", 0.80))
    a = d / 2.0
    rings, segs = 10, 32
    pts, faces, counts = [], [], []
    for r in range(rings + 1):  # dome surface, from the rim (r=0) to the apex (r=rings)
        phi = (math.pi / 2.0) * r / rings
        rad, zz = a * math.cos(phi), h * math.sin(phi)
        for s in range(segs):
            th = 2.0 * math.pi * s / segs
            pts.append(Gf.Vec3f(rad * math.cos(th), rad * math.sin(th), zz))
    for r in range(rings):
        for s in range(segs):
            i0 = r * segs + s
            i1 = r * segs + (s + 1) % segs
            faces += [i0, i1, i1 + segs, i0 + segs]
            counts.append(4)
    center = len(pts)
    pts.append(Gf.Vec3f(0.0, 0.0, 0.0))  # flat bottom
    for s in range(segs):
        faces += [center, (s + 1) % segs, s]
        counts.append(3)
    xform = UsdGeom.Xform.Define(stage, "/World/Bun")
    xform.AddTranslateOp().Set(Gf.Vec3d(x, y, z + 0.0005))
    mesh = UsdGeom.Mesh.Define(stage, "/World/Bun/Mesh")
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexIndicesAttr(faces)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateSubdivisionSchemeAttr("none")
    prim = xform.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
    mat = make_material(stage, "/World/Looks/Bun", (0.55, 0.22, 0.05), roughness=0.7,
                        friction=float(ISAAC.get("bun_friction", 1.0)))
    bind(mesh.GetPrim(), mat, physics=True)
    log(f"bun at ({x:.3f}, {y:.3f}) d={d} h={h}")


def add_camera(stage, parent_prim, name, cam_cfg):
    path = parent_prim.GetPath().AppendChild(name)
    cam = UsdGeom.Camera.Define(stage, path)
    w, h = int(cam_cfg["width"]), int(cam_cfg["height"])
    fx = float(cam_cfg["fx"])
    aperture = 20.955
    cam.CreateHorizontalApertureAttr(aperture)
    cam.CreateVerticalApertureAttr(aperture * h / w)
    cam.CreateFocalLengthAttr(fx * aperture / w)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 10.0))
    # Optical frame (x right, y down, z forward) -> USD camera (x right, y up, -z forward).
    r_opt = quat_xyzw_to_matrix(cam_cfg["rotation_xyzw"])
    r_usd = r_opt @ np.diag([1.0, -1.0, -1.0])
    set_local_pose(cam.GetPrim(), cam_cfg["translation"], matrix_to_quatd(r_usd))
    return path.pathString, w, h


# --------------------------------------------------------------------------- OmniGraph (ROS 2)
def build_graph(art_root, cameras):
    keys = og.Controller.Keys
    nodes = [
        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ("ReadJointState", "isaacsim.sensors.physics.IsaacReadJointState"),
        ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
        ("SubscribeCommand", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
        ("SubscribeGains", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
    ]
    connect = [
        ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
        ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
        ("Context.outputs:context", "PublishClock.inputs:context"),
        ("OnPlaybackTick.outputs:tick", "ReadJointState.inputs:execIn"),
        ("ReadJointState.outputs:execOut", "PublishJointState.inputs:execIn"),
        ("ReadJointState.outputs:jointNames", "PublishJointState.inputs:jointNames"),
        ("ReadJointState.outputs:jointPositions", "PublishJointState.inputs:jointPositions"),
        ("ReadJointState.outputs:jointVelocities", "PublishJointState.inputs:jointVelocities"),
        ("ReadJointState.outputs:jointEfforts", "PublishJointState.inputs:jointEfforts"),
        ("ReadJointState.outputs:jointDofTypes", "PublishJointState.inputs:jointDofTypes"),
        ("ReadJointState.outputs:stageMetersPerUnit", "PublishJointState.inputs:stageMetersPerUnit"),
        ("ReadJointState.outputs:sensorTime", "PublishJointState.inputs:sensorTime"),
        ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
        ("Context.outputs:context", "PublishJointState.inputs:context"),
        ("OnPlaybackTick.outputs:tick", "SubscribeCommand.inputs:execIn"),
        ("Context.outputs:context", "SubscribeCommand.inputs:context"),
        ("OnPlaybackTick.outputs:tick", "SubscribeGains.inputs:execIn"),
        ("Context.outputs:context", "SubscribeGains.inputs:context"),
    ]
    values = [
        ("ReadSimTime.inputs:resetOnStop", True),
        ("ReadJointState.inputs:prim", [Sdf.Path(art_root)]),
        ("PublishClock.inputs:topicName", "/clock"),
        ("PublishJointState.inputs:topicName", PREFIX + "/joint_states"),
        ("SubscribeCommand.inputs:topicName", PREFIX + "/joint_command"),
        ("SubscribeGains.inputs:topicName", PREFIX + "/joint_gains"),
    ]
    for name, cam_path, w, h in cameras:
        rp, rgb, dep, info = f"RP_{name}", f"Rgb_{name}", f"Depth_{name}", f"Info_{name}"
        nodes += [
            (rp, "isaacsim.core.nodes.IsaacCreateRenderProduct"),
            (rgb, "isaacsim.ros2.bridge.ROS2CameraHelper"),
            (dep, "isaacsim.ros2.bridge.ROS2CameraHelper"),
            (info, "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
        ]
        connect += [
            ("OnPlaybackTick.outputs:tick", f"{rp}.inputs:execIn"),
            (f"{rp}.outputs:execOut", f"{rgb}.inputs:execIn"),
            (f"{rp}.outputs:execOut", f"{dep}.inputs:execIn"),
            (f"{rp}.outputs:execOut", f"{info}.inputs:execIn"),
            (f"{rp}.outputs:renderProductPath", f"{rgb}.inputs:renderProductPath"),
            (f"{rp}.outputs:renderProductPath", f"{dep}.inputs:renderProductPath"),
            (f"{rp}.outputs:renderProductPath", f"{info}.inputs:renderProductPath"),
            ("Context.outputs:context", f"{rgb}.inputs:context"),
            ("Context.outputs:context", f"{dep}.inputs:context"),
            ("Context.outputs:context", f"{info}.inputs:context"),
        ]
        values += [
            (f"{rp}.inputs:cameraPrim", [Sdf.Path(cam_path)]),
            (f"{rp}.inputs:width", w),
            (f"{rp}.inputs:height", h),
            (f"{rgb}.inputs:type", "rgb"),
            (f"{rgb}.inputs:topicName", f"{PREFIX}/{name}/rgb"),
            (f"{rgb}.inputs:frameId", f"{name}_optical"),
            (f"{dep}.inputs:type", "depth"),
            (f"{dep}.inputs:topicName", f"{PREFIX}/{name}/depth"),
            (f"{dep}.inputs:frameId", f"{name}_optical"),
            (f"{info}.inputs:topicName", f"{PREFIX}/{name}/camera_info"),
            (f"{info}.inputs:frameId", f"{name}_optical"),
        ]
    og.Controller.edit(
        {"graph_path": GRAPH, "evaluator_name": "execution"},
        {keys.CREATE_NODES: nodes, keys.CONNECT: connect, keys.SET_VALUES: values},
    )
    optional = [("SubscribeCommand.inputs:queueSize", 1), ("SubscribeGains.inputs:queueSize", 1)]
    # Images are large (about 1 MB each): publish them at a reduced rate, the task only needs a few frames.
    for name, _, _, _ in cameras:
        for node in (f"Rgb_{name}", f"Depth_{name}", f"Info_{name}"):
            optional.append((f"{node}.inputs:frameSkipCount", max(0, CAMERA_SKIP)))
    for attr, value in optional:
        try:
            og.Controller.set(og.Controller.attribute(f"{GRAPH}/{attr}"), value)
        except Exception as exc:  # noqa: BLE001
            log(f"optional attribute {attr} not set: {exc}")


def read_output(node, attr):
    try:
        value = og.Controller.get(og.Controller.attribute(f"{GRAPH}/{node}.outputs:{attr}"))
    except Exception:  # noqa: BLE001
        return []
    return [] if value is None else list(value)


# --------------------------------------------------------------------------- staged checks
def run_checks(world, robot, index, master, followers, software_mimic, right_master, right_followers,
               right_software, open_pos, init, state):
    """Staged self-collision checks without the application (--check). Returns the stage results."""
    checks = sct.load_checks(ARGS.check_config)
    closed = float(CFG["gripper"].get("sim_scale", 1.0)) * float(CFG["gripper"]["closed_position"]) + \
        float(CFG["gripper"].get("sim_offset", 0.0))
    stages = sct.build_stages(checks, init, master, right_master, open_pos, closed)
    if ARGS.check != "all":
        stages = [st for st in stages if st.name == ARGS.check]
    names = list(robot.dof_names)
    results = []
    for stage in stages:
        monitor = sct.StageMonitor(stage, checks, ROBOT_ROOT)
        state["monitor"] = monitor
        log(f"check {stage.name}: {stage.description} ({stage.duration:.1f} s)")
        steps = int(math.ceil(stage.duration * PHYSICS_HZ))
        for k in range(steps + 1):
            t = k / PHYSICS_HZ
            targets = stage.targets(t)
            commanded = dict(targets)
            for joint_names, source, table in ((software_mimic, master, followers),
                                               (right_software, right_master, right_followers)):
                for f in joint_names:
                    mult, off = table[f]
                    commanded[f] = mult * targets[source] + off
            idx = [index[n] for n in commanded if n in index]
            robot.apply_action(ArticulationAction(joint_positions=np.array([commanded[n] for n in commanded if n in index]),
                                                  joint_indices=np.array(idx)))
            state["stage_time"] = t
            world.step(render=False)
            efforts = None
            try:
                efforts = robot._articulation_view.get_measured_joint_efforts()[0]  # noqa: SLF001
            except Exception:  # noqa: BLE001
                pass
            monitor.record(t, names, robot.get_joint_positions(), robot.get_joint_velocities(), targets, efforts)
            if monitor.stopped:
                break
        result = monitor.result()
        results.append(result)
        state["monitor"] = None
        verdict = "OK" if result["ok"] else "NG"
        log(f"check {stage.name}: {verdict}, final arm error {result['final_arm_error_rad']} rad, "
            f"self contacts {sum(1 for c in result['self_contacts'] if c['touching'])}")
        for line in result["failures"] + result["notes"]:
            log(f"  {line}")
        if monitor.stopped:
            log("check: stopped, the remaining stages are skipped")
            break
    return results


# --------------------------------------------------------------------------- main
def main():
    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / PHYSICS_HZ, rendering_dt=1.0 / RENDER_HZ)

    # Lights and ground.
    UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(800.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2500.0)
    set_local_pose(sun.GetPrim(), (0.0, 0.0, 0.0), Gf.Quatd(0.9238795, 0.3826834, 0.0, 0.0))
    ground = make_material(stage, "/World/Looks/Ground", (0.42, 0.42, 0.42), friction=0.8)
    # The fixed-base URDF's wheels extend below its origin.
    PhysicsSchemaTools.addGroundPlane(stage, "/World/Ground", "Z", 20.0,
                                     Gf.Vec3f(0.0, 0.0, -0.06), Gf.Vec3f(0.42, 0.42, 0.42))
    bind(stage.GetPrimAtPath("/World/Ground"), ground, physics=True)

    # Robot.
    urdf = ARGS.urdf or resolve(ISAAC.get("robot_urdf", "../build/g2_model/g2_crs_omnipicker.urdf"))
    robot_usd = ARGS.robot_usd
    import_settings = None
    if robot_usd is None:
        if not os.path.isfile(urdf):
            log(f"URDF not found: {urdf}\n  run scripts/setup_g2_model.sh first (see docs/isaac_sim.md)")
            return 1
        robot_usd, import_settings = convert_urdf(urdf, USD_CACHE, SELF_COLLISION)
    reference_robot(stage, robot_usd, ROBOT_ROOT)
    simulation_app.update()
    art_root = articulation_root(stage, ROBOT_ROOT)
    asset_settings = inspect_robot(stage, art_root)  # as imported, before the launcher's settings
    art_api = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(art_root))
    # Without self-collision the C++ planner alone keeps the arm away from the body. With it, PhysX
    # collides every pair of links except parent/child and the reviewed filtered pairs.
    art_api.CreateEnabledSelfCollisionsAttr(SELF_COLLISION)
    try:  # more solver iterations for stable finger contacts
        art_api.CreateSolverPositionIterationCountAttr(32)
        art_api.CreateSolverVelocityIterationCountAttr(4)
    except Exception as exc:  # noqa: BLE001
        log(f"articulation solver settings skipped: {exc}")
    filtered = []
    if SELF_COLLISION:
        filtered = apply_filtered_pairs(stage, sct.load_filtered_pairs(ARGS.filtered_pairs))
    if ARGS.hull_vertex_limit is not None:
        set_hull_vertex_limit(stage, ARGS.hull_vertex_limit)
    contact_bodies = enable_contact_reports(stage) if CONTACT_LOG else 0
    settings = inspect_robot(stage, art_root)
    joints = joint_prims(stage, ROBOT_ROOT)
    log(f"articulation root {art_root}, {len(joints)} joints, {settings['rigid_bodies']} rigid bodies, "
        f"{settings['colliders']} colliders {settings['collider_approximations']}")
    log(f"self-collision: {'on' if SELF_COLLISION else 'off'} (asset {asset_settings['enabled_self_collisions']}, "
        f"stage {settings['enabled_self_collisions']}), filtered pairs {len(settings['filtered_pairs'])} "
        f"(asset {len(asset_settings['filtered_pairs'])}), parent/child pairs with colliders "
        f"{len(settings['parent_child_pairs_with_colliders'])}, joints outside the articulation "
        f"{len(settings['joints_excluded_from_articulation'])}, contact reports on {contact_bodies} bodies")

    gripper = CFG["gripper"]
    master = gripper.get("sim_joint", "idx31_gripper_l_inner_joint1")
    followers = mimic_followers(urdf, master) if os.path.isfile(urdf) else {}
    init = dict(SCENE.get("initial_joints", {}) or {})
    g_kp = float(ISAAC.get("gripper_stiffness", 50.0))
    g_kd = float(ISAAC.get("gripper_damping", 2.0))
    g_max = float(ISAAC.get("gripper_max_force", 3.0))
    open_pos = float(gripper.get("sim_scale", 1.0)) * float(gripper["open_position"]) + float(gripper.get("sim_offset", 0.0))
    init[master] = open_pos
    right_master = "idx71_gripper_r_inner_joint1"
    right_followers = mimic_followers(urdf, right_master) if os.path.isfile(urdf) else {}
    right_pos = init.setdefault(right_master, 0.0)
    for name, (mult, off) in right_followers.items():
        init[name] = mult * right_pos + off
    software_mimic, right_software, physx_mimic = [], [], []
    # Hold the arm until the application sends gains; keep the right gripper at safe finger gains.
    for name, prim in joints.items():
        if name == master:
            set_drive(prim, g_kp, g_kd, max_force=g_max, target_si=open_pos)
        elif name in followers:
            mult, off = followers[name]
            init[name] = mult * open_pos + off
            if has_physx_mimic(prim):
                physx_mimic.append(name)
                continue
            set_drive(prim, g_kp, g_kd, max_force=g_max, target_si=init[name])
            software_mimic.append(name)
        elif name == right_master:
            set_drive(prim, g_kp, g_kd, max_force=g_max, target_si=right_pos)
        elif name in right_followers:
            if has_physx_mimic(prim):
                physx_mimic.append(name)
                continue
            set_drive(prim, g_kp, g_kd, max_force=g_max, target_si=init[name])
            right_software.append(name)
        else:  # left arm (until the app connects), waist, head, and right arm
            set_drive(prim, 2.0e4, 2.0e2, max_force=1.0e6, target_si=init.get(name, 0.0))
    if software_mimic or right_software:
        log(f"gripper followers driven in software: {software_mimic + right_software}")

    # Cameras on the head and on the left flange.
    links = find_prims_by_name(stage, ROBOT_ROOT, {CFG["cameras"]["head"]["parent_frame"],
                                                   CFG["cameras"]["hand_left"]["parent_frame"]})
    cameras = []
    for name in ("head", "hand_left"):
        cam_cfg = CFG["cameras"][name]
        parent = links.get(cam_cfg["parent_frame"])
        if parent is None:
            log(f"link {cam_cfg['parent_frame']} not found, camera {name} skipped")
            continue
        path, w, h = add_camera(stage, parent, f"g2_{name}_camera", cam_cfg)
        cameras.append((name, path, w, h))

    overview = UsdGeom.Camera.Define(stage, "/World/OverviewCamera")
    overview.CreateClippingRangeAttr(Gf.Vec2f(0.01, 20.0))
    overview.CreateFocalLengthAttr(18.0)
    overview.CreateHorizontalApertureAttr(20.955)
    overview.CreateVerticalApertureAttr(20.955 * 540 / 960)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(-2.2, 2.5, 1.05), Gf.Vec3d(0.35, 0.0, 0.82),
                                 Gf.Vec3d(0.0, 0.0, 1.0)).GetInverse()
    set_local_pose(overview.GetPrim(), view.ExtractTranslation(), view.ExtractRotationQuat())
    cameras.append(("overview", overview.GetPath().pathString, 960, 540))
    if ARGS.livestream:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=np.array([-2.2, 2.5, 1.05]), target=np.array([0.35, 0.0, 0.82]))

    if ARGS.check:
        # The checks are about the robot itself; their arm motions would sweep through the toaster.
        log("check: the table, toaster and bun are not built (robot and ground only)")
    else:
        build_table(stage)
        build_toaster(stage)
        build_bun(stage)
    build_graph(art_root, cameras)

    # Contacts of the robot links: the PhysX contact report of the previous step, read at every
    # physics step (polling; the event subscription does not fire in every app setup).
    state = {"gains": None, "step": 0, "monitor": None, "stage_time": 0.0}
    contacts = sct.ContactLog(ROBOT_ROOT)
    physx_sim = None
    if CONTACT_LOG:
        from omni.physx import get_physx_simulation_interface
        physx_sim = get_physx_simulation_interface()

    def on_contact_report(headers, data):
        t = state["step"] / PHYSICS_HZ
        for h in headers:
            a0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            a1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            points = []
            for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                d = data[i]
                points.append((float(getattr(d, "separation", 0.0)), vector_norm(d.impulse)))
            new = contacts.add(t, a0, a1, points)
            if state["monitor"] is not None:
                state["monitor"].on_contact(state["stage_time"], a0, a1, points)
            if new is not None and new["kind"] == "self":
                log(f"self contact at t={t:.3f} s: {sct.ContactLog.describe(new)}")

    report = {
        "launcher": "sim/isaac/run_g2_toaster_scene.py",
        "self_collision": SELF_COLLISION,
        "physics_hz": PHYSICS_HZ,
        "robot_usd": robot_usd,
        "usd_cache": USD_CACHE,
        "import_settings": import_settings,
        "filtered_pairs_file": ARGS.filtered_pairs if SELF_COLLISION else None,
        "filtered_pairs_applied": filtered,
        "hull_vertex_limit": ARGS.hull_vertex_limit,
        "asset_settings": asset_settings,
        "stage_settings": settings,
        "physx_mimic_joints": physx_mimic,
        "software_mimic_joints": software_mimic + right_software,
        "contacts": None,
    }
    report_path = ARGS.report
    if ARGS.check and not report_path:
        import time as _time
        report_dir = os.environ.get("G2_REPORT_DIR") or os.path.join(REPO, "build", "self_collision_check")
        report_path = os.path.join(report_dir, _time.strftime("%Y%m%d-%H%M%S")
                                   + f"-{ARGS.check}-{'on' if SELF_COLLISION else 'off'}.json")

    # Physics start.
    robot = SingleArticulation(prim_path=art_root, name="g2")
    code = 0
    try:
        world.reset()
        robot.initialize()
        dof_names = list(robot.dof_names)
        index = {n: i for i, n in enumerate(dof_names)}
        if os.path.isfile(urdf):
            limits = {
                joint.get("name"): float(joint.find("limit").get("velocity"))
                for joint in ET.parse(urdf).getroot().findall("joint")
                if joint.find("limit") is not None and joint.find("limit").get("velocity") is not None
            }
            limited = [name for name in dof_names if name in limits]
            robot._articulation_view.set_max_joint_velocities(  # noqa: SLF001
                np.array([[limits[name] for name in limited]]),
                joint_indices=np.array([index[name] for name in limited]))
        q0 = np.zeros(len(dof_names))
        for name, value in init.items():
            if name in index:
                q0[index[name]] = value
        robot.set_joint_positions(q0)
        robot.set_joint_velocities(np.zeros(len(dof_names)))
        robot.apply_action(ArticulationAction(joint_positions=q0))

        def check_finite(where):
            positions = robot.get_joint_positions()
            velocities = robot.get_joint_velocities()
            invalid = [name for i, name in enumerate(dof_names)
                       if not np.isfinite(positions[i]) or not np.isfinite(velocities[i])]
            if invalid:
                log(f"non-finite articulation state ({where}): {invalid}")
                raise RuntimeError("articulation state became non-finite")

        def count_step(_dt):
            if physx_sim is not None:
                report_data = physx_sim.get_contact_report()
                on_contact_report(report_data[0], report_data[1])
            state["step"] += 1

        world.add_physics_callback("g2_step_counter", count_step)
        for _ in range(1000):
            world.step(render=False)
        check_finite("after settling")
        software_mimic = [f for f in software_mimic if f in index]
        right_software = [f for f in right_software if f in index]
        arm_idx = np.array([index[n] for n in LEFT_ARM])
        log(f"{len(dof_names)} DOF, physics {PHYSICS_HZ:.0f} Hz, rendering {RENDER_HZ:.0f} Hz")
        settle_contacts = contacts.touching("self")
        for rec in settle_contacts:
            log(f"self contact while settling at the initial pose: {sct.ContactLog.describe(rec)}")
        report["settle_self_contacts"] = [f"{r['a']} - {r['b']}" for r in settle_contacts]

        if ARGS.check:
            init_targets = {n: float(init.get(n, 0.0)) for n in LEFT_ARM + [master, right_master]}
            stages = run_checks(world, robot, index, master, followers, software_mimic, right_master, right_followers,
                                right_software, open_pos, init_targets, state)
            report["checks"] = stages
            ok = bool(stages) and all(st["ok"] for st in stages) and not settle_contacts
            report["checks_ok"] = ok
            log(f"check: {'all stages passed' if ok else 'FAILED'}"
                + (" (self contacts while settling)" if settle_contacts else ""))
            code = 0 if ok else 1
            return code

        def apply_gains(names, kps, kds):
            """SI gains (N m/rad, N m s/rad) for the named joints, through the physics tensor API."""
            pairs = [(index[n], kp_, kd_) for n, kp_, kd_ in zip(names, kps, kds) if n in index]
            if not pairs:
                return
            idx = np.array([p[0] for p in pairs])
            try:
                robot._articulation_view.set_gains(  # noqa: SLF001
                    kps=np.array([[p[1] for p in pairs]]), kds=np.array([[p[2] for p in pairs]]), joint_indices=idx)
            except Exception as exc:  # noqa: BLE001
                log(f"tensor gain update failed ({exc}); writing the USD drive attributes instead")
                for n, kp_, kd_ in zip(names, kps, kds):
                    if n in joints:
                        set_drive(joints[n], kp_, kd_)

        def on_physics_step(_dt):
            names = read_output("SubscribeCommand", "jointNames")
            if names:
                pos = read_output("SubscribeCommand", "positionCommand")
                eff = read_output("SubscribeCommand", "effortCommand")
                idx, targets = [], []
                for k, n in enumerate(names):
                    n = str(n)
                    if n in index and k < len(pos):
                        idx.append(index[n])
                        targets.append(pos[k])
                        if n == master:
                            for f in software_mimic:
                                mult, off = followers[f]
                                idx.append(index[f])
                                targets.append(mult * pos[k] + off)
                if idx:
                    robot.apply_action(ArticulationAction(joint_positions=np.array(targets),
                                                          joint_indices=np.array(idx)))
                efforts = np.zeros(len(LEFT_ARM))
                for k, n in enumerate(names):
                    if str(n) in LEFT_ARM and k < len(eff):
                        efforts[LEFT_ARM.index(str(n))] = eff[k]
                # Gravity feed-forward, re-applied at every physics step.
                robot.apply_action(ArticulationAction(joint_efforts=efforts, joint_indices=arm_idx))
            gains = read_output("SubscribeGains", "jointNames")
            if gains:
                kps = read_output("SubscribeGains", "positionCommand")
                kds = read_output("SubscribeGains", "velocityCommand")
                key = (tuple(str(n) for n in gains), tuple(kps), tuple(kds))
                if key != state["gains"] and len(kps) == len(gains) and len(kds) == len(gains):
                    state["gains"] = key
                    apply_gains([str(n) for n in gains], kps, kds)
                    log(f"drive gains updated: kp={np.round(kps, 1).tolist()} kd={np.round(kds, 2).tolist()}")

        world.add_physics_callback("g2_drive", on_physics_step)
        log("ready: start g2_bread_to_toaster_isaac (see docs/isaac_sim.md)")
        while simulation_app.is_running():
            world.step(render=True)
            check_finite("running")
        return 0
    except KeyboardInterrupt:
        log("interrupted")
        return code
    finally:
        if CONTACT_LOG:
            touching = contacts.touching("self")
            log(f"self contacts: {len(touching)} pairs" + "".join(f"\n  {sct.ContactLog.describe(r)}" for r in touching))
            report["contacts"] = contacts.summary()
        if report_path:
            write_report(report_path, report)


if __name__ == "__main__":
    EXIT_CODE = 1
    try:
        EXIT_CODE = main()
    finally:
        simulation_app.close()
    sys.exit(EXIT_CODE)
