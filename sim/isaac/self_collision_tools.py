# Copyright (c) 2026 mamoru1126
"""PhysX self-collision helpers of the Isaac Sim launcher (no Isaac Sim imports; unit-tested).

    load_filtered_pairs()   reviewed list of link pairs that PhysX must not collide
                            (sim/isaac/physx_filtered_pairs.yaml)
    load_checks()           settings of the staged checks (sim/isaac/self_collision_checks.yaml)
    ContactLog              PhysX contact reports aggregated per pair of bodies
    build_stages()          joint targets over time of the staged checks
    StageMonitor            statistics, stop conditions and verdict of one stage
"""

import math

ARM = [f"idx2{i}_arm_l_joint{i}" for i in range(1, 8)]


def _pair(a, b):
    return (a, b) if a <= b else (b, a)


def _finite(x):
    return x is not None and math.isfinite(x)


def _json_number(x, digits=6):
    return round(x, digits) if _finite(x) else None


def _load_yaml(path):
    import yaml  # PyYAML: Isaac Sim's Python or the system Python

    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


# --------------------------------------------------------------------------- input files
def load_filtered_pairs(path):
    """[{links: [a, b] (sorted), category, reason, evidence}] from the filter file; raises ValueError."""
    entries = _load_yaml(path).get("filtered_pairs")
    if not isinstance(entries, list) or not entries:
        raise ValueError(f"{path}: filtered_pairs is missing or empty")
    out, seen = [], set()
    for i, e in enumerate(entries):
        links = e.get("links") if isinstance(e, dict) else None
        if (not isinstance(links, list) or len(links) != 2 or not all(isinstance(n, str) and n for n in links)
                or links[0] == links[1]):
            raise ValueError(f"{path}: entry {i}: links must be two different link names")
        for key in ("category", "reason"):
            if not e.get(key):
                raise ValueError(f"{path}: entry {i} ({links[0]}, {links[1]}): {key} is missing")
        pair = _pair(*links)
        if pair in seen:
            raise ValueError(f"{path}: {pair[0]} / {pair[1]} is listed twice")
        seen.add(pair)
        out.append({"links": list(pair), "category": str(e["category"]), "reason": str(e["reason"]),
                    "evidence": str(e.get("evidence", ""))})
    return out


def load_checks(path):
    """Settings of the staged checks; raises ValueError."""
    cfg = _load_yaml(path)
    for key in ("static_time", "gripper_time", "move_speed", "hold", "max_tracking_error", "max_joint_speed",
                "max_penetration"):
        value = cfg.get(key)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{path}: {key} must be a positive number")
    poses = cfg.get("poses") or {}
    for key in ("separated", "probe"):
        q = poses.get(key)
        if not isinstance(q, list) or len(q) != len(ARM) or not all(isinstance(v, (int, float)) and math.isfinite(v)
                                                                     for v in q):
            raise ValueError(f"{path}: poses.{key} must be {len(ARM)} joint angles")
    expect = cfg.get("expect_probe_contact")
    if (not isinstance(expect, list) or len(expect) != 2
            or not all(isinstance(group, list) and group and all(isinstance(n, str) for n in group) for group in expect)):
        raise ValueError(f"{path}: expect_probe_contact must be two lists of link names")
    return cfg


# --------------------------------------------------------------------------- contacts
class ContactLog:
    """PhysX contact reports aggregated per pair of bodies.

    A pair is "self" when both bodies are under the robot prim and "environment" when only one is
    (the robot body comes first). PhysX also reports speculative contact points that are still apart
    (within the contact offset); a pair touches when a point has a separation <= 0 or a non-zero
    impulse.
    """

    def __init__(self, robot_root):
        self.root = robot_root.rstrip("/") + "/"
        self.pairs = {}

    def _robot(self, path):
        return path.startswith(self.root)

    def add(self, time, actor0, actor1, points):
        """points: (separation [m], impulse magnitude [N s]) per contact point.
        Returns the pair's record when this report makes it touch for the first time, else None."""
        in0, in1 = self._robot(actor0), self._robot(actor1)
        if not (in0 or in1):
            return None
        if in0 and in1:
            kind = "self"
            a, b = _pair(actor0.rsplit("/", 1)[-1], actor1.rsplit("/", 1)[-1])
        else:
            kind = "environment"
            robot, other = (actor0, actor1) if in0 else (actor1, actor0)
            a, b = robot.rsplit("/", 1)[-1], other
        rec = self.pairs.get((kind, a, b))
        if rec is None:
            rec = {"kind": kind, "a": a, "b": b, "first_report": time, "last_report": time, "first_touch": None,
                   "reports": 0, "points": 0, "min_separation": math.inf, "max_impulse": 0.0}
            self.pairs[(kind, a, b)] = rec
        rec["last_report"] = time
        rec["reports"] += 1
        touching = False
        for separation, impulse in points:
            rec["points"] += 1
            if not _finite(separation) or not _finite(impulse):
                rec["min_separation"] = -math.inf  # treated as a deep penetration
                touching = True
                continue
            rec["min_separation"] = min(rec["min_separation"], separation)
            rec["max_impulse"] = max(rec["max_impulse"], impulse)
            touching = touching or separation <= 0.0 or impulse > 0.0
        if touching and rec["first_touch"] is None:
            rec["first_touch"] = time
            return rec
        return None

    def touching(self, kind="self"):
        return sorted((r for r in self.pairs.values() if r["kind"] == kind and r["first_touch"] is not None),
                      key=lambda r: (r["first_touch"], r["a"], r["b"]))

    @staticmethod
    def describe(rec):
        sep = rec["min_separation"]
        depth = "non-finite" if not _finite(sep) else f"{max(0.0, -sep) * 1000.0:.1f} mm"
        return f"{rec['a']} - {rec['b']} (penetration {depth}, impulse {rec['max_impulse']:.3g} N s)"

    def summary(self, kind=None):
        out = []
        for rec in sorted(self.pairs.values(), key=lambda r: (r["kind"], r["a"], r["b"])):
            if kind is not None and rec["kind"] != kind:
                continue
            out.append({
                "kind": rec["kind"], "a": rec["a"], "b": rec["b"], "touching": rec["first_touch"] is not None,
                "first_report_s": _json_number(rec["first_report"]), "first_touch_s": _json_number(rec["first_touch"]),
                "last_report_s": _json_number(rec["last_report"]), "reports": rec["reports"], "points": rec["points"],
                "min_separation_m": _json_number(rec["min_separation"]), "max_impulse_Ns": _json_number(rec["max_impulse"]),
            })
        return out


# --------------------------------------------------------------------------- staged checks
class Stage:
    """Joint targets over time: keyframes (time [s], {joint: target}) with cosine interpolation."""

    def __init__(self, name, description, keyframes, expect_contact=None):
        if len(keyframes) < 2 or any(t1 < t0 for (t0, _), (t1, _) in zip(keyframes, keyframes[1:])):
            raise ValueError(f"stage {name}: keyframes must be at least two, in time order")
        self.name = name
        self.description = description
        self.keyframes = keyframes
        self.expect_contact = expect_contact  # None: no self contact allowed; [[...], [...]]: one required
        self.joints = sorted(set().union(*(set(q) for _, q in keyframes)))

    @property
    def duration(self):
        return self.keyframes[-1][0]

    def targets(self, t):
        frames = self.keyframes
        if t <= frames[0][0]:
            return dict(frames[0][1])
        for (t0, q0), (t1, q1) in zip(frames, frames[1:]):
            if t <= t1:
                s = 0.0 if t1 <= t0 else 0.5 - 0.5 * math.cos(math.pi * (t - t0) / (t1 - t0))
                return {n: q0[n] + s * (q1[n] - q0[n]) for n in q0}
        return dict(frames[-1][1])


def _move_time(q0, q1, speed):
    """Duration of a cosine move whose peak joint speed is `speed`."""
    delta = max((abs(q1[n] - q0[n]) for n in q0), default=0.0)
    return max(0.5, 0.5 * math.pi * delta / speed)


def _sequence(start, goals, speed, hold):
    frames = [(0.0, dict(start))]
    current = dict(start)
    for goal in goals:
        q = dict(current)
        q.update(goal)
        t = frames[-1][0] + _move_time(current, q, speed)
        frames.append((t, q))
        frames.append((t + hold, q))
        current = q
    return frames


def build_stages(checks, initial, left_gripper, right_gripper, gripper_open, gripper_closed):
    """Stages static, grippers, arm, probe. `initial`: initial targets of the arm joints and both gripper
    master joints (left_gripper, right_gripper)."""
    base = {n: float(initial[n]) for n in ARM + [left_gripper, right_gripper]}
    hold = float(checks["hold"])
    speed = float(checks["move_speed"])
    g_speed = abs(gripper_open - gripper_closed) * math.pi / 2.0 / float(checks["gripper_time"])
    poses = checks["poses"]
    separated = dict(zip(ARM, map(float, poses["separated"])))
    probe = dict(zip(ARM, map(float, poses["probe"])))
    home = {n: base[n] for n in ARM}
    grippers_home = {left_gripper: base[left_gripper], right_gripper: base[right_gripper]}
    return [
        Stage("static", "初期姿勢のまま保持 (自己接触なし、静止を期待)",
              [(0.0, base), (float(checks["static_time"]), base)]),
        Stage("grippers", "左右のグリッパーを全開 -> 全閉 -> 初期値 (自己接触なしを期待)",
              _sequence(base, [{left_gripper: gripper_open, right_gripper: gripper_open},
                               {left_gripper: gripper_closed, right_gripper: gripper_closed}, grippers_home],
                        g_speed, hold)),
        Stage("arm", "左腕を前腕と胴体が離れた姿勢へ動かして戻す (自己接触なしを期待)",
              _sequence(base, [separated, home], speed, hold)),
        Stage("probe", "左腕の前腕を腰へ少し押し込んで戻す (自己接触の検出と応答を期待)",
              _sequence(base, [probe, home], speed, hold),
              expect_contact=[list(g) for g in checks["expect_probe_contact"]]),
    ]


class StageMonitor:
    """Statistics, stop conditions and verdict of one stage."""

    def __init__(self, stage, checks, robot_root):
        self.stage = stage
        self.contacts = ContactLog(robot_root)
        self.max_joint_speed = float(checks["max_joint_speed"])
        self.max_penetration = float(checks["max_penetration"])
        self.max_tracking_error = float(checks["max_tracking_error"])
        self.steps = 0
        self.time = 0.0
        self.stopped = None
        self.nonfinite = []
        self.speed = {}
        self.effort = {}
        self.error = {}

    def on_contact(self, time, actor0, actor1, points):
        new = self.contacts.add(time, actor0, actor1, points)
        rec = self.contacts.pairs.get(("self",) + _pair(actor0.rsplit("/", 1)[-1], actor1.rsplit("/", 1)[-1]))
        if rec is not None and rec["kind"] == "self" and not rec["min_separation"] >= -self.max_penetration \
                and self.stopped is None:
            self.stopped = f"自己接触の貫通が {self.max_penetration * 1000:.0f} mm を超えた: {ContactLog.describe(rec)}"
        return new

    def record(self, time, names, positions, velocities, targets, efforts=None):
        self.steps += 1
        self.time = time
        for i, name in enumerate(names):
            p, v = float(positions[i]), float(velocities[i])
            if not (math.isfinite(p) and math.isfinite(v)):
                if name not in self.nonfinite:
                    self.nonfinite.append(name)
                continue
            self.speed[name] = max(self.speed.get(name, 0.0), abs(v))
            if abs(v) > self.max_joint_speed and self.stopped is None:
                self.stopped = f"{name} の速度 {abs(v):.1f} rad/s が上限 {self.max_joint_speed:.0f} rad/s を超えた"
            if efforts is not None and math.isfinite(float(efforts[i])):
                self.effort[name] = max(self.effort.get(name, 0.0), abs(float(efforts[i])))
            if name in targets:
                self.error[name] = abs(p - targets[name])
        if self.nonfinite and self.stopped is None:
            self.stopped = "関節の状態が非有限: " + ", ".join(self.nonfinite)

    def result(self):
        failures, notes = [], []
        touching = self.contacts.touching("self")
        if self.stopped:
            failures.append("途中停止: " + self.stopped)
        if self.steps == 0:
            failures.append("1 ステップも進んでいない")
        if self.stage.expect_contact is None:
            failures += ["想定外の自己接触: " + ContactLog.describe(r) for r in touching]
        else:
            group_a, group_b = (set(g) for g in self.stage.expect_contact)
            wanted = [r for r in touching if (r["a"] in group_a and r["b"] in group_b)
                      or (r["b"] in group_a and r["a"] in group_b)]
            if not wanted:
                failures.append("期待した自己接触 (" + "/".join(sorted(group_a)) + " と " + "/".join(sorted(group_b))
                                + ") が検出されなかった")
            notes += ["そのほかの自己接触: " + ContactLog.describe(r) for r in touching if r not in wanted]
        # The checks build only the robot and the ground: any touching environment contact is unexpected.
        failures += ["想定外の環境接触: " + ContactLog.describe(r) for r in self.contacts.touching("environment")]
        arm_error = max((self.error.get(n, math.inf) for n in ARM), default=math.inf)
        if not self.stopped and not arm_error <= self.max_tracking_error:
            failures.append(f"終了時の左腕の追従誤差 {arm_error:.4f} rad が {self.max_tracking_error} rad を超えた")
        fastest = sorted(self.speed.items(), key=lambda kv: -kv[1])[:3]
        strongest = sorted(self.effort.items(), key=lambda kv: -kv[1])[:3]
        return {
            "name": self.stage.name,
            "description": self.stage.description,
            "ok": not failures,
            "failures": failures,
            "notes": notes,
            "steps": self.steps,
            "sim_time_s": _json_number(self.time),
            "stopped": self.stopped,
            "nonfinite_joints": list(self.nonfinite),
            "final_arm_error_rad": _json_number(arm_error),
            "final_error_rad": {n: _json_number(e) for n, e in sorted(self.error.items())},
            "max_speed_rad_s": {n: _json_number(v, 4) for n, v in fastest},
            "max_effort": {n: _json_number(v, 3) for n, v in strongest},
            "self_contacts": self.contacts.summary("self"),
            "environment_contacts": self.contacts.summary("environment"),
        }
