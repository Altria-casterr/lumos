"""Translate Ability task inputs into MOS 2 goals. Pure conversion, no actuation."""
from math import isfinite, sqrt

SIDES = ("left", "right")
ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
       "wrist_yaw", "wrist_roll", "wrist_pitch")
TASKS = {
    "control_single_arm_joint": ("joint", False),
    "control_both_arms_joint": ("joint", True),
    "control_single_arm": ("cartesian", False),
    "control_both_arm": ("cartesian", True),
    "HandleSingleGripper": ("gripper", False),
    "HandleBothGripper": ("gripper", True),
}


def number(v):
    if isinstance(v, bool) or not isinstance(v, (float, int)) or not isfinite(v):
        raise ValueError(f"Expected finite number, got {v!r}")
    return float(v)


def arm_names(side):
    return [f"{side}_{joint}_joint" for joint in ARM]


def opening(data, side, calibration):
    if side not in SIDES or len(data["names"]) != len(data["positions"]):
        raise ValueError("Invalid joint state")
    name = side + "_gripper_joint"
    if data["names"].count(name) != 1:
        raise ValueError(f"Missing or duplicate {name}")
    pos = number(data["positions"][data["names"].index(name)])
    start, end = map(number, calibration[side])
    if start == end:
        raise ValueError("Invalid gripper calibration")
    ratio = (pos-start)/(end-start)
    if not -0.03 <= ratio <= 1.03:
        raise ValueError(f"{name}={pos} rad outside calibrated range")
    return pos, 100 * (1 - min(1, max(0, ratio)))


def pose(position, orientation):
    xyz = list(map(number, position))
    q = list(map(number, orientation))
    norm = sqrt(sum(x*x for x in q))
    if len(xyz) != 3 or len(q) != 4 or abs(norm-1) > 0.01:
        raise ValueError("Expected xyz in metres and a unit xyzw quaternion")
    return {"position": xyz, "orientation": [x/norm for x in q]}


def joint_goal(data, side, prefix):
    key = prefix + "positions"
    if not prefix and data.get("semantic_flag") is True and "position_m" in data:
        if key in data:
            raise ValueError("Conflicting joint targets")
        key = "position_m"
    values = data.get(key)
    if not isinstance(values, (tuple, list)) or len(values) != 7:
        raise ValueError(f"{key} requires 7 angles in radians")
    names = data.get(prefix + "joint_names")
    raw = list(map(number, values))
    if names is None and data.get("semantic_flag") is True:
        return raw
    if not isinstance(names, (tuple, list)) or len(names) != 7 or set(names) != set(arm_names(side)):
        raise ValueError(f"Supply all 7 MOS names for {side} or use semantic_flag")
    return [raw[names.index(name)] for name in arm_names(side)]


def tcp_goal(data, prefix):
    if data.get(prefix+"frame_id", data.get("frame_id")) not in ("body_link", "real_robot/body_link"):
        raise ValueError("MOS TCP targets require explicit body_link coordinates")
    p = data.get(prefix+"target_pose")
    if not prefix and p is None:
        p = data.get("_target_pose")
    if not isinstance(p, dict):
        raise ValueError("Missing target_pose")
    return pose([p.get("target_"+c) for c in "xyz"], [p.get(c) for c in "xyzw"])


def build_plan(task, data, config, current):
    kind, both = TASKS[task]
    selector = {"joint":"arm_side", "cartesian":"axis", "gripper":"hand"}[kind]
    side = data.get(selector, "both" if both else "left")
    if (not both and side not in SIDES) or (both and side != "both"):
        raise ValueError("Invalid side selection")
    selected = SIDES if both else (side,)
    plan = {"kind":kind, "selected":list(selected)}
    for key, v in data.items():
        if key.endswith(("effort","efforts","velocities","speed")) and v not in ([], None):
            raise ValueError(f"MOS cannot honor per-axis parameter {key}")
    if kind == "gripper":
        plan["close_ratio"] = {}
        for hand in selected:
            pos = number(data.get((hand+"_" if both else "")+"position"))
            if not 0 <= pos <= 100:
                raise ValueError("Expected opening percentage in [0,100]")
            plan["close_ratio"][hand] = 1.0 - pos/100
        return plan
    # Preserve the caller's multiplier. MOS decides whether to accept the goal.
    plan["speed_rate"] = number(data["speed_rate"] if "speed_rate" in data else config["speed_rate"])
    if kind == "joint":
        angles = []
        for arm in SIDES:
            if arm in selected:
                angles.extend(joint_goal(data, arm, arm+"_" if both else ""))
            else:
                angles.extend(map(number, current[arm]))
        if len(angles) != 14:
            raise ValueError("Incomplete MOS joint vector")
        plan["positions_rad"] = angles
    else:
        plan["frame_id"] = "body_link"
        plan["targets"] = {}
        for arm in SIDES:
            if arm in selected:
                target = tcp_goal(data, arm+"_" if both else "")
            else:
                target = pose(current[arm]["position"], current[arm]["orientation"])
            plan["targets"][arm] = target
    return plan


def check_commissioning_joints(plan, config):
    """The original left/right commissioning scripts use a fixed P20 profile."""
    lo, hi = config["joint_min_rad"], config["joint_max_rad"]
    if len(lo) != 14 or len(hi) != 14:
        raise ValueError("Incomplete MOS joint limits")
    for i, q in enumerate(plan["positions_rad"]):
        if not number(lo[i]) <= q <= number(hi[i]):
            raise ValueError(f"MOS joint {i+1} out of range: {q}")


def mirror_body_pose(left):
    """Mirror a body_link TCP pose from get_ee_pose('left'). Returns Ability target_pose."""
    value = pose([left["position"][c] for c in "xyz"],
                 [left["orientation"][c] for c in "xyzw"])
    px, py, pz = value["position"]
    x, y, z, w = value["orientation"]
    # S R S with S = diag(1, -1, 1). Both source and destination are right handed.
    return dict(target_x=px, target_y=-py, target_z=pz, x=-x, y=y, z=-z, w=w)
