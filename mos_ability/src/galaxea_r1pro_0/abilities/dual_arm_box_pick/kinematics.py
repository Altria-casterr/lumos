"""P20 offline checks only. No SDK transport, mode changes or commands."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
import yaml
from .geometry import SIDES

ROOT = Path(__file__).parent / "p20"

# Standard dual-arm start posture captured on mos2-example (shoulder pulled back, elbow bent).
DEFAULT_START_JOINTS = {
    "left": (0.70, 0.0, 0.0, -1.90, 0.0, 0.0, 0.0),
    "right": (0.70, 0.0, 0.0, -1.90, 0.0, 0.0, 0.0),
}

# Nominal symmetric wrist_pitch_link -> end_link offset from factory mos_p20.urdf.
# Calibrated p20.urdf shifts right_end_joint by +25.7 mm in local +Y (which maps to
# +Z in body_link under grasp orientation); compensating restores symmetric grippers.
NOMINAL_END_LOCAL_M = (0.23282, 0.0, 0.0)

# Option B all-Cartesian Y -> Z -> X+Z approach ceiling in body_link:
# keeps x=x_start vertical lift well above lower-layer boxes while staying clear of elbow limits.
APPROACH_Z_CEILING_M = -0.34
DEFAULT_SIDE_CLEARANCE_M = 0.70
DEFAULT_MIN_HAND_SEPARATION_M = 0.40
ARM_SPHERE_GROUPS = ("left_hand", "right_hand", "left_forearm", "right_forearm")


def slerp_rotation(ra, rb, frac):
    return ra @ Rot.from_rotvec(Rot.from_matrix(ra.T @ rb).as_rotvec() * frac).as_matrix()


def joint(j):
    o = j.find("origin")
    m = np.eye(4)
    m[:3, :3] = Rot.from_euler("xyz", np.fromstring(o.get("rpy"), sep=" ")).as_matrix()
    m[:3, 3] = np.fromstring(o.get("xyz"), sep=" ")
    return (j.get("name"), j.find("child").get("link"), m,
            np.fromstring(j.find("axis").get("xyz"), sep=" "))


def fk(chain, q):
    t = np.eye(4)
    frames = {}
    for (_, link, origin, axis), angle in zip(chain, q):
        t = t @ origin
        t[:3, :3] = t[:3, :3] @ Rot.from_rotvec(axis * angle).as_matrix()
        frames[link] = t
    return frames


def orientation(side):
    # Apply -90 degrees about body_link Y to the old orientation only.
    # TCP +X faces forward, local +Z outwards. Left/right roll is -/+90 degrees.
    if side not in SIDES:
        raise ValueError("Invalid arm")
    s = 1 if side == "left" else -1
    return np.array([[1., 0., 0.], [0., 0., s], [0., -s, 0.]])


def errors(t, p, r):
    return (float(np.linalg.norm(t[:3, 3] - p)),
            float(Rot.from_matrix(t[:3, :3].T @ r).magnitude()))


class P20:
    def __init__(self):
        self.cfg = yaml.safe_load((ROOT/"mos_p20.yaml").read_text())
        self.collision = yaml.safe_load((ROOT/"mos_p20_collision.yaml").read_text())
        self.ground = self.collision["planes"]["ground"]["offset"]
        xml = ET.parse(ROOT/"p20.urdf")
        joints = {j.get("name"): j for j in xml.findall("joint")}
        _, _, self.mount, self.lift_axis = joint(joints["body_joint"])
        self.head = [joint(joints[k+"_joint"]) for k in ("head_yaw", "head_pitch")]
        self.chains = {}
        self.bounds = {}
        for i, side in enumerate(SIDES):
            names = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
                     "wrist_yaw", "wrist_roll", "wrist_pitch", "end")
            self.chains[side] = [joint(joints[side+"_"+n+"_joint"]) for n in names]
            self.bounds[side] = np.array([self.cfg["joint_limit"][k][7*i:7*i+7]
                                          for k in ("min_position", "max_position")])

    def base_z(self, height):
        return float(self.mount[2,3] + self.lift_axis[2]*height)

    def end_link_offset(self, side, target_rotation=None):
        """Body-frame offset from nominal symmetric gripper point to calibrated *_end_link."""
        if side not in SIDES:
            raise ValueError("Invalid arm")
        end_origin = self.chains[side][-1][2]
        if not np.allclose(end_origin[:3, :3], np.eye(3), atol=1e-6):
            raise ValueError(f"Expected unrotated {side}_end_joint in p20.urdf")
        delta_local = end_origin[:3, 3] - np.asarray(NOMINAL_END_LOCAL_M, dtype=float)
        r = orientation(side) if target_rotation is None else np.asarray(target_rotation, dtype=float)
        return r @ delta_local

    def compensate_points(self, points):
        """Shift pre/lower/grasp/lift from symmetric gripper targets to calibrated *_end_link targets."""
        compensated = {}
        cal_local = {}
        body_offset = {}
        for side in SIDES:
            offset = self.end_link_offset(side)
            cal_local[side] = self.chains[side][-1][2][:3, 3].tolist()
            body_offset[side] = offset.tolist()
            compensated[side] = {}
            for key, value in points[side].items():
                if key == "rim":
                    compensated[side][key] = list(value)
                else:
                    compensated[side][key] = (np.asarray(value, dtype=float) + offset).tolist()
        meta = dict(
            enabled=True,
            frame="body_link",
            nominal_end_local_m=list(NOMINAL_END_LOCAL_M),
            calibrated_end_local_m=cal_local,
            body_offset_m=body_offset,
        )
        return compensated, meta

    def reference(self, feedback, base):
        if feedback["tcp_frame"] != "body_link":
            raise ValueError("Unexpected arm frame")
        joints = feedback["joints"]
        q = dict(zip(joints["names"], joints["positions_rad"], strict=True))
        torso = feedback["torso"]
        self.fixed = fk(self.head, [torso["yaw_rad"], torso["pitch_rad"]])
        self.fixed.update(body_link=np.eye(4), base_link=np.array(base["matrix"]))
        self.start = {}
        self.start_tcp = {}
        result = {}
        for side, chain in self.chains.items():
            self.start[side] = np.array([q[j[0]] for j in chain[:-1]])
            t = fk(chain, [*self.start[side], 0])[side+"_end_link"]
            self.start_tcp[side] = (t[:3, 3].copy(), t[:3, :3].copy())
            tcp = feedback["tcp"][side]
            dp, dr = errors(t, tcp["position"], Rot.from_quat(tcp["orientation"]).as_matrix())
            result[side] = dict(position_error_m=dp, rotation_error_rad=dr)
            if not np.isfinite([dp, dr]).all() or dp > .005 or dr > .02:
                raise ValueError(f"{side} calibrated FK disagrees with live TCP: {result[side]}")
        return result

    def solve(self, side, p, seed, retry, *, target_rotation=None):
        chain = self.chains[side]
        lo, hi = self.bounds[side]
        margin = np.asarray(self.cfg["joint_limit"]["soft_position_margin"]).reshape(2,7)[SIDES.index(side)]
        limits = (lo+margin, hi-margin)
        r = orientation(side) if target_rotation is None else target_rotation
        def cost(q):
            t = fk(chain, [*q, 0])[side+"_end_link"]
            # Small regularizer selects a nearby solution for the redundant axis.
            return np.r_[t[:3, 3]-p, .23*(t[:3, :3]-r).ravel(), .001*(q-seed)]
        sign = 1 if side == "left" else -1
        if retry:
            # Prefer the natural low-twist branch close to DEFAULT_START_JOINTS so
            # both hands stay wide apart without sweeping across the midline.
            seed = np.array([-0.3, 0.3*sign, 0.15*sign, -1.75, 0.2*sign, -0.1, 0.55*sign])
        seeds = [seed]
        if retry:
            seeds.extend([[-.85, .4*sign, -.35*sign, -1.25, 0, 0, 1.35*sign],
                          [-1.5, 1.2*sign, -2.2*sign, -2., 1.9*sign, .95*sign, -.7*sign],
                          [-1.3, .65*sign, -1.1*sign, -1., 1.4*sign, -.5*sign, sign],
                          [-1., .6*sign, 1.1*sign, -1.2, -1.4*sign, .3*sign, sign]])
        best = None
        for init in seeds:
            z = least_squares(cost, np.clip(init, *limits), bounds=limits, max_nfev=75)
            if best is None or z.cost < best.cost:
                best = z
            if np.linalg.norm(z.fun[:12]) < .0005:
                break
        q = best.x
        frames = fk(chain, [*q, 0])
        dp, dr = errors(frames[side+"_end_link"], p, r)
        reach = np.linalg.norm(frames[side+"_wrist_pitch_link"][:3, 3] -
                               frames[side+"_shoulder_roll_link"][:3, 3])
        limit = self.cfg["cartesian_limit"]["safe_wrist_reach_radius"][SIDES.index(side)]
        return frames, q, dict(found=bool(dp <= .002 and dr <= .01 and reach <= limit),
            position_error_m=dp, rotation_error_rad=dr, wrist_radius_m=float(reach),
            joint_margin_rad=float(np.min(np.minimum(q-lo, hi-q))))

    def clearance(self, frames):
        groups = {}
        for name, spheres in self.collision["spheres"].items():
            groups[name] = [(frames[s["frame"]][:3] @ np.r_[s["offset"], 1],
                             s["radius"], s["desc"]) for s in spheres]
        checks = []
        for pair in self.cfg["collision"]["pairs"] + [dict(a="left_hand", b="right_hand")]:
            for p, radius, label in groups[pair["a"]]:
                if pair["b"] == "ground":
                    checks.append((p[2]-frames["base_link"][2,3]-self.ground-radius, label, "ground"))
                else:
                    for b, rb, other in groups[pair["b"]]:
                        checks.append((np.linalg.norm(p-b)-radius-rb, label, other))
        gap, a, b = min(checks)
        return dict(gap_m=float(gap), pair=[a,b],
                    within_margin=bool(gap < self.cfg["collision"]["safety_margin"]))

    def env_clearance(self, frames, *, lower_box=None, side_clearance_m=None, min_hand_separation_m=None):
        """Check arm/gripper spheres against lateral corridor |Y|, lower-layer box zone, and inter-hand separation."""
        max_abs_y, max_y_sphere = 0.0, None
        min_box_gap, min_box_sphere = float("inf"), None
        for group in ARM_SPHERE_GROUPS:
            for sp in self.collision["spheres"][group]:
                pt = frames[sp["frame"]][:3] @ np.r_[sp["offset"], 1]
                r = sp["radius"]
                abs_y = float(abs(pt[1]) + r)
                if abs_y > max_abs_y:
                    max_abs_y, max_y_sphere = abs_y, sp["desc"]
                if lower_box is not None:
                    dx = max(0.0, lower_box["x_min_m"] - float(pt[0]))
                    dz = max(0.0, float(pt[2]) - lower_box["z_max_m"])
                    gap = float(np.hypot(dx, dz) - r)
                    if gap < min_box_gap:
                        min_box_gap, min_box_sphere = gap, sp["desc"]
        l_pts = [frames[sp["frame"]][:3] @ np.r_[sp["offset"], 1]
                 for sp in self.collision["spheres"]["left_hand"]]
        r_pts = [frames[sp["frame"]][:3] @ np.r_[sp["offset"], 1]
                 for sp in self.collision["spheres"]["right_hand"]]
        if "left_end_link" in frames:
            l_pts.append(frames["left_end_link"][:3, 3])
        if "right_end_link" in frames:
            r_pts.append(frames["right_end_link"][:3, 3])
        hand_sep = min(float(np.linalg.norm(a - b)) for a in l_pts for b in r_pts)
        out = dict(max_abs_y_m=max_abs_y, max_abs_y_sphere=max_y_sphere, hand_separation_m=hand_sep)
        if min_hand_separation_m is not None:
            out["min_hand_separation_m"] = float(min_hand_separation_m)
            out["hand_separation_within_margin"] = bool(hand_sep < min_hand_separation_m)
        if side_clearance_m is not None:
            out["side_clearance_m"] = float(side_clearance_m)
            out["side_margin_m"] = float(side_clearance_m - max_abs_y)
            out["side_exceeded"] = bool(max_abs_y > side_clearance_m)
        if lower_box is not None:
            out["lower_box_gap_m"] = min_box_gap
            out["lower_box_sphere"] = min_box_sphere
            out["lower_box_within_margin"] = bool(min_box_gap < lower_box["margin_m"])
        return out

    def _soft_limits(self, side):
        lo, hi = self.bounds[side]
        margin = np.asarray(self.cfg["joint_limit"]["soft_position_margin"]).reshape(2, 7)[SIDES.index(side)]
        return lo + margin, hi - margin

    def evaluate_approach(self, points, *, lower_box=None, side_clearance_m=DEFAULT_SIDE_CLEARANCE_M,
                          min_hand_separation_m=DEFAULT_MIN_HAND_SEPARATION_M,
                          z_ceiling_m=APPROACH_Z_CEILING_M, z_offsets=None, steps=10):
        """Generate Option-B all-Cartesian Y -> Z -> X+Z approach to pre with fixed grasp orientation."""
        if not hasattr(self, "start") or not hasattr(self, "start_tcp"):
            raise RuntimeError("Call reference() before evaluate_approach()")
        p_start = {s: self.start_tcp[s][0].copy() for s in SIDES}
        r_start = {s: self.start_tcp[s][1].copy() for s in SIDES}
        r_grasp = {s: orientation(s) for s in SIDES}
        q_grasp = {s: Rot.from_matrix(r_grasp[s]).as_quat(canonical=True).tolist() for s in SIDES}
        p_pre = {s: np.asarray(points[s]["pre"], dtype=float) for s in SIDES}
        dz = {s: float((z_offsets or {}).get(s, 0.0)) for s in SIDES}

        p_y = {s: np.array([p_start[s][0], p_pre[s][1], p_start[s][2]]) for s in SIDES}
        p_z = {s: np.array([p_start[s][0], p_pre[s][1], max(p_start[s][2], min(p_pre[s][2], z_ceiling_m + dz[s]))])
               for s in SIDES}

        stages = (
            ("approach_y", p_start, r_start, p_y, r_grasp),
            ("approach_z", p_y, r_grasp, p_z, r_grasp),
            ("pre", p_z, r_grasp, p_pre, r_grasp),
        )

        seeds = {s: np.asarray(self.start[s], dtype=float).copy() for s in SIDES}
        waypoints = []
        samples = []
        min_self_gap = float("inf")
        min_lower_gap = float("inf") if lower_box is not None else None
        min_hand_sep = float("inf")
        max_abs_y = 0.0
        max_step = 0.0
        status = "approach_passed"

        for stage_name, pa, ra, pb, rb in stages:
            seg_name = f"start->{stage_name}" if stage_name == "approach_y" else (
                "approach_y->approach_z" if stage_name == "approach_z" else "approach_z->pre")
            for i in range(1, steps + 1):
                frac = i / steps
                frames = dict(self.fixed)
                row = dict(segment=seg_name, stage=stage_name, fraction=frac)
                for s in SIDES:
                    p = pa[s] * (1.0 - frac) + pb[s] * frac
                    r = rb[s] if ra[s] is rb[s] else slerp_rotation(ra[s], rb[s], frac)
                    f, q, metrics = self.solve(s, p, seeds[s], False, target_rotation=r)
                    step = float(np.max(abs(q - seeds[s])))
                    metrics["max_step_rad"] = step
                    max_step = max(max_step, step)
                    seeds[s] = q
                    frames.update(f)
                    row[s] = metrics
                cl = self.clearance(frames)
                env = self.env_clearance(
                    frames, lower_box=lower_box, side_clearance_m=side_clearance_m,
                    min_hand_separation_m=min_hand_separation_m)
                min_self_gap = min(min_self_gap, cl["gap_m"])
                min_hand_sep = min(min_hand_sep, env["hand_separation_m"])
                max_abs_y = max(max_abs_y, env["max_abs_y_m"])
                if lower_box is not None:
                    min_lower_gap = min(min_lower_gap, env["lower_box_gap_m"])
                row["clearance"] = cl
                row["env"] = env
                samples.append(row)
                if status == "approach_passed":
                    if not all(row[s]["found"] for s in SIDES):
                        status = "ik_not_found"
                    elif cl["within_margin"]:
                        status = "clearance_warning"
                    elif any(row[s]["max_step_rad"] > .15 for s in SIDES):
                        status = "discontinuous_ik"
                    elif env.get("hand_separation_within_margin"):
                        status = "hand_separation_warning"
                    elif env.get("lower_box_within_margin"):
                        status = "lower_box_collision_warning"
                    elif env.get("side_exceeded"):
                        status = "side_clearance_warning"
            waypoints.append(dict(
                name=stage_name,
                mode="cartesian_plan",
                frame_id="body_link",
                left=dict(position=pb["left"].tolist(), orientation_xyzw=q_grasp["left"]),
                right=dict(position=pb["right"].tolist(), orientation_xyzw=q_grasp["right"]),
                joints={s: seeds[s].tolist() for s in SIDES},
            ))

        summary = dict(
            status=status,
            mode="cartesian_plan",
            strategy="cartesian_yzx_option_b",
            frame_id="body_link",
            z_ceiling_m=float(z_ceiling_m),
            default_start_joints={s: list(DEFAULT_START_JOINTS[s]) for s in SIDES},
            waypoints=waypoints,
            end_joints={s: seeds[s].tolist() for s in SIDES},
            min_self_gap_m=min_self_gap,
            min_hand_separation_m=min_hand_sep,
            hand_separation_limit_m=None if min_hand_separation_m is None else float(min_hand_separation_m),
            max_abs_y_m=max_abs_y,
            side_clearance_m=None if side_clearance_m is None else float(side_clearance_m),
            max_step_rad=max_step,
            samples=samples,
        )
        if lower_box is not None:
            summary["min_lower_box_gap_m"] = min_lower_gap
            summary["lower_box_zone"] = dict(lower_box)
        return summary

    def evaluate(self, points, *, lower_box=None, side_clearance_m=None,
                 min_hand_separation_m=None, include_approach=False, z_offsets=None):
        approach = None
        if include_approach:
            sep_limit = DEFAULT_MIN_HAND_SEPARATION_M if min_hand_separation_m is None else min_hand_separation_m
            approach = self.evaluate_approach(
                points, lower_box=lower_box, side_clearance_m=side_clearance_m,
                min_hand_separation_m=sep_limit, z_offsets=z_offsets)
        if approach is not None and approach["status"] == "approach_passed":
            seeds = {s: np.asarray(approach["end_joints"][s], dtype=float) for s in SIDES}
            retry_pre = False
        else:
            seeds = self.start.copy()
            retry_pre = True
        samples = []
        pre_joints = None
        min_lower_gap = float("inf") if lower_box is not None else None
        min_hand_sep = float("inf")
        max_abs_y = 0.0
        for stage, start, count in (("pre", "pre", 1), ("lower", "pre", 10),
                                    ("grasp", "lower", 10), ("lift", "grasp", 10)):
            for i in range(1, count+1):
                row = dict(stage=stage, fraction=i/count)
                frames = dict(self.fixed)
                for side in SIDES:
                    a, b = (np.asarray(points[side][k]) for k in (start, stage))
                    f, q, metrics = self.solve(side, a + (b-a)*i/count, seeds[side],
                                               retry_pre if stage == "pre" else False)
                    frames.update(f)
                    if stage != "pre":
                        metrics["max_step_rad"] = float(np.max(abs(q-seeds[side])))
                    seeds[side] = q
                    row[side] = metrics
                if stage == "pre":
                    pre_joints = {s: seeds[s].tolist() for s in SIDES}
                samples.append(row)
                if not all(row[s]["found"] for s in SIDES):
                    out = dict(status="ik_not_found", samples=samples)
                    if approach is not None:
                        out["approach"] = approach
                    return out
                row["clearance"] = self.clearance(frames)
                if row["clearance"]["within_margin"]:
                    out = dict(status="clearance_warning", samples=samples)
                    if approach is not None:
                        out["approach"] = approach
                    return out
                if any(row[s].get("max_step_rad", 0) > .15 for s in SIDES):
                    out = dict(status="discontinuous_ik", samples=samples)
                    if approach is not None:
                        out["approach"] = approach
                    return out
                if lower_box is not None or side_clearance_m is not None or min_hand_separation_m is not None:
                    row["env"] = self.env_clearance(
                        frames, lower_box=lower_box, side_clearance_m=side_clearance_m,
                        min_hand_separation_m=min_hand_separation_m)
                    max_abs_y = max(max_abs_y, row["env"]["max_abs_y_m"])
                    min_hand_sep = min(min_hand_sep, row["env"]["hand_separation_m"])
                    if lower_box is not None:
                        min_lower_gap = min(min_lower_gap, row["env"]["lower_box_gap_m"])
                    if row["env"].get("hand_separation_within_margin"):
                        out = dict(status="hand_separation_warning", samples=samples, pre_joints=pre_joints)
                        if approach is not None:
                            out["approach"] = approach
                        return out
                    if row["env"].get("lower_box_within_margin"):
                        out = dict(status="lower_box_collision_warning", samples=samples, pre_joints=pre_joints)
                        if approach is not None:
                            out["approach"] = approach
                        return out
                    if row["env"].get("side_exceeded"):
                        out = dict(status="side_clearance_warning", samples=samples, pre_joints=pre_joints)
                        if approach is not None:
                            out["approach"] = approach
                        return out
        result = dict(status="sampled_ik_passed", samples=samples, pre_joints=pre_joints)
        if lower_box is not None or side_clearance_m is not None or min_hand_separation_m is not None:
            result["max_abs_y_m"] = max_abs_y
            result["min_hand_separation_m"] = min_hand_sep
            if lower_box is not None:
                result["min_lower_box_gap_m"] = min_lower_gap
        if approach is not None:
            result["approach"] = approach
            if approach["status"] != "approach_passed":
                result["status"] = "approach_" + approach["status"]
        return result
