"""P20 observations, previews and explicitly enabled arm and gripper control."""
from datetime import datetime, timezone
from math import isfinite
from uuid import uuid4

from ..transport.mos_client import MosClient
from ..utils.types import (CapabilityInfo, CommandFeedback, CommandResult, CommandStatus,
                           JointState, RobotState, SensorFrame)

from . import mos_geometry as geo
from . import mos_force
from .mos_commands import MosCommands
from ..transport.mos_servo import SERVO_TASKS, servo_request, servo_segments
from ..transport.mos_torso_action import LIFT_FIELDS, lift_request, lift_plan
from ..mos_navigation import RESOURCES as NAVIGATION, navigation_request
from .mos_targets import ARM, TASKS, build_plan, check_commissioning_joints, opening, pose

MODES = ("idle", "joint_servo", "cartesian_servo", "joint_plan", "cartesian_plan")


def ordered_joints(data, sides):
    names = data["names"]
    positions = data["positions"]
    if len(names) != len(set(names)) or len(names) != len(positions):
        raise ValueError("Invalid MOS JointState names or lengths")
    by_name = dict(zip(names, positions))
    keys = tuple(f"{side}_{joint}_joint" for side in sides for joint in ARM)
    if not all(k in by_name and isfinite(by_name[k]) for k in keys):
        raise ValueError("Incomplete or invalid MOS arm feedback")
    return JointState(keys, tuple(by_name[k] for k in keys))


def decode_image(sensor_id, encoding, msg):
    import base64
    import numpy as np
    fmt = msg["encoding"]
    if encoding == "rgb8" and fmt in ("rgb8", "bgr8"):
        dtype, channels = np.dtype("u1"), 3
    elif encoding == "32FC1" and fmt in ("16UC1", "32FC1"):
        dtype = np.dtype((">" if msg["big"] else "<") + ("u2" if fmt == "16UC1" else "f4"))
        channels = 1
    else:
        raise ValueError(f"Unexpected MOS encoding: {fmt} for {encoding}")
    h, w, step = msg["height"], msg["width"], msg["step"]
    raw = base64.b64decode(msg["pixels"], validate=True)
    if min(w, h) <= 0 or step < w * channels * dtype.itemsize or len(raw) != h * step:
        raise ValueError("Invalid image dimensions")
    image = np.ndarray((h,w,channels), dtype, raw,
                       strides=(step, channels*dtype.itemsize, dtype.itemsize))
    if channels == 3:
        # Existing Ability publisher expects OpenCV BGR for capture_rgb.
        data = (image[:,:,::-1] if fmt == "rgb8" else image).copy()
    else:
        # Keep original depth units. No implicit millimetre assumption.
        data = image[:,:,0].astype(dtype.newbyteorder("="), copy=True)
    return SensorFrame(sensor_id, msg["frame"], datetime.fromtimestamp(msg["stamp"], timezone.utc),
                       encoding if channels == 3 else fmt, data, msg.get("metadata", {}))


class MosBackend:
    atomic_arm_plans = True
    mos_grippers = True

    @staticmethod
    def arm_positions(raw):
        return ordered_joints(raw, ('left', 'right')).positions_rad

    def __init__(self, profile):
        self.profile = profile
        if profile.options.get("test_mode"):
            raise ValueError("MOS test_mode cannot open real SSH; use offline tests")
        if (profile.options.get("arm_planning") is True or profile.options.get("gripper_control") is True) and (
                profile.options.get("left_joint_steps") or profile.options.get("right_cartesian_steps")):
            raise ValueError("Do not combine commissioning steps with general planning")
        self.client = MosClient(profile.options)
        self.commands = MosCommands(self)

    def connect(self, ability_name=None):
        if self.commands.closed:
            raise RuntimeError("Reopen the SDK after closing a MOS connection")
        self.client.connect()

    def is_connected(self):
        return self.client.connected

    def close(self):
        self.commands.close()
        self.client.close()

    def capabilities(self):
        extra = ("joint_plan", "cartesian_plan", "command_status", "cancel_plan") if (
            self.profile.options.get("arm_planning") is True) else ()
        if self.profile.options.get("gripper_control") is True:
            extra += ("gripper_control",) if extra else ("gripper_control", "command_status")
        if self.profile.options.get("torso_control") is True:
            extra += (*LIFT_FIELDS,)
            if "command_status" not in extra:
                extra += ("command_status",)
        if self.profile.options.get("cartesian_servo") is True:
            extra += (*SERVO_TASKS,)
            if "command_status" not in extra:
                extra += ("command_status",)
        if self.profile.options.get("navigation_control") is True:
            extra += (*NAVIGATION, "cancel_navigation")
            if "command_status" not in extra:
                extra += ("command_status",)
        return CapabilityInfo("lumos_mos2", self.profile.backend, self.profile.firmware_profile,
                              ("snapshot", "joint_state", "force_data", "body_height", "camera",
                               "camera_info", "motion_status", "force_status", "force_diagnostics",
                               "joint_feedback", "arm_feedback", "transform", "localization_status",
                               "ee_pose", "gripper_state", "preview", "arm_preflight", "gripper_preflight") + extra)

    def snapshot(self):
        data = self.client.request("snapshot", include_map=True)
        mode = data["mode"]
        label = MODES[mode] if 0 <= mode < len(MODES) else "unknown"
        base = None
        if data.get("localization"):
            from ..utils.types import Pose
            loc = geo.map_pose(data["localization"])
            if loc["available"] and abs(data["stamp"]-loc["stamp"]) <= .2:
                base = Pose("map", tuple(loc["position"]), tuple(loc["orientation_xyzw"]))
        return RobotState(self.profile.robot_id, self.profile.backend, True,
                          "emergency_stop" if data["stopped"] else label, base,
                          ordered_joints(data, ("left", "right")),
                          timestamp=datetime.fromtimestamp(data["stamp"], timezone.utc))

    def _tcp(self, side):
        status = self.client.request("status")
        if not status["real_fk_valid"] or any(status["motor_errors"]) or status["communication_timeouts"]:
            raise RuntimeError("No healthy measured FK available")
        raw = self.client.request("lookup", target="body_link",
                                  source=f"{side}_tcp")
        return pose(raw["position"], raw["orientation"]), raw

    def execute_left_step(self, data):
        if self.profile.options.get("left_joint_steps") is not True:
            raise PermissionError("MOS joint steps not armed")
        if (data.get("execute") is not True or data.get("arm_side")!="left" or
                data.get("semantic_flag") is not True or not data.get("invocation_id")):
            raise ValueError("An explicit ID and left-only execution request are required")
        start=list(data["expected_positions"])
        plan=build_plan("control_single_arm_joint", data, self.profile.options["p20"],
                        {"right":start[7:]})
        check_commissioning_joints(plan, self.profile.options["p20"])
        result=self.client.request("left_step", expected=start,
                                   left=plan["positions_rad"][:7],speed=plan["speed_rate"])
        if result.get("target_reached") is not True:
            raise RuntimeError("Motion not confirmed")
        return {"executed":True,"feedback":result}

    def _hold_target(self, side, data):
        measured = self._tcp(side)[0]
        if side == "left" and data.get("fixed_hold") is True:
            from ..transport.mos_right_action import pose_error
            desired = data["left_hold"]
            dp, dr = pose_error(measured, desired)
            if dp > .003 or dr > .012:
                raise RuntimeError("Left hand moved away from hold pose")
            return desired
        return measured

    def execute_right_step(self, task, data):
        if self.profile.options.get("right_cartesian_steps") is not True:
            raise PermissionError("Right arm not armed")
        if (data.get("execute") is not True or not data.get("invocation_id") or
                task not in ("control_single_arm", "control_single_arm_joint")):
            raise ValueError("Expected explicit single-arm execution and ID")
        start = list(data["expected_positions"])
        joint = task == "control_single_arm_joint"
        if data.get("arm_side" if joint else "axis") != "right":
            raise ValueError("Expected right arm")
        current = {"left": start[:7] if joint else self._hold_target("left", data)}
        plan = build_plan(task, data, self.profile.options["p20"], current)
        if joint:
            check_commissioning_joints(plan, self.profile.options["p20"])
        feedback = self.client.request("right_step", plan=plan, expected=start,
                                       start_tcp=data["expected_tcp"], hold=data["left_hold"],
                                       previous_joint_sequence=data.get("previous_joint_sequence"),
                                       cancelled_sequence=data.get("cancelled_sequence"),
                                       allow_trim=data.get("allow_trim") is True,
                                       left_reference=data.get("left_reference"),
                                       switch=data.get("switch_to_cartesian") is True)
        if feedback.get("target_reached") is not True:
            raise RuntimeError("Arrival not confirmed")
        return {"executed": True, "feedback": feedback}

    def preview(self, task, data):
        if task in SERVO_TASKS:
            req = servo_request(self,task,data)
            spans,ticks = servo_segments(req["plan"],req["tcp"])
            return dict(preview=True,executed=False,plan=req["plan"],start=req["tcp"],
                        final=spans[-1][1],duration_s=ticks/req["plan"]["frequency_hz"],
                        segment_ticks=[segment[2] for segment in spans])
        if task in LIFT_FIELDS:
            req = lift_request(task, data)
            raw = self.client.request("snapshot", arm_feedback=True)
            if not -.05 <= raw["age_s"] < .25 or not raw["real_fk_valid"]:
                raise RuntimeError("Need fresh lift feedback and valid measured FK")
            req["plan"].update(lift_plan(req["plan"], raw))
            return dict(preview=True, executed=False, task=task, **req)
        if task in NAVIGATION:
            return dict(preview=True, executed=False, task=task, **navigation_request(task, data))
        if task not in TASKS:
            raise NotImplementedError(f"MOS preview unavailable for {task}")
        kind, both = TASKS[task]
        if kind == "gripper" and "speed_rate" in data:
            raise ValueError("MOS gripper topics only support opening")
        if kind in ("joint", "cartesian"):
            data = dict(data)
            data.setdefault("speed_rate", .03 if kind == "joint" else .06)
        current = {}
        if not both and kind == "joint":
            raw = self.client.request("joints")
            for side in ("left", "right"):
                current[side] = ordered_joints(raw,(side,)).positions_rad
        if not both and kind == "cartesian":
            other = "right" if data.get("axis", "left") == "left" else "left"
            current[other] = self._hold_target(other, data)
        plan = build_plan(task, data, self.profile.options["p20"], current)
        sizes = self.client.request("preview", plan=plan)
        return {"preview": True, "executed": False, "task": task,
                "plan": plan, "serialized_bytes": sizes}

    def get_command(self, command_id=None, *, resource=None, operation=None, target=None):
        if command_id is not None:
            return self.commands.get(command_id)
        extra = {}
        if resource == "eef_control" and operation in ("get_left_ee_pose", "get_right_ee_pose"):
            point, raw = self._tcp(operation.split("_")[1])
            value = {"header": {"frame_id": "body_link"},
                     "pose": {"position": dict(zip("xyz", point["position"])),
                              "orientation": dict(zip("xyzw", point["orientation"]))}}
        elif resource == "gripper_control" and operation in ("get_left_gripper_state", "get_right_gripper_state"):
            raw = self.client.request("joints")
            angle, value = opening(raw, operation.split("_")[1], self.profile.options["p20"]["gripper_rad"])
            extra = {"position_rad": angle, "unit": "opening_percent"}
        elif resource == "joint_control" and operation in ("get_left_joint_state", "get_right_joint_state"):
            side = operation.split("_")[1]
            raw = self.client.request("joints")
            value = list(ordered_joints(raw, (side,)).positions_rad)
        elif (resource, operation) == ("force_feedback", "get_force_data"):
            raw = self.client.request("status")
            value = mos_force.read_compensated(raw, (target or {}).get("axis", "both"))
            extra = dict(frame="per_arm_sensor", force_unit="N", torque_unit="N*m",
                         stamp_ns=raw.get("status_stamp_ns"))
        elif operation == "get_transformer_martix":
            value = geo.transform(self.client, target["source_frame"], target["target_frame"],
                                  timeout=target.get("timeout",1.), max_age_s=target.get("max_age_s"))
            raw = value
        elif operation == "get_floating_base":
            value = geo.transform(self.client, "base_link", "body_link")
            raw = value
        elif operation == "get_localization":
            raw = geo.map_pose(self.client.request("obs_map"))
            if not raw["available"]:
                raise RuntimeError(raw["reason"])
            value = raw
        elif operation == "get_chassis_feedback":
            raw = self.client.request("obs_wheel")
            if not raw["available"]:
                raise RuntimeError(raw["reason"])
            value = raw
        elif operation == "get_torso_positions":
            raw = self.client.request("snapshot")
            value = self.torso(raw)
        elif (resource, operation) == ("torso_control", "get_torso_status"):
            raw = self.client.request("status")
            value = {"body_height_m": raw["body_height"], "is_emergency_stopped": raw["stopped"]}
            for field in ("motor_errors", "soft_stop_state", "collision_detected", "communication_timeouts",
                          "real_fk_valid", "force_enabled", "left_valid", "right_valid"):
                if field in raw:
                    value[field] = raw[field]
        else:
            raise NotImplementedError(f"MOS observation unavailable: {resource}/{operation}")
        key = str(uuid4())
        status = CommandStatus.SUCCEEDED
        feedback = CommandFeedback(key, status, 1., "observed",
                                   timestamp=datetime.fromtimestamp(raw.get("stamp") or raw.get("status_stamp"), timezone.utc))
        return CommandResult(key, status, feedback, output={"data": value, **extra})

    @staticmethod
    def torso(raw):
        values = dict(zip(raw["names"],raw["positions"]))
        return dict(height_m=raw["body_height"], body_joint_m=values["body_joint"],
                    yaw_rad=values["head_yaw_joint"],pitch_rad=values["head_pitch_joint"],
                    stamp=raw["stamp"])

    def get_transform(self, source_frame, target_frame, **kwargs):
        return geo.transform(self.client, source_frame, target_frame, **kwargs)

    def get_camera_info(self, sensor_id):
        if not geo.body_camera(sensor_id):
            raise ValueError("D457 calibration requires BODY_CAMERA")
        return geo.camera_info(self.client.request("obs_camera", pair=False))

    def localization_status(self):
        return geo.map_pose(self.client.request("obs_map"))

    def force_status(self):
        return mos_force.status(self.client.request("status"))

    def force_diagnostics(self, samples):
        if type(samples) is not int or not 2 <= samples <= 300:
            raise ValueError("Expected 2 to 300 force samples")
        return mos_force.diagnostics(self.client.request("obs_force_series", count=samples))

    def joint_feedback(self):
        return self._joint_feedback(self.client.request("joints"))

    @staticmethod
    def _joint_feedback(raw):
        joints = ordered_joints(raw, ("left", "right"))
        keys = joints.names
        def ordered(field):
            values = raw.get(field, [])
            if len(values) != len(raw["names"]):
                return None
            by_name = dict(zip(raw["names"], values))
            return [by_name[k] for k in keys]
        gripper_efforts = {}
        efforts = raw.get("efforts", [])
        by_name = dict(zip(raw["names"], efforts)) if len(efforts) == len(raw["names"]) else {}
        for side in ("left", "right"):
            gripper_efforts[side] = by_name.get(side+"_gripper_joint")
        return dict(stamp_ns=raw["joint_stamp_ns"], source="/real_robot/joint_states",
                    names=list(keys), positions_rad=list(joints.positions_rad),
                    velocities_rad_s=ordered("velocities"), efforts_nm=ordered("efforts"),
                    gripper_efforts_nm=gripper_efforts)

    def arm_feedback(self):
        raw = self.client.request("obs_arm_feedback")
        ns = raw["status_stamp_ns"]
        skew = abs(ns - raw["joint_stamp_ns"])
        if skew > 20_000_000:
            raise ValueError("Joint and arm feedback differ by more than 20 ms")
        tcp, grippers = {}, {}
        for s in ("left", "right"):
            tf = raw["tcp"][s]
            tcp[s] = pose(tf["position"], tf["orientation"])
            _, grippers[s] = opening(raw, s, self.profile.options["p20"]["gripper_rad"])
        return dict(stamp_ns=ns, joint_skew_ms=skew/1e6, joints=self._joint_feedback(raw),
                    tcp_frame="body_link", tcp=tcp, gripper_opening_percent=grippers,
                    torso=self.torso(raw), force=mos_force.status(raw),
                    mode_id=raw["mode"], stationary=raw["stationary"], stopped=raw["stopped"],
                    soft_stop_state=raw["soft_stop_state"], collision_detected=raw["collision_detected"],
                    planning_completed=raw["planning_completed"], plan=raw["plan"])

    def motion_status(self):
        raw = self.client.request("snapshot", diagnostics=True)
        values = dict(zip(raw["names"],raw["velocities"]))
        return dict(stamp=raw["stamp"], mode_id=raw["mode"],
                    mode=MODES[raw["mode"]] if 0<=raw["mode"]<len(MODES) else "unknown",
                    stationary=raw["stationary"], planning_completed=raw["planning_completed"],
                    plan=raw["plan"], stopped=raw["stopped"],soft_stop_state=raw["soft_stop_state"],
                    collision_detected=raw["collision_detected"], motor_errors=raw["motor_errors"],
                    communication_timeouts=raw["communication_timeouts"], torso=self.torso(raw),
                    arm_velocities_rad_s={s:[values.get(s+"_"+k+"_joint") for k in ARM]
                                          for s in ("left","right")},
                    chassis=self.client.request("obs_wheel"))

    def capture(self, sensor_id, encoding):
        if geo.body_camera(sensor_id):
            sensor_id = "body"
        topic = self.profile.options.get("camera_topics", {}).get(sensor_id, {}).get(encoding)
        if not topic:
            raise ValueError(f"Unconfigured MOS camera: {sensor_id}/{encoding}")
        return decode_image(sensor_id, encoding, self.client.request("image", topic=topic))

    def capture_rgbd(self, sensor_id):
        if geo.body_camera(sensor_id):
            data = self.client.request("obs_camera", pair=True)
            info = geo.camera_info(data)
            if info["frame_skew_ms"] > 50.:
                raise ValueError("Out-of-sync MOS RGB-D pair")
            rgb,depth = data["images"]
            for label,msg in (("rgb",rgb),("depth",depth)):
                msg["metadata"] = dict(camera_info=info,stream=label,stamp_ns=msg["stamp_ns"])
            return decode_image(sensor_id,"rgb8",rgb),decode_image(sensor_id,"32FC1",depth)
        topics = self.profile.options["camera_topics"].get(sensor_id, {})
        if not all(topics.get(k) for k in ("rgb8", "32FC1")):
            raise ValueError(f"MOS camera has no RGB-D pair: {sensor_id}")
        rgb, depth = self.client.request("rgbd", topics=[topics["rgb8"], topics["32FC1"]])
        if abs(rgb["stamp"] - depth["stamp"]) > 0.05:
            raise ValueError("Out-of-sync MOS RGB-D pair")
        return decode_image(sensor_id, "rgb8", rgb), decode_image(sensor_id, "32FC1", depth)

    def start_command(self, resource, operation, target):
        return self.commands.start(resource, operation, target)

    def stop_command(self, command_id, reason):
        return self.commands.stop(command_id, reason)

    def hold(self, resources, reason):
        return self.commands.hold(resources, reason)
