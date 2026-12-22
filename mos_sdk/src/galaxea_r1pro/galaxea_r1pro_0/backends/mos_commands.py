"""Asynchronous P20 arm, gripper and navigation commands, scoped to one SDK connection."""
from copy import deepcopy
import threading
from uuid import uuid4

from ..transport.mos_arm_session import ArmSession, GripperSession, NavigationSession, TorsoSession, ServoSession
from ..transport.mos_servo import SERVO_TASKS, servo_request
from ..transport.mos_torso_action import LIFT_FIELDS, lift_request
from ..mos_navigation import RESOURCES as NAVIGATION, navigation_request
from ..transport.mos_arm_action import validate_arm_step
from ..utils.types import CommandFeedback, CommandHandle, CommandResult, CommandStatus
from .mos_targets import build_plan, number, opening

RESOURCES = {"control_single_arm_joint": "joint_control", "control_both_arms_joint": "joint_control",
             "control_single_arm": "eef_control", "control_both_arm": "eef_control"}


RESOURCES.update(dict.fromkeys(SERVO_TASKS, "eef_control"))
GRIPPERS = {"HandleSingleGripper", "HandleBothGripper"}


class MosCommands:
    def __init__(self, backend):
        self.backend = backend
        self.profile = backend.profile
        self.lock = threading.RLock()
        self.results = {}
        self.active = None
        self.closed = False
        self.uncertain = False
        self.last = None

    def prepare(self, task, data):
        if task not in RESOURCES:
            raise NotImplementedError(task)
        if not self.backend.is_connected():
            raise ConnectionError("Not connected")
        if not task.startswith("control_both") and ("arm_side" if task.endswith("joint") else "axis") not in data:
            raise ValueError("Explicit arm required")
        data = dict(data)
        joint = task.endswith("joint")
        data.setdefault("speed_rate", .03 if joint else .06)
        cfg = self.profile.options["p20"]
        raw = self.backend.client.request("snapshot")
        if (raw["stopped"] or raw["soft_stop_state"] or raw["collision_detected"]
                or any(raw["motor_errors"]) or raw["communication_timeouts"]
                or not raw["real_fk_valid"] or raw["mode"] not in (3, 4)):
            raise RuntimeError("Robot not ready for planning")
        q = list(self.backend.arm_positions(raw))
        tcp = {side:self.backend._tcp(side)[0] for side in ("left","right")}
        current = {"left":q[:7], "right":q[7:]} if joint else dict(tcp)
        if "expected_positions" in data:
            from ..transport.mos_joint_action import difference
            if difference(q, data["expected_positions"]) > .008:
                raise ValueError("Requested joint baseline changed")
        if not joint and data.get("fixed_hold") is True:
            if task != "control_single_arm" or data.get("axis") != "right":
                raise ValueError("fixed_hold requires a right arm command and left_hold")
            current["left"] = data["left_hold"]
        plan = build_plan(task, data, cfg, current)
        validate_arm_step(plan, q, tcp)
        return dict(plan=plan, expected=q, height=raw["body_height"], tcp=tcp,
                    allow_mode_switch=self.profile.options.get("allow_mode_switch") is True)

    def prepare_gripper(self, task, data):
        if task not in GRIPPERS or not self.backend.is_connected():
            raise RuntimeError("Expected a connected MOS gripper")
        if task == "HandleSingleGripper" and "hand" not in data:
            raise ValueError("Supply hand=left or right")
        if "speed_rate" in data:
            raise ValueError("MOS gripper topics only support opening")
        cfg = self.profile.options["p20"]
        plan = build_plan(task, data, cfg, {})
        tol = number(data.get("tol", 5.))
        timeout = number(data.get("timeout", 10.))
        period = number(data.get("loop_period", .1))
        if not 0 <= tol < 100 or timeout <= 0 or period <= 0:
            raise ValueError("Expected 0 <= tol < 100 and positive timeout and loop_period")
        raw = self.backend.client.request("snapshot")
        calibration = cfg["gripper_rad"]
        for side in plan["selected"]:
            opening(raw, side, calibration)
        return dict(plan=plan, calibration=deepcopy(calibration), tol=tol,
                    timeout=timeout, loop_period=period)

    def _prepare(self, task, data):
        if task in SERVO_TASKS:
            return servo_request(self.backend, task, data)
        if task in LIFT_FIELDS:
            if not self.backend.is_connected():
                raise ConnectionError("Not connected")
            return lift_request(task, data)
        if task in NAVIGATION:
            if not self.backend.is_connected():
                raise ConnectionError("Not connected")
            return navigation_request(task, data)
        if task in GRIPPERS:
            return self.prepare_gripper(task, data)
        return self.prepare(task, data)

    @staticmethod
    def _session(req):
        return {"cartesian_servo": ServoSession, "torso": TorsoSession, "navigation": NavigationSession, "gripper": GripperSession}.get(
            req["plan"]["kind"], ArmSession)

    def preflight(self, task, data):
        req = self._prepare(task, data)
        req["check_only"] = True
        session = self._session(req)
        result = session(self.profile.options).run(req, threading.Event(), lambda *_: None)
        if result.get("state") != "checked" or result.get("executed") is not False:
            raise RuntimeError(result.get("message") or "No preflight confirmation")
        return dict(result, plan=req["plan"])

    def start(self, resource, task, data):
        if task in NAVIGATION:
            option, expected = "navigation_control", NAVIGATION[task]
            if data.get("execute") is not True:
                raise ValueError("Explicit execute=True required")
        elif task in SERVO_TASKS:
            option, expected = "cartesian_servo", "eef_control"
            if data.get("execute") is not True or self.profile.options.get("allow_mode_switch") is not True:
                raise ValueError("Explicit execute=True and allow_mode_switch required")
        elif task in LIFT_FIELDS:
            option = expected = "torso_control"
            if data.get("execute") is not True:
                raise ValueError("Explicit execute=True required")
        elif task in GRIPPERS:
            option = expected = "gripper_control"
        else:
            option, expected = "arm_planning", RESOURCES.get(task)
        if self.profile.options.get(option) is not True or not expected:
            raise NotImplementedError(f"MOS {option} disabled or unsupported operation")
        if "preview" in data or "check_only" in data or data.get("execute", True) is not True:
            raise ValueError("Use preview() or the matching preflight method")
        if resource != expected:
            raise ValueError("Wrong resource")
        with self.lock:
            if self.closed or self.uncertain or self.active is not None:
                raise RuntimeError("MOS channel busy, closed or previous outcome unknown")
            req = self._prepare(task, data)
            key = str(uuid4())
            handle = CommandHandle(key, self.profile.robot_id, resource, task)
            cancel = threading.Event()
            worker = threading.Thread(target=self._run, args=(key, req, cancel),
                                      name="mos-"+resource+"-"+key[:8], daemon=True)
            self.last = handle
            self.active = handle, cancel, worker
            self._record(key, CommandStatus.ACCEPTED, "accepted")
            try:
                worker.start()
            except Exception:
                self.active = None
                self.results.pop(key)
                raise
            return handle

    def _record(self, key, state, phase, metrics=None, output=None, message=None):
        progress = 1. if state == CommandStatus.SUCCEEDED else 0.
        if state == CommandStatus.RUNNING and metrics and "progress" in metrics:
            progress = max(0., min(.99, metrics["progress"]))
        feedback = CommandFeedback(key, state, progress, phase, dict(metrics or {}))
        code = "mos_"+phase if state in (CommandStatus.UNKNOWN, CommandStatus.FAILED) else None
        self.results[key] = CommandResult(key, state, feedback, output or {}, code, message)

    def _run(self, key, req, cancel):
        def update(phase, metrics):
            with self.lock:
                self._record(key, CommandStatus.RUNNING, phase, metrics)
        try:
            session = self._session(req)
            result = session(self.profile.options).run(req, cancel, update)
            state = CommandStatus(result["state"])
            if state == CommandStatus.SUCCEEDED and result.get("target_reached") is not True:
                raise RuntimeError("Missing arrival confirmation")
            if state == CommandStatus.SUCCEEDED and req["plan"]["kind"] == "gripper":
                sides = req["plan"]["selected"]
                feedback = result.get("grippers", {})
                if (result.get("published") != sides or
                        not all(feedback.get(s, {}).get("reached") is True for s in sides)):
                    raise RuntimeError("Incomplete per-side gripper confirmation")
            if state == CommandStatus.CANCELLED and not (
                    result.get("held") or result.get("executed") is False or result.get("action_cancelled")):
                raise RuntimeError("Cancellation unconfirmed")
            if state in (CommandStatus.ACCEPTED, CommandStatus.RUNNING):
                raise RuntimeError("Missing terminal result")
        except Exception as exc:
            state = CommandStatus.UNKNOWN
            result = dict(message=str(exc))
        with self.lock:
            metrics = dict(self.results[key].feedback.metrics)
            metrics.update({k:v for k,v in result.items() if k in ("action_id","sequence","errors","elapsed","grippers","published")})
            self._record(key, state, state.value, metrics, result, result.get("message"))
            self.uncertain = state == CommandStatus.UNKNOWN
            self.active = None

    def get(self, key):
        with self.lock:
            return deepcopy(self.results[key])

    def stop(self, key, reason):
        with self.lock:
            if not self.active or self.active[0].command_id != key:
                return self.get(key)
            _, cancel, worker = self.active
            cancel.set()
        worker.join(5.)
        return self.get(key)

    def hold(self, resources, reason):
        with self.lock:
            if not self.last or set(resources) != {self.last.resource}:
                return False
            key = self.last.command_id
        result = self.stop(key, reason)
        if result.output.get("held") is not True:
            return False
        with self.lock:
            if self.last.command_id != key or self.active:
                return False
            raw = self.backend.client.request("snapshot")
            return (raw["stopped"] and raw["soft_stop_state"] == 2
                    and raw["sequence"] == result.output["sequence"]
                    and raw["stationary"] and not raw["communication_timeouts"])

    def close(self):
        with self.lock:
            self.closed = True
            worker = None
            if self.active:
                _, cancel, worker = self.active
                cancel.set()
        if worker:
            worker.join(6.)

