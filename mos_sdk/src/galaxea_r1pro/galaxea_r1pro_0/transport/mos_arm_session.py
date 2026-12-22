"""Independent one-goal transport. The observation connection never carries motion."""
from pathlib import Path
import json
from queue import Empty
import time
from .mos_client import MosClient


class ArmSession(MosClient):
    operation = "arm"
    option = "arm_planning"

    def __init__(self, options):
        super().__init__(options)
        self.enabled = options.get(self.option) is True
        if self.left_steps or self.right_steps:
            raise ValueError("Use a separate profile for commissioning steps")

    def _source(self):
        def load(name):
            return Path(__file__).with_name(name).read_text(encoding="utf-8")
        return "\n".join((load("mos_link.py"), load("mos_joint_action.py"), load("mos_right_action.py"),
                          "del run_left_step, run_right_step", load("mos_arm_action.py"),
                          load("mos_reader.py")))

    def run(self, request, cancelled, update):
        check = request.get("check_only") is True
        if not check and not self.enabled:
            raise PermissionError(f"{self.operation} execution disabled")
        self.connect()
        try:
            if cancelled.is_set():
                return dict(state="cancelled", executed=False, held=False)
            payload = dict(request, op=self.operation, execute=not check)
            self.proc.stdin.write((json.dumps(payload, allow_nan=False)+"\n").encode())
            self.proc.stdin.flush()
            deadline = time.monotonic() + max(32., request.get("timeout", 0.) + 10.)
            dispatched = False
            pulse = None
            sent_stop = False
            while time.monotonic() < deadline:
                if pulse is not None and not sent_stop:
                    stop = cancelled.is_set()
                    if stop or time.monotonic() >= pulse:
                        try:
                            self.proc.stdin.write(b"!" if stop else b".")
                            self.proc.stdin.flush()
                        except BrokenPipeError:
                            # A final result may have already been queued.
                            pulse = None
                        else:
                            pulse = time.monotonic()+.2
                            sent_stop = stop
                try:
                    raw = self.responses.get(timeout=.04)
                except Empty:
                    continue
                if not raw:
                    raise ConnectionError(f"{self.operation} channel disconnected, verify robot state")
                msg = json.loads(raw)
                if "error" in msg:
                    if dispatched or check:
                        raise RuntimeError(msg["error"])
                    return dict(state="failed", executed=False, message=msg["error"])
                if "event" in msg:
                    if msg["event"] == "dispatching":
                        dispatched = True
                    if pulse is None:
                        pulse = 0.
                    update(msg["event"], msg["metrics"])
                else:
                    return msg["data"]
            raise TimeoutError(f"{self.operation} result unknown. Inspect status before retrying")
        finally:
            self.close()


class GripperSession(ArmSession):
    """Expose only the one-shot gripper operation on this SSH channel."""
    operation = "gripper"
    option = "gripper_control"

    def _source(self):
        root = Path(__file__).parent
        return "\n".join(path.read_text(encoding="utf-8") for path in (
            root / "mos_link.py", root.parent / "backends" / "mos_targets.py",
            root / "mos_gripper_action.py", root / "mos_reader.py"))


class NavigationSession(ArmSession):
    operation = "navigation"
    option = "navigation_control"

    def _source(self):
        root = Path(__file__).parent
        return "\n".join((root / file).read_text(encoding="utf-8") for file in (
            "mos_link.py", "mos_observe.py", "mos_nav_action.py", "mos_reader.py"))


class TorsoSession(ArmSession):
    operation = "torso"
    option = "torso_control"

    def _source(self):
        root = Path(__file__).parent
        return "\n".join((root / file).read_text(encoding="utf-8") for file in (
            "mos_link.py", "mos_observe.py", "mos_lift_geometry.py", "mos_torso_action.py", "mos_reader.py"))


class ServoSession(ArmSession):
    """Send a single waypoint list, then only heartbeat or cancellation bytes."""
    operation = "servo"
    option = "cartesian_servo"

    def _source(self):
        root = Path(__file__).parent
        def source(file):
            return (root / file).read_text(encoding="utf-8")
        return "\n".join([source("mos_link.py"), source("mos_joint_action.py"),
                          source("mos_right_action.py"), "del run_left_step, run_right_step",
                          source("mos_arm_action.py"), "del run_arm", source("mos_observe.py"),
                          source("mos_servo.py"), source("mos_reader.py")])
