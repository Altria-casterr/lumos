"""P20 navigation goals. Validation is shared by offline preview and execution."""
import math

RESOURCES = {
    "move_relative": "chassis_move",
    "execute_target": "navigationg",
    "navigate_to_pose": "navigationg",
}
DIRECTIONS = ("forward", "backward", "left", "right", "forward_left", "forward_right",
              "backward_left", "backward_right", "custom")
ALIGNMENTS = ("align_x", "align_y", "align_yaw")


def _enum(value, choices):
    if type(value) is int and 0 <= value < len(choices):
        return value
    if isinstance(value, str) and value.lower() in choices:
        return choices.index(value.lower())
    raise ValueError(f"Expected one of {choices} or its integer index")


def _number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("Expected a finite number")
    return float(value)


def _wrap_rad(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def navigation_request(task, data):
    fields = {
        "move_relative": {"direction", "distance", "angle"},
        "execute_target": {"target_name", "motion_type"},
        "navigate_to_pose": {
            "x", "y", "yaw_deg", "yaw_rad", "xy_tol", "yaw_tol_deg",
            "min_confidence", "force_nav", "frame_id",
        },
    }[task]
    extra = data.keys() - fields - {"timeout", "invocation_id", "preview", "execute"}
    if extra:
        raise ValueError(f"Unsupported navigation parameters: {sorted(extra)}")
    if "preview" in data and "execute" in data:
        raise ValueError("Choose preview or execute")
    default_timeout = 60 if task == "move_relative" else (120 if task == "navigate_to_pose" else 180)
    timeout = _number(data.get("timeout", default_timeout))
    if timeout <= 0:
        raise ValueError("timeout must be positive")
    if task == "move_relative":
        distance = _number(data.get("distance", 0))
        angle = _number(data.get("angle", 0))
        if distance < 0 or not -math.pi <= angle <= math.pi:
            raise ValueError("Expected distance >= 0 m and angle in [-pi, pi] rad")
        if "distance" not in data and "angle" not in data:
            raise ValueError("Specify distance or angle")
        if distance and "direction" not in data:
            raise ValueError("Specify direction for translation")
        goal = dict(direction=_enum(data.get("direction", 0), DIRECTIONS),
                    distance=distance, angle=angle)
        action = "/move_relative"
    elif task == "execute_target":
        name = data.get("target_name")
        if not isinstance(name, str) or not name.strip() or any(ord(c) < 32 for c in name):
            raise ValueError("Expected a non-empty target_name")
        goal = dict(target_name=name.strip(), motion_type=_enum(data.get("motion_type", 0), ALIGNMENTS))
        action = "/execute_target"
    else:
        if "x" not in data or "y" not in data:
            raise ValueError("Specify x and y map coordinates")
        if "yaw_deg" in data and "yaw_rad" in data:
            raise ValueError("Specify either yaw_deg or yaw_rad, not both")
        x = _number(data["x"])
        y = _number(data["y"])
        if "yaw_rad" in data:
            yaw_rad = _wrap_rad(_number(data["yaw_rad"]))
        else:
            yaw_rad = _wrap_rad(math.radians(_number(data.get("yaw_deg", 0.0))))
        yaw_deg = math.degrees(yaw_rad)
        xy_tol = _number(data.get("xy_tol", 0.03))
        yaw_tol_deg = _number(data.get("yaw_tol_deg", 10.0))
        min_confidence = _number(data.get("min_confidence", 0.0))
        if xy_tol <= 0 or yaw_tol_deg <= 0 or min_confidence < 0:
            raise ValueError("Expected positive xy_tol/yaw_tol_deg and non-negative min_confidence")
        force_nav = data.get("force_nav", False)
        if type(force_nav) is not bool:
            raise ValueError("force_nav must be a boolean")
        frame_id = data.get("frame_id", "map")
        if frame_id != "map":
            raise ValueError("frame_id must be 'map'")
        goal = dict(
            frame_id=frame_id,
            x=x,
            y=y,
            yaw_rad=yaw_rad,
            yaw_deg=yaw_deg,
            xy_tol=xy_tol,
            yaw_tol_deg=yaw_tol_deg,
            min_confidence=min_confidence,
            force_nav=force_nav,
        )
        action = "/goal_pose"
    return dict(plan=dict(kind="navigation", action=action, goal=goal), timeout=timeout)


class ChassisMove:
    def __init__(self, backend):
        self._backend = backend

    def move_relative(self, **data):
        return self._backend.start_command("chassis_move", "move_relative", data)


class Navigationg:
    def __init__(self, backend):
        self._backend = backend

    def execute_target(self, **data):
        return self._backend.start_command("navigationg", "execute_target", data)

    def navigate_to_pose(self, **data):
        return self._backend.start_command("navigationg", "navigate_to_pose", data)

