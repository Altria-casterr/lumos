"""传感器读取接口（含力反馈读取）。"""

from .backends.base import RobotBackend
from .utils.types import CommandResult, SensorFrame


class SensorsClient:
    def __init__(self, backend: RobotBackend) -> None:
        self._backend = backend

    def capture_rgb(self, sensor_id: str) -> SensorFrame:
        return self._backend.capture(sensor_id, "rgb8")

    def capture_rgbd(self, sensor_id: str) -> tuple[SensorFrame, SensorFrame]:
        pair = getattr(self._backend, "capture_rgbd", None)
        if pair is None:
            raise NotImplementedError("This backend does not support paired capture")
        return pair(sensor_id)

    def get_camera_info(self, sensor_id: str = "BODY_CAMERA") -> dict:
        return self._backend.get_camera_info(sensor_id)

    def get_force_status(self) -> dict:
        return self._backend.force_status()

    def get_force_diagnostics(self, samples: int = 100) -> dict:
        """Observe distinct status frames without starting another controller."""
        return self._backend.force_diagnostics(samples)

    def get_joint_feedback(self) -> dict:
        """Arm position, velocity and joint effort, distinct from wrist wrench."""
        return self._backend.joint_feedback()

    def get_arm_feedback(self) -> dict:
        """Correlated joint, measured TCP, torso, gripper, motion and wrist feedback."""
        return self._backend.arm_feedback()

    def get_localization_status(self) -> dict:
        return self._backend.localization_status()

    def capture_depth(self, sensor_id: str) -> SensorFrame:
        return self._backend.capture(sensor_id, "32FC1")

    def get_force_data(self, axis: str = "both") -> CommandResult:
        """读取左右臂力/力矩数据（get_current_status 与 get_force_data 合并）。

        MOS 按 axis 读取指定侧的厂家补偿结果，默认要求双侧有效。
        力和力矩以各侧传感器坐标轴和原点为准，单位为 N 和 N·m。
        """
        if axis not in ("both", "left", "right"):
            raise ValueError("Expected left, right or both")
        if axis != "both" and not hasattr(self._backend, "force_status"):
            raise NotImplementedError("Single-side force reading requires MOS")
        return self._backend.get_command(resource="force_feedback", operation="get_force_data",
                                         target={} if axis == "both" else {"axis": axis})

    def get_ee_pose(self, axis: str = "left") -> CommandResult:
        """读取单臂末端位姿（axis: left/right，合并原 get_left/right_ee_pose）。"""

        if axis not in ("left", "right"):
            raise ValueError(f"无效的轴: {axis!r}")
        return self._backend.get_command(resource="eef_control", operation=f"get_{axis}_ee_pose", target={})

    def get_gripper_state(self, axis: str = "left") -> CommandResult:
        """读取单侧夹爪状态（axis: left/right，合并原 get_left/right_gripper_state）。"""

        if axis not in ("left", "right"):
            raise ValueError(f"无效的轴: {axis!r}")
        return self._backend.get_command(resource="gripper_control", operation=f"get_{axis}_gripper_state", target={})

    def get_joint_state(self, axis: str = "left") -> CommandResult:
        """读取单臂关节状态（axis: left/right，合并原 get_left/right_joint_state）。"""

        if axis not in ("left", "right"):
            raise ValueError(f"无效的轴: {axis!r}")
        return self._backend.get_command(resource="joint_control", operation=f"get_{axis}_joint_state", target={})

    def get_torso_positions(self) -> CommandResult:
        """读取躯干四关节当前位置（自 StateClient 迁入）。"""

        return self._backend.get_command(resource="torso_control", operation="get_torso_positions", target={})

    def get_chassis_feedback(self) -> CommandResult:
        """读取底盘轮速/轮角反馈（自 StateClient 迁入，借鉴 Atom _feedback_callback）。"""

        return self._backend.get_command(resource="chassis_move", operation="get_chassis_feedback", target={})

    def get_localization(self) -> CommandResult:
        """读取定位结果（自 StateClient 迁入，借鉴 Atom _localization_callback）。"""

        return self._backend.get_command(resource="chassis_move", operation="get_localization", target={})
