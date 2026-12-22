"""Joint_EEFPose_Control 能力：末端执行器位姿控制。

输入参数仅保留与 publisher 消息构造相关的字段；
roll/pitch/yaw 按 Atom 转换为四元数写入 PoseStamped。
"""

from __future__ import annotations

from .backends.base import RobotBackend
from .utils.types import CommandHandle, Pose
from .utils.utils_common import euler_to_quaternionx


def _tcp(x, y, z, roll, pitch, yaw, xyzw):
    if xyzw is not None and any((roll, pitch, yaw)):
        raise ValueError("Specify either quaternion or Euler angles")
    if xyzw is None:
        xyzw = euler_to_quaternionx([roll, pitch, yaw], seq="yxz").tolist()
    if len(xyzw) != 4:
        raise ValueError("Expected xyzw")
    return dict(target_x=x, target_y=y, target_z=z, **dict(zip("xyzw", xyzw)))


class EEFControl:
    """R1 Pro 末端执行器位姿控制。"""

    def __init__(self, backend: RobotBackend) -> None:
        self._backend = backend

    def control_single_arm_trajectory(self, *, axis, waypoints, **options):
        return self._backend.start_command("eef_control","control_single_arm_trajectory",
                                           dict(options,axis=axis,waypoints=waypoints))

    def control_both_arms_trajectory(self, *, waypoints, **options):
        return self._backend.start_command("eef_control","control_both_arms_trajectory",
                                           dict(options,waypoints=waypoints))

    def control_single_arm(
        self,
        *,
        x: float, y: float, z: float,
        roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0,
        frame_id: str = "torso_link4",
        axis: str = "left",
        orientation_xyzw=None, speed_rate: float = .06,
    ) -> CommandHandle:
        if getattr(self._backend, "atomic_arm_plans", False) is True:
            return self._backend.start_command("eef_control", "control_single_arm", dict(
                axis=axis, frame_id=frame_id, speed_rate=speed_rate,
                target_pose=_tcp(x,y,z,roll,pitch,yaw,orientation_xyzw)))
        if orientation_xyzw is not None:
            raise NotImplementedError("Quaternion input requires MOS")
        quat = tuple(float(value) for value in euler_to_quaternionx([roll, pitch, yaw], seq="yxz"))
        return self._backend.start_command(
            "eef_control", "control_single_arm",
            {
                "axis": axis,
                "target": Pose(
                    frame_id=frame_id,
                    position=(x, y, z),
                    orientation_xyzw=quat,
                ),
            },
        )

    def control_both_arm(
        self,
        *,
        left_x: float, left_y: float, left_z: float,
        left_roll: float | None = None, left_pitch: float | None = None, left_yaw: float | None = None,
        right_x: float, right_y: float, right_z: float,
        right_roll: float | None = None, right_pitch: float | None = None, right_yaw: float | None = None,
        left_frame_id: str = "1", right_frame_id: str = "1",
        left_orientation_xyzw=None, right_orientation_xyzw=None, speed_rate: float = .06,
    ) -> list | CommandHandle:
        """One synchronized P20 goal for both TCPs. MOS requires explicit body_link frames."""
        for angles, quat in (((left_roll, left_pitch, left_yaw), left_orientation_xyzw),
                             ((right_roll, right_pitch, right_yaw), right_orientation_xyzw)):
            if quat is None and None in angles:
                raise ValueError("Both arms require explicit orientations")
        if getattr(self._backend, "atomic_arm_plans", False) is True:
            return self._backend.start_command("eef_control", "control_both_arm", dict(
                left_frame_id=left_frame_id, right_frame_id=right_frame_id, speed_rate=speed_rate,
                left_target_pose=_tcp(left_x,left_y,left_z,left_roll,left_pitch,left_yaw,left_orientation_xyzw),
                right_target_pose=_tcp(right_x,right_y,right_z,right_roll,right_pitch,right_yaw,right_orientation_xyzw)))
        if left_orientation_xyzw is not None or right_orientation_xyzw is not None:
            raise NotImplementedError("Quaternion input requires MOS")
        import threading

        results: dict[str, CommandHandle] = {}

        def _run(side: str, x: float, y: float, z: float, roll: float, pitch: float, yaw: float, frame_id: str) -> None:
            results[side] = self.control_single_arm(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, frame_id=frame_id, axis=side)

        left_thread = threading.Thread(
            target=_run, args=("left", left_x, left_y, left_z, left_roll, left_pitch, left_yaw, left_frame_id), daemon=True
        )
        right_thread = threading.Thread(
            target=_run, args=("right", right_x, right_y, right_z, right_roll, right_pitch, right_yaw, right_frame_id), daemon=True
        )
        left_thread.start()
        right_thread.start()
        left_thread.join()
        right_thread.join()

        return [results["left"], results["right"]]

