"""Gripper_Control 能力：夹爪控制。

输入参数仅保留与 publisher 消息构造相关的字段
（effort 默认 0.3）。
"""

from __future__ import annotations

import threading

from .backends.base import RobotBackend
from .utils.types import CommandHandle

class GripperControl:
    """R1 Pro 夹爪控制。"""

    def __init__(self, backend: RobotBackend) -> None:
        self._backend = backend

    def control_single_gripper(
        self,
        *,
        arm_side: str,
        position: float,
        speed: float | None = None,
        effort: float | None = None,
        tol: float = 5., timeout: float = 10., loop_period: float = .1,
    ) -> CommandHandle:
        if getattr(self._backend, "mos_grippers", False) is True:
            return self._backend.start_command("gripper_control", "HandleSingleGripper",
                dict(hand=arm_side, position=position, speed=speed, effort=effort,
                     tol=tol, timeout=timeout, loop_period=loop_period))
        speed = .5 if speed is None else speed
        effort = .3 if effort is None else effort
        return self._backend.start_command(
            "gripper_control", "control_single_gripper",
            {"side": arm_side, "position": position, "speed": speed, "effort": effort},
        )

    def control_both_gripper(
        self,
        *,
        left_position: float = 50,
        right_position: float = 50,
        left_speed: float | None = None,
        right_speed: float | None = None,
        left_effort: float | None = None,
        right_effort: float | None = None,
        tol: float = 5., timeout: float = 10., loop_period: float = .1,
    ) -> list | CommandHandle:
        """MOS returns one handle covering both feedback streams."""
        if getattr(self._backend, "mos_grippers", False) is True:
            return self._backend.start_command("gripper_control", "HandleBothGripper",
                dict(left_position=left_position, right_position=right_position,
                     left_speed=left_speed, right_speed=right_speed,
                     left_effort=left_effort, right_effort=right_effort,
                     tol=tol, timeout=timeout, loop_period=loop_period))

        results: dict[str, CommandHandle] = {}

        def _run(side: str, position: float, speed: float | None, effort: float | None) -> None:
            results[side] = self.control_single_gripper(
                arm_side=side, position=position, speed=speed, effort=effort
            )

        left_thread = threading.Thread(target=_run, args=("left", left_position, left_speed, left_effort), daemon=True)
        right_thread = threading.Thread(target=_run, args=("right", right_position, right_speed, right_effort), daemon=True)
        left_thread.start()
        right_thread.start()
        left_thread.join()
        right_thread.join()

        return [results["left"], results["right"]]

