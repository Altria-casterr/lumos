"""registry 版能力服务：invoke 只引用 TaskRegistry，不引用底层 SDK。"""

from __future__ import annotations

import threading
from typing import Any, Mapping

from galaxea_r1pro import CommandHandle, R1ProSDK

from ..tasks import build_role_tasks
from ..abilities.yolo_detect.handler import ObjectPerceptionHandler
from .execution import ExecutionRegistry
from .models import ModelProfileRegistry


class R1ProAbilityService:
    """Task 分派：业务 Task 走 TaskRegistry；GetExecution/StopExecution 走执行记录。"""

    def __init__(
        self,
        role: str,
        sdk: R1ProSDK,
        executions: ExecutionRegistry | None = None,
        models: ModelProfileRegistry | None = None,
        cameras: Mapping[str, Any] | None = None,
    ) -> None:
        self.role = role
        self.sdk = sdk
        self.executions = executions or ExecutionRegistry()
        self.models = models
        self.handler = ObjectPerceptionHandler(sdk, models, cameras) if role == "yolo_detect" else None
        self.tasks = build_role_tasks(role, sdk, self.executions, models, self.handler)
        self._start_lock = threading.RLock()
        self._left_requests = set()
        self._right_requests = set()

    def close(self) -> None:
        if self.handler is not None:
            self.handler.close()

    def invoke(self, task_name: str, input_data: Mapping[str, Any]) -> dict[str, Any]:
        if task_name == "GetExecution":
            return self.executions.refresh(self.sdk, str(input_data["invocation_id"])).to_dict()
        if task_name == "StopExecution":
            return self.executions.stop(
                self.sdk,
                str(input_data["invocation_id"]),
                str(input_data.get("reason", "pilot stop")),
            ).to_dict()
        return self._invoke_business_task(task_name, input_data)

    def _invoke_business_task(self, task_name: str, data: Mapping[str, Any]) -> dict[str, Any]:
        """业务 Task 分派（借鉴参考骨架 _invoke_business_task）。

        - invocation_id 幂等：已存在则刷新返回；task 名不一致则报错
        - 物理 Task 返回 CommandHandle → 登记执行记录（running，可 Get/Stop）
        - 同步 Task 返回 dict → register_completed
        """

        if "preview" in data and data.get("invocation_id"):
            raise ValueError("Preview does not accept an execution ID")
        invocation_id = str(data.get("invocation_id") or "") or None
        with self._start_lock:
            if invocation_id:
                existing = self.executions.find(invocation_id)
                if existing is not None:
                    if existing.task_name != task_name:
                        raise ValueError(
                            f"invocation_id {invocation_id} 已用于 {existing.task_name}，不能改为 {task_name}"
                        )
                    return self.executions.refresh(self.sdk, invocation_id).to_dict()

            task = self.tasks.get(task_name)
            if "preview" in data:
                if data["preview"] is not True:
                    raise ValueError("preview must be true when supplied")
                # A preview does not create an execution or mark a robot action completed.
                return self.sdk.preview(task_name, dict(data))
            if (self.role in ("joint_control", "joint_eef_pose_control", "gripper_controller")
                    and self.sdk.profile.options.get("robot_type") == "lumos_mos2"):
                if self.role == "gripper_controller":
                    if self.sdk.profile.options.get("gripper_control") is not True:
                        raise NotImplementedError("MOS gripper control disabled")
                    if data.get("execute") is not True or not invocation_id or not invocation_id.strip():
                        raise ValueError("Explicit execute=True and invocation_id required")
                    handle = self.sdk.start_gripper(task_name, dict(data))
                    return self.executions.register(handle, invocation_id, task_name).to_dict()
                if task_name in ("control_single_arm_trajectory", "control_both_arms_trajectory"):
                    if data.get("execute") is not True or not isinstance(data.get("invocation_id"), str) or not invocation_id or not invocation_id.strip():
                        raise ValueError("Explicit execute=True and invocation_id required")
                    handle = self.sdk.start_arm(task_name, dict(data))
                    return self.executions.register(handle, invocation_id, task_name).to_dict()
                if self.sdk.profile.options.get("arm_planning") is True:
                    if task_name not in ("control_single_arm_joint", "control_both_arms_joint",
                                         "control_single_arm", "control_both_arm"):
                        raise NotImplementedError("Only arm plans are supported")
                    if data.get("execute") is not True or not invocation_id or not invocation_id.strip():
                        raise ValueError("Explicit execute=True and invocation_id required")
                    handle = self.sdk.start_arm(task_name, dict(data))
                    return self.executions.register(handle, invocation_id, task_name).to_dict()
                if (task_name in ("control_single_arm_joint", "control_single_arm")
                        and data.get("execute") is True
                        and self.sdk.profile.options.get("right_cartesian_steps") is True):
                    if not invocation_id or invocation_id in self._right_requests:
                        raise ValueError("Missing or previously attempted step ID")
                    self._right_requests.add(invocation_id)
                    response = self.sdk.execute_right_step(task_name, dict(data))
                    return self.executions.register_completed(task_name, response, invocation_id).to_dict()
                if (task_name != "control_single_arm_joint" or data.get("execute") is not True
                        or self.sdk.profile.options.get("left_joint_steps") is not True):
                    raise NotImplementedError("MOS execution not armed for this task")
                if not invocation_id or invocation_id in self._left_requests:
                    raise ValueError("Missing or previously attempted left-arm step ID")
                self._left_requests.add(invocation_id)
                response = self.sdk.execute_left_step(dict(data))
                return self.executions.register_completed(task_name, response, invocation_id).to_dict()
            result = task.execute(data)

            if isinstance(result, CommandHandle):
                record = self.executions.register(result, invocation_id, task_name)
                return self.executions.refresh(self.sdk, record.invocation_id).to_dict()
            if isinstance(result, (list, tuple)) and result and isinstance(result[0], CommandHandle):
                record = self.executions.register(result[0], invocation_id, task_name)
                return self.executions.refresh(self.sdk, record.invocation_id).to_dict()

            observations = tuple(result.get("observations") or ())
            record = self.executions.register_completed(task_name, dict(result), invocation_id, observations)
            return record.to_dict()
