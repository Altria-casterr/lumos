"""RobotObservation 业务 Task：机器人状态与传感器读取（借鉴参考骨架 _observation）。

每次传入 observation 字段指定读取其中一个观测项；
同步返回 {"status": "completed", "observations": [...]}，observations 为单项观测，
条目统一为 {"source": "state"|"sensor", "name": ..., "data": ...}，
由 R1ProAbilityService.register_completed 登记为执行记录的可观测数据。

get_robot_state 同时支持两种入参（与 gripper/joint_control 一致，按 semantic_flag 区分）：
- 直接调用：``{"observation": "snapshot"}`` 读取单项状态观测
- semantic 调用（semantic robot.get_state）：``{"semantic_flag": true}``，
  无必填参数，返回 semantic Observation（kind=robot.state，schema_version=2）。
"""

from __future__ import annotations

import logging
from datetime import datetime, timezone
from typing import Any, Callable, Mapping

from ..utils.capture_artifact import publish_rgb, publish_depth, rgb_exchange_root
from ..utils.utils_RobotObservation import _output, _snapshot_dict
from .base import AbilityTask

logger = logging.getLogger(__name__)


def _semantic_observation(
    kind: str,
    subject_ref: str | None,
    value: Mapping[str, Any],
    *,
    confidence: float | None = None,
    source: str = "galaxea-r1pro",
) -> dict[str, Any]:
    """构造 semantic Observation 兼容条目。"""

    return {
        "kind": kind,
        "schema_version": 2,
        "subject_ref": subject_ref,
        "source": source,
        "observed_at": datetime.now(timezone.utc).isoformat(),
        "confidence": confidence,
        "value": dict(value),
        "artifact_refs": [],
        "evidence_refs": [f"evidence://ability/{source}/{kind}"],
    }


_STATE_READERS: dict[str, Callable[[Any], Any]] = {}
_SENSOR_READERS: dict[str, Callable[[Any], Any]] = {}


def _register_readers() -> None:
    """延迟注册 state / sensor 读取器（避免 import 期构造 SDK 依赖）。"""

    if _STATE_READERS:
        return

    _STATE_READERS.update({
        "snapshot": lambda sdk: _snapshot_dict(sdk.state.snapshot()),
        "torso_status": lambda sdk: _output(sdk.state.get_torso_status()),
        "floating_base": lambda sdk: _output(sdk.state.get_floating_base()),
        "transformer_martix": lambda sdk: _output(
            sdk.state.get_transformer_martix(
                source_frame="map", target_frame="body",
            )
        ),
    })

    _SENSOR_READERS.update({
        "ee_pose_left": lambda sdk: _output(sdk.sensors.get_ee_pose("left")),
        "ee_pose_right": lambda sdk: _output(sdk.sensors.get_ee_pose("right")),
        "gripper_state_left": lambda sdk: _output(sdk.sensors.get_gripper_state("left")),
        "gripper_state_right": lambda sdk: _output(sdk.sensors.get_gripper_state("right")),
        "joint_state_left": lambda sdk: _output(sdk.sensors.get_joint_state("left")),
        "joint_state_right": lambda sdk: _output(sdk.sensors.get_joint_state("right")),
        "force_data": lambda sdk: _output(sdk.sensors.get_force_data()),
        "torso_positions": lambda sdk: _output(sdk.sensors.get_torso_positions()),
        "chassis_feedback": lambda sdk: _output(sdk.sensors.get_chassis_feedback()),
        "localization": lambda sdk: _output(sdk.sensors.get_localization()),
    })


def _read_one(
    sdk: Any,
    readers: dict[str, Callable[[Any], Any]],
    source: str,
    name: str,
) -> dict[str, Any]:
    """读取单个观测项，返回 observations 条目；未知项抛 ValueError。"""

    reader = readers.get(name)
    if reader is None:
        raise ValueError(f"未知观测项: {name}（可选: {list(readers)}）")
    try:
        data = reader(sdk)
    except Exception as exc:  # 单项读取失败以 error 形式返回，不阻塞执行
        if getattr(getattr(sdk, "profile", None), "options", {}).get("robot_type") == "lumos_mos2":
            raise  # Never register a failed MOS read as completed
        logger.warning("观测项 %s 读取失败: %s", name, exc)
        data = {"error": str(exc)}
    return {"source": source, "name": name, "data": data}


class GetRobotStateTask(AbilityTask):
    """机器人状态读取（taskType 0）。

    直接调用：按 observation 字段读取单项状态观测；
    semantic 调用（semantic_flag=True，robot.get_state）：无必填参数，
    返回 semantic robot.state 观测（robot_id/connected/mode/held_resources）。
    """

    name = "get_robot_state"
    summary = "读取机器人状态（semantic robot.get_state 返回 robot.state 观测；直接调用按 observation 读取单项）"
    task_type = 0

    def execute(self, input_data: Mapping[str, Any]) -> dict[str, Any]:

        _register_readers()
        semantic = input_data.get("semantic_flag") is True
        observation = "snapshot" if semantic else input_data.get("observation")

        if not observation:
            raise ValueError("observation 必须提供")

        mos = getattr(getattr(self.sdk, "profile", None), "options", {}).get("robot_type") == "lumos_mos2"
        if mos and observation in ("transform", "transformer_martix", "transformer_matrix"):
            params = {k:input_data[k] for k in ("point","stamp_ns","timeout","max_age_s") if k in input_data}
            if "pose" in input_data:
                params["input_pose"] = input_data["pose"]
            value = self.sdk.state.get_transform(input_data.get("source_frame","map"),
                                                 input_data.get("target_frame","body_link"), **params)
            item = dict(source="state",name=observation,data=value)
        elif mos and observation == "motion_status":
            item = dict(source="state",name=observation,data=self.sdk.state.get_motion_status())
        else:
            item = _read_one(self.sdk, _STATE_READERS, "state", observation)
        
        if observation == "snapshot" and "robot_id" in item["data"]:
            data = item["data"]
            if isinstance(data.get("timestamp"), datetime):
                data["timestamp"] = data["timestamp"].isoformat()
            source = "lumos-mos2" if self.sdk.profile.options.get("robot_type") == "lumos_mos2" else "galaxea-r1pro"
            obs = _semantic_observation("robot.state", data["robot_id"], data, confidence=1.0, source=source)
            if source == "lumos-mos2":
                obs["observed_at"] = data["timestamp"]
            if semantic:
                item = obs
            else:
                # Preserve the nested semantic envelope and expose the direct lookup key.
                item["data"] = dict(obs, robot_id=data["robot_id"])

        return {"status": "completed", "observations": [item]}

class GetSensorsStateTask(AbilityTask):
    """传感器数据单项读取（taskType 1）。"""

    name = "get_sensors_state"
    summary = "读取指定传感器观测项（末端位姿/夹爪/关节/力数据）"
    task_type = 1

    def execute(self, input_data: Mapping[str, Any]) -> dict[str, Any]:
        _register_readers()
        observation = input_data.get("observation")
        if not observation:
            raise ValueError("observation 必须提供")
        observation = str(observation)
        mos = getattr(getattr(self.sdk, "profile", None), "options", {}).get("robot_type") == "lumos_mos2"
        extra = {
            "camera_info": lambda: self.sdk.sensors.get_camera_info(input_data.get("sensor_id","BODY_CAMERA")),
            "localization_status": lambda: self.sdk.sensors.get_localization_status(),
            "force_status": lambda: self.sdk.sensors.get_force_status(),
            "force_diagnostics": lambda: self.sdk.sensors.get_force_diagnostics(input_data.get("samples",100)),
            "force_data": lambda: _output(self.sdk.sensors.get_force_data(input_data.get("axis","both"))),
            "joint_feedback": lambda: self.sdk.sensors.get_joint_feedback(),
            "arm_feedback": lambda: self.sdk.sensors.get_arm_feedback(),
        }
        if mos and observation in extra:
            item = dict(source="sensor",name=observation,data=extra[observation]())
        else:
            item = _read_one(self.sdk, _SENSOR_READERS, "sensor", observation)
        return {"status": "completed", "observations": [item]}


class CaptureRGBDTask(AbilityTask):
    """RGB-D 图像采集（taskType 2，借鉴参考骨架 _observation 的 CaptureRGBD）。"""

    name = "capture_rgbd"
    summary = "采集指定传感器 RGB 与深度图像"
    task_type = 2

    def execute(self, input_data: Mapping[str, Any]) -> dict[str, Any]:
        sensor_id = input_data.get("sensor_id")
        if not sensor_id:
            raise ValueError("sensor_id 必须提供")
        sensor_id = str(sensor_id)

        mos = getattr(getattr(self.sdk, "profile", None), "options", {}).get("robot_type") == "lumos_mos2"
        d457 = mos and sensor_id in ("body","body_camera","BODY_CAMERA","body_camera_link")
        axis = input_data.get("axis", "both" if d457 else "rgb")
        if axis not in ("rgb", "depth", "both"):
            raise ValueError("axis 必须为 rgb/depth 或 both")

        # Validate publication configuration before acquiring a frame.
        root = rgb_exchange_root() if axis in ("rgb", "both") else None
        observations = []
        candidates = []
        depth = None
        depth_root = (root or rgb_exchange_root()) if d457 else None
        if mos and (axis == "both" or d457):
            rgb, depth = self.sdk.sensors.capture_rgbd(sensor_id)
        elif root is not None:
            rgb = self.sdk.sensors.capture_rgb(sensor_id)
        if root is not None:
            candidate = publish_rgb(rgb, root)
            candidates.append(candidate)
            observation = _semantic_observation("sensor.frame", self.sdk.profile.robot_id, candidate)
            observation.update(
                source="sensor", name="rgb", sensor_id=rgb.sensor_id,
                encoding=rgb.encoding, frame_id=rgb.frame_id,
                observed_at=candidate["observed_at"], evidence_refs=[],
            )
            if d457:
                observation["camera_info"] = rgb.metadata["camera_info"]
                observation["stamp_ns"] = rgb.metadata["stamp_ns"]
            observations.append(observation)
        if axis in ("depth", "both"):
            if depth is None:
                depth = self.sdk.sensors.capture_depth(sensor_id)
            observations.append({
                "source": "sensor", "name": "depth",
                "sensor_id": depth.sensor_id, "encoding": depth.encoding,
                "frame_id": depth.frame_id,
            })
            if d457:
                candidate = publish_depth(depth,depth_root)
                candidates.append(candidate)
                observations[-1].update(value=candidate,observed_at=candidate["observed_at"],
                    stamp_ns=depth.metadata["stamp_ns"],camera_info=depth.metadata["camera_info"])
        return {"status": "completed", "observations": observations,
                "artifact_candidates": candidates, "artifact_refs": []}
