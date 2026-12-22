"""Combine the existing D457/YOLO and observation tasks. Preview only."""
from pathlib import Path
import json
import os
from .base import AbilityTask
from .robot_observation import GetRobotStateTask, GetSensorsStateTask
from .yolo_detect import capture_scene, _public_object
from ..abilities.yolo_detect.handler import ObjectPerceptionHandler
from ..abilities.dual_arm_box_pick.geometry import geometry, select, check_rims, lower_box_zone, SIDES


class PlanNearestBoxTask(AbilityTask):
    name, task_type = "plan_nearest_gray_box", 0
    summary = "只读生成最近灰箱的双臂抓取点、投影及离线逆解检查"

    def execute(self, input_data):
        allowed = {"invocation_id", "center_height_mm", "dry_run", "side_clearance_m"}
        if set(input_data) - allowed or input_data.get("dry_run", True) is not True:
            raise ValueError("Only read-only dry_run is implemented")
        height = input_data.get("center_height_mm")
        if type(height) not in (int, float) or not 120 <= height <= 3000:
            raise ValueError("Provide center_height_mm in mm")
        side_clearance = input_data.get("side_clearance_m", 0.70)
        if type(side_clearance) not in (int, float) or not 0.35 <= side_clearance <= 2.0:
            raise ValueError("Provide side_clearance_m in [0.35, 2.0]")
        opts = self.sdk.profile.options
        if opts.get("robot_type") != "lumos_mos2" or any(opts.get(k) for k in (
                "gripper_control", "arm_planning", "left_joint_steps", "right_cartesian_steps")):
            raise ValueError("Use a read-only MOS profile")
        import cv2
        from ..abilities.dual_arm_box_pick.kinematics import (
            P20, orientation, Rot, DEFAULT_MIN_HAND_SEPARATION_M)
        from ..abilities.dual_arm_box_pick.render import overlay

        state, sensors = GetRobotStateTask(self.sdk), GetSensorsStateTask(self.sdk)
        def read(task, name):
            return task.execute(dict(observation=name))["observations"][0]["data"]

        model = P20()
        before = read(state, "floating_base")
        self.handler = ObjectPerceptionHandler(self.sdk, self.models)
        try:
            _, rgb, depth, geo, clouds, objects = capture_scene(self, dict(
                sensor_id="BODY_CAMERA", robot_frame="body_link", gray_box_only=True, top_k=300,
                max_points=0))
        finally:
            self.handler.close()
            self.handler = None
        base = read(state, "floating_base")
        feedback = read(sensors, "arm_feedback")
        info = rgb.metadata["camera_info"]
        stamp = rgb.metadata["stamp_ns"]
        if not before["stamp_ns"] <= stamp <= base["stamp_ns"]:
            raise ValueError("Image timestamp outside observation window")
        if (not feedback["stationary"] or abs(before["matrix"][2][3] - base["matrix"][2][3]) > .002
                or abs(base["matrix"][2][3] - model.base_z(feedback["torso"]["body_joint_m"])) > .002):
            raise ValueError("Unstable or inconsistent robot state")
        if geo.metadata()["robot_frame"] != "body_link" or geo.metadata()["stamp_ns"] != stamp:
            raise ValueError("Unexpected cloud frame or timestamp")
        rows = select([dict(_public_object(c), box_xyxy=list(objects[c["index"]].box_xyxy)) for c in clouds])
        missing = sorted({i for i, o in enumerate(objects) if o.class_name == "gray_box"}
                         - {r["index"] for r in rows})
        result = dict(dry_run=True, executable=False, frame="body_link", stamp_ns=stamp,
                      candidates=rows, missing_depth_indices=missing, camera_info=info,
                      base=base, arm_stamp_ns=feedback["stamp_ns"], status="no_valid_gray_box",
                      torso=feedback["torso"], center_height_mm=height, selection="nearest_valid_body_xy",
                      ground_in_base_m=model.ground)
        if rows:
            plan = geometry(rows[0], height, base, model.ground)
            selected = next(c for c in clouds if c["index"] == rows[0]["index"])
            check_rims(plan, selected["points_robot"])
            lower_box = lower_box_zone(plan, rows, selected_index=rows[0]["index"])
            plan["lower_box_zone"] = lower_box
            plan["side_clearance_m"] = float(side_clearance)
            plan["symmetric_points"] = plan["points"]
            plan["points"], tcp_comp = model.compensate_points(plan["symmetric_points"])
            plan["tcp_compensation"] = tcp_comp
            if lower_box["protruding_lower_box"]:
                plan["warnings"].append("protruding_lower_box_detected")
            if missing:
                plan["warnings"].append("some_boxes_without_depth")
            if feedback["stopped"] or feedback["soft_stop_state"] or feedback["collision_detected"]:
                plan["warnings"].append("controller_not_ready")
            fk_check = model.reference(feedback, base)
            z_offsets = {s: tcp_comp["body_offset_m"][s][2] for s in SIDES}
            checks = model.evaluate(plan["points"], lower_box=lower_box,
                                    side_clearance_m=float(side_clearance),
                                    min_hand_separation_m=DEFAULT_MIN_HAND_SEPARATION_M,
                                    include_approach=True, z_offsets=z_offsets)
            approach = checks.get("approach")
            if approach is not None:
                plan["approach"] = {k: approach[k] for k in (
                    "status", "mode", "strategy", "frame_id", "z_ceiling_m",
                    "default_start_joints", "waypoints", "min_self_gap_m",
                    "min_hand_separation_m", "hand_separation_limit_m",
                    "min_lower_box_gap_m", "max_abs_y_m", "side_clearance_m",
                    "max_step_rad") if k in approach}
                if approach["status"] != "approach_passed":
                    plan["warnings"].append("approach_" + approach["status"])
            elif checks["status"] != "sampled_ik_passed":
                plan["warnings"].append(checks["status"])
            mask = objects[rows[0]["index"]].mask
            image = overlay(rgb.data, mask, info, dict(plan, points=plan["symmetric_points"]), rows)
            result.update(status="preview", plan=plan, fk_check=fk_check,
                          orientation_xyzw={k: Rot.from_matrix(orientation(k)).as_quat(canonical=True).tolist()
                                            for k in SIDES},
                          checks=checks,
                          unchecked=["physical_tool_axes", "unmodeled_environment_obstacles",
                                     "actual_contact", "load_holding"])
        root = Path(os.environ.get("SEMANTIC_ABILITY_ARTIFACT_ROOT", Path.home()/".cache/mos2-observation"))
        dest = root/"box_pick"/str(stamp)
        dest.mkdir(parents=True, exist_ok=False)
        result["artifacts"] = str(dest)
        if not cv2.imwrite(str(dest/"rgb.png"), rgb.data) or not cv2.imwrite(str(dest/"depth.png"), depth.data):
            raise OSError("Could not write RGB-D pair")
        if rows and not cv2.imwrite(str(dest/"preview.png"), image):
            raise OSError("Could not write projection")
        (dest/"report.json").write_text(json.dumps(result, indent=2, allow_nan=False))
        return {"status": "completed", "result": result}
