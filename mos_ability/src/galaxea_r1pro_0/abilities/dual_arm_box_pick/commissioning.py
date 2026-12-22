"""Interactive step-by-step real-robot commissioning runner for dual_arm_box_pick.

Requires explicit operator confirmation before every stage, prints pre-flight
targets, live tracking errors, and post-step per-axis TCP error, joint-limit
margins, and motor efforts so failures can be localized immediately.
"""
from __future__ import annotations

from dataclasses import replace
import json
import math
import os
from pathlib import Path
import time
from typing import Any, Callable, Mapping
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .geometry import SIDES
from .kinematics import DEFAULT_START_JOINTS, P20


def pose_dict(pos: list[float], quat_xyzw: list[float]) -> dict[str, float]:
    return {
        "target_x": float(pos[0]),
        "target_y": float(pos[1]),
        "target_z": float(pos[2]),
        "x": float(quat_xyzw[0]),
        "y": float(quat_xyzw[1]),
        "z": float(quat_xyzw[2]),
        "w": float(quat_xyzw[3]),
    }


def midpoint(pa: list[float], pb: list[float]) -> list[float]:
    return [(float(a) + float(b)) / 2.0 for a, b in zip(pa, pb)]


def pose_delta(actual_pos: list[float], actual_quat: list[float],
               target_pos: list[float], target_quat: list[float]) -> dict[str, Any]:
    diff = [float(a - t) for a, t in zip(actual_pos, target_pos)]
    norm_m = float(math.sqrt(sum(v * v for v in diff)))
    ra = Rot.from_quat(actual_quat).as_matrix()
    rt = Rot.from_quat(target_quat).as_matrix()
    rot_rad = float(Rot.from_matrix(ra.T @ rt).magnitude())
    return {
        "dxyz_mm": [round(v * 1000.0, 2) for v in diff],
        "pos_err_mm": round(norm_m * 1000.0, 2),
        "rot_err_deg": round(math.degrees(rot_rad), 2),
        "rot_err_rad": round(rot_rad, 4),
    }


def joint_limit_margins(model: P20, joints_by_side: Mapping[str, list[float]]) -> dict[str, dict[str, Any]]:
    """Compute distance (rad) to P20 hard/soft limits for every arm joint."""
    report: dict[str, dict[str, Any]] = {}
    for side in SIDES:
        q = np.asarray(joints_by_side[side], dtype=float)
        lo, hi = model.bounds[side]
        soft_lo, soft_hi = model._soft_limits(side)
        hard_margins = np.minimum(q - lo, hi - q)
        soft_margins = np.minimum(q - soft_lo, soft_hi - q)
        idx = int(np.argmin(soft_margins))
        joint_name = model.chains[side][idx][0]
        report[side] = {
            "min_hard_margin_rad": round(float(hard_margins[idx]), 4),
            "min_soft_margin_rad": round(float(soft_margins[idx]), 4),
            "tightest_joint": joint_name,
            "tightest_value_rad": round(float(q[idx]), 4),
        }
    return report


def build_pick_stages(
    report: Mapping[str, Any],
    *,
    approach_speed: float = 0.05,
    grasp_speed: float = 0.04,
    split_pre: bool = True,
    include_gripper: bool = True,
    gripper_close_percent: float = 0.0,
    gripper_tol: float = 70.0,
    gripper_timeout: float = 5.0,
) -> list[dict[str, Any]]:
    """Build ordered interactive execution stages from a dual_arm_box_pick report."""
    plan = report.get("plan")
    if not plan:
        raise ValueError("Report contains no valid box plan")
    approach = plan.get("approach")
    if not approach or approach.get("mode") != "cartesian_plan":
        raise ValueError("Expected cartesian_plan Option-B approach in report")
    orient = report["orientation_xyzw"]
    wps = {w["name"]: w for w in approach["waypoints"]}
    for required in ("approach_y", "approach_z", "pre"):
        if required not in wps:
            raise ValueError(f"Missing approach waypoint: {required}")

    wy, wz, wpre = wps["approach_y"], wps["approach_z"], wps["pre"]
    pts = plan["points"]

    stages: list[dict[str, Any]] = []
    if include_gripper:
        stages.append({
            "name": "open_grippers",
            "role": "gripper_controller",
            "task": "HandleBothGripper",
            "description": "确保双爪完全张开至 100%",
            "params": {"left_position": 100.0, "right_position": 100.0, "tol": 5.0, "timeout": 8.0},
            "skip_if_open_gte": 95.0,
        })

    def cart(name: str, desc: str, p_l: list[float], p_r: list[float], rate: float,
             expected_joints: Mapping[str, list[float]] | None = None) -> dict[str, Any]:
        return {
            "name": name,
            "role": "joint_eef_pose_control",
            "task": "control_both_arm",
            "description": desc,
            "params": {
                "frame_id": "body_link",
                "left_target_pose": pose_dict(p_l, orient["left"]),
                "right_target_pose": pose_dict(p_r, orient["right"]),
                "speed_rate": float(rate),
            },
            "target_tcp": {
                "left": {"position": list(p_l), "orientation_xyzw": list(orient["left"])},
                "right": {"position": list(p_r), "orientation_xyzw": list(orient["right"])},
            },
            "expected_joints": dict(expected_joints) if expected_joints else None,
        }

    stages.append(cart(
        "approach_y", "段1(Y): 沿 Y 移至 pre.y 并调平抓取朝向（触发 mode 3→4）",
        wy["left"]["position"], wy["right"]["position"], approach_speed, wy.get("joints")))
    stages.append(cart(
        "approach_z", f"段2(Z): 保持姿态不变，纯垂直抬升至 z={wz['left']['position'][2]:.3f} m",
        wz["left"]["position"], wz["right"]["position"], approach_speed, wz.get("joints")))
    if split_pre:
        stages.append(cart(
            "pre_mid", "段3a(X+Z中点): 高位前推至 approach_z→pre 中点（防止单段超 18s）",
            midpoint(wz["left"]["position"], wpre["left"]["position"]),
            midpoint(wz["right"]["position"], wpre["right"]["position"]),
            approach_speed))
    stages.append(cart(
        "pre", "段3b(X+Z): 高位到达预抓取点 pre",
        wpre["left"]["position"], wpre["right"]["position"], approach_speed, wpre.get("joints")))
    stages.append(cart(
        "lower", "段4(下探): 在箱沿外侧垂直下降 60 mm 到 lower",
        pts["left"]["lower"], pts["right"]["lower"], approach_speed))
    stages.append(cart(
        "grasp", "段5(内收): 水平内收 60 mm 贴合箱沿到 grasp",
        pts["left"]["grasp"], pts["right"]["grasp"], grasp_speed))

    if include_gripper:
        stages.append({
            "name": "close_grippers",
            "role": "gripper_controller",
            "task": "HandleBothGripper",
            "description": f"段6(闭爪): 双爪闭合至 {gripper_close_percent:.0f}%（容差 {gripper_tol:.0f}%）",
            "params": {
                "left_position": float(gripper_close_percent),
                "right_position": float(gripper_close_percent),
                "tol": float(gripper_tol),
                "timeout": float(gripper_timeout),
            },
        })

    stages.append(cart(
        "lift", "段7(抬升): 垂直上抬 100 mm 到 lift",
        pts["left"]["lift"], pts["right"]["lift"], grasp_speed))
    return stages


def build_retreat_stages(
    report: Mapping[str, Any],
    *,
    approach_speed: float = 0.05,
    start_joints: Mapping[str, list[float]] | None = None,
) -> list[dict[str, Any]]:
    """Build safe reverse retreat sequence: pre -> pre_mid -> approach_z -> approach_y -> start_joints."""
    plan = report["plan"]
    orient = report["orientation_xyzw"]
    wps = {w["name"]: w for w in plan["approach"]["waypoints"]}
    wy, wz, wpre = wps["approach_y"], wps["approach_z"], wps["pre"]
    pts = plan["points"]
    home = start_joints or {s: list(DEFAULT_START_JOINTS[s]) for s in SIDES}

    def cart(name: str, desc: str, p_l: list[float], p_r: list[float]) -> dict[str, Any]:
        return {
            "name": name,
            "role": "joint_eef_pose_control",
            "task": "control_both_arm",
            "description": desc,
            "params": {
                "frame_id": "body_link",
                "left_target_pose": pose_dict(p_l, orient["left"]),
                "right_target_pose": pose_dict(p_r, orient["right"]),
                "speed_rate": float(approach_speed),
            },
            "target_tcp": {
                "left": {"position": list(p_l), "orientation_xyzw": list(orient["left"])},
                "right": {"position": list(p_r), "orientation_xyzw": list(orient["right"])},
            },
        }

    return [
        cart("retreat_lower", "撤回1: 水平外撤至 lower（脱离箱沿）", pts["left"]["lower"], pts["right"]["lower"]),
        cart("retreat_pre", "撤回2: 垂直抬高至 pre", wpre["left"]["position"], wpre["right"]["position"]),
        cart("retreat_pre_mid", "撤回3: 高位后退至 pre_mid",
             midpoint(wz["left"]["position"], wpre["left"]["position"]),
             midpoint(wz["right"]["position"], wpre["right"]["position"])),
        cart("retreat_approach_z", "撤回4: 退回安全高位 approach_z", wz["left"]["position"], wz["right"]["position"]),
        cart("retreat_approach_y", "撤回5: 垂直降至 approach_y", wy["left"]["position"], wy["right"]["position"]),
        {
            "name": "retreat_start_joints",
            "role": "joint_control",
            "task": "control_both_arms_joint",
            "description": "撤回6: 切回 joint_plan 回到标准起始关节位",
            "params": {
                "semantic_flag": True,
                "left_positions": list(home["left"]),
                "right_positions": list(home["right"]),
                "speed_rate": float(approach_speed),
            },
        },
    ]


def _read_diagnostics(sdk, model: P20) -> dict[str, Any]:
    from ...tasks.robot_observation import GetRobotStateTask, GetSensorsStateTask

    motion = GetRobotStateTask(sdk).execute({"observation": "motion_status"})["observations"][0]["data"]
    fb = GetSensorsStateTask(sdk).execute({"observation": "arm_feedback"})["observations"][0]["data"]
    q_all = fb["joints"]["positions_rad"]
    eff_all = fb["joints"].get("efforts_nm") or []
    joints_by_side = {"left": list(q_all[:7]), "right": list(q_all[7:])}
    efforts_by_side = (
        {"left": [round(float(x), 2) for x in eff_all[:7]],
         "right": [round(float(x), 2) for x in eff_all[7:]]}
        if len(eff_all) == 14 else {}
    )
    return {
        "mode_id": motion["mode_id"],
        "mode": motion["mode"],
        "stationary": motion["stationary"],
        "stopped": motion["stopped"],
        "soft_stop_state": motion["soft_stop_state"],
        "collision_detected": motion["collision_detected"],
        "motor_errors_nonzero": [i for i, e in enumerate(motion["motor_errors"]) if e],
        "plan": motion["plan"],
        "tcp": fb["tcp"],
        "joints": joints_by_side,
        "efforts_nm": efforts_by_side,
        "grippers": fb["gripper_opening_percent"],
        "joint_margins": joint_limit_margins(model, joints_by_side),
    }


def _print_diag(diag: dict[str, Any], target_tcp: Mapping[str, Any] | None = None, prefix: str = "[DIAG]") -> None:
    print(f"{prefix} mode={diag['mode']}({diag['mode_id']}) stationary={diag['stationary']} "
          f"stopped={diag['stopped']} soft_stop={diag['soft_stop_state']} "
          f"collision={diag['collision_detected']} motor_err={diag['motor_errors_nonzero']}", flush=True)
    p = diag["plan"]
    print(f"{prefix} planner seq={p.get('sequence')} finished={p.get('finished')} "
          f"ref_finished={p.get('reference_finished')} reached={p.get('target_reached')} "
          f"err_code={p.get('error_code')} reject={p.get('plan_cmd_reject_code')} "
          f"pos_err={p.get('position_error_m')} rot_err={p.get('rotation_error_rad')}", flush=True)
    print(f"{prefix} grippers left={diag['grippers']['left']}% right={diag['grippers']['right']}%", flush=True)
    for side in SIDES:
        tcp = diag["tcp"][side]
        m = diag["joint_margins"][side]
        line = (f"{prefix} {side:5s} tcp={[round(x, 4) for x in tcp['position']]} | "
                f"tightest={m['tightest_joint']}({m['tightest_value_rad']} rad, "
                f"soft_margin={m['min_soft_margin_rad']} rad)")
        if target_tcp:
            d = pose_delta(tcp["position"], tcp["orientation"],
                           target_tcp[side]["position"], target_tcp[side]["orientation_xyzw"])
            line += f" | vs_target dxyz_mm={d['dxyz_mm']} norm={d['pos_err_mm']}mm rot={d['rot_err_deg']}deg"
        print(line, flush=True)
        if side in diag["efforts_nm"]:
            print(f"{prefix} {side:5s} efforts_nm={diag['efforts_nm'][side]}", flush=True)


def run_interactive_session(
    report: Mapping[str, Any],
    *,
    profile_path: str,
    execute: bool = False,
    auto_confirm: bool = False,
    approach_speed: float = 0.05,
    grasp_speed: float = 0.04,
    split_pre: bool = True,
    include_gripper: bool = True,
    gripper_close_percent: float = 0.0,
    gripper_tol: float = 70.0,
    retreat_only: bool = False,
    input_fn: Callable[[str], str] = input,
) -> int:
    """Run step-by-step confirmed commissioning over MOS2 SDK & AbilityService."""
    from galaxea_r1pro import R1ProSDK, RobotProfile
    from ...service.ability_service import R1ProAbilityService

    model = P20()
    stages = (
        build_retreat_stages(report, approach_speed=approach_speed)
        if retreat_only
        else build_pick_stages(
            report,
            approach_speed=approach_speed,
            grasp_speed=grasp_speed,
            split_pre=split_pre,
            include_gripper=include_gripper,
            gripper_close_percent=gripper_close_percent,
            gripper_tol=gripper_tol,
        )
    )

    mode_label = (
        "真机自动低速执行模式" if (execute and auto_confirm)
        else "真机执行模式" if execute
        else "只读预检模式 --dry-run"
    )
    print(f"\n=== MOS2 方案 B 逐段联调 ({mode_label}) ===", flush=True)
    plan = report["plan"]
    print(f"目标灰箱中心(body_link): {[round(x, 4) for x in plan['center']]} | "
          f"center_height_mm={plan['center_height_mm']} | warnings={plan.get('warnings')}", flush=True)
    if report.get("artifacts"):
        print(f"预览产物目录: {report['artifacts']}", flush=True)
    print(f"共 {len(stages)} 个阶段: {[s['name'] for s in stages]}\n", flush=True)

    base_profile = RobotProfile.load(profile_path)
    if execute:
        profile = replace(base_profile, options=dict(
            base_profile.options,
            arm_planning=True,
            gripper_control=True,
            allow_mode_switch=True,
        ))
    else:
        profile = base_profile

    with R1ProSDK.open(profile, "DualArmBoxPick.Commissioning") as sdk:
        services = {
            "joint_control": R1ProAbilityService("joint_control", sdk),
            "joint_eef_pose_control": R1ProAbilityService("joint_eef_pose_control", sdk),
            "gripper_controller": R1ProAbilityService("gripper_controller", sdk),
        }

        def execute_queue(queue: list[dict[str, Any]]) -> int:
            for idx, stage in enumerate(queue, 1):
                print(f"\n------------------------------------------------------------", flush=True)
                print(f"[{idx}/{len(queue)}] 阶段: {stage['name']} | {stage['description']}", flush=True)
                diag_before = _read_diagnostics(sdk, model)
                _print_diag(diag_before, stage.get("target_tcp"), prefix="[BEFORE]")

                if diag_before["stopped"] or diag_before["soft_stop_state"] or diag_before["collision_detected"]:
                    print("[HALT] 检测到急停/软停/碰撞状态，禁止继续下发！请先现场检查并恢复控制器。", flush=True)
                    return 2

                skip_thresh = stage.get("skip_if_open_gte")
                if skip_thresh is not None:
                    gl, gr = diag_before["grippers"]["left"], diag_before["grippers"]["right"]
                    if gl >= skip_thresh and gr >= skip_thresh:
                        print(f"[SKIP] 双爪已张开 (left={gl}%, right={gr}%)，自动跳过。", flush=True)
                        continue

                # Run read-only preflight before asking operator
                preflight_ok = False
                try:
                    if stage["role"] == "gripper_controller":
                        pre_res = sdk.preflight_gripper(stage["task"], dict(stage["params"]))
                    else:
                        pre_res = sdk.preflight_arm(stage["task"], dict(stage["params"]))
                    print(f"[PREFLIGHT] OK: state={pre_res.get('state')} "
                          f"mode={pre_res.get('mode')}->{pre_res.get('required_mode')}", flush=True)
                    preflight_ok = True
                except Exception as exc:
                    print(f"[PREFLIGHT] FAILED: {exc}", flush=True)

                if not execute:
                    print("[DRY-RUN] 未传 --execute，仅完成只读预检，不发送运动命令。", flush=True)
                    continue

                if auto_confirm:
                    if not preflight_ok:
                        print(f"[HALT] 自动模式下阶段 {stage['name']} preflight 失败，停止执行。", flush=True)
                        return 2
                    print(f"[AUTO] 自动低速执行 [{stage['name']}] ...", flush=True)
                else:
                    while True:
                        ans = input_fn(
                            f">>> 确认执行 [{stage['name']}]？(y/Enter=执行, s=跳过, r=进入安全撤回序列, q=退出): "
                        ).strip().lower()
                        if ans in ("", "y", "yes", "s", "skip", "r", "retreat", "q", "quit"):
                            break
                        print("请输入 y/Enter、s、r 或 q。", flush=True)

                    if ans in ("q", "quit"):
                        print("[EXIT] 操作员主动退出。", flush=True)
                        return 0
                    if ans in ("s", "skip"):
                        print(f"[SKIP] 跳过阶段 {stage['name']}。", flush=True)
                        continue
                    if ans in ("r", "retreat"):
                        if retreat_only:
                            print("[INFO] 已处于撤回序列中。", flush=True)
                            continue
                        print("[RETREAT] 切换至人工确认撤回序列...", flush=True)
                        return execute_queue(build_retreat_stages(report, approach_speed=approach_speed))

                key = uuid4().hex
                t0 = time.monotonic()
                last_log = 0.0
                svc = services[stage["role"]]
                rec = svc.invoke(stage["task"], dict(stage["params"], execute=True, invocation_id=key))
                try:
                    while rec.get("status") == "running":
                        time.sleep(0.25)
                        rec = svc.invoke("GetExecution", {"invocation_id": key})
                        now = time.monotonic()
                        if now - last_log >= 1.0:
                            fb_list = rec.get("feedback") or []
                            latest = fb_list[-1] if fb_list else {}
                            errs = latest.get("errors") or latest.get("grippers")
                            print(f"[TRACK] {stage['name']} t={now - t0:4.1f}s phase={rec.get('phase')} "
                                  f"metrics={errs}", flush=True)
                            last_log = now
                except KeyboardInterrupt:
                    print(f"\n[INT] 收到 Ctrl+C，正在请求停止 {stage['name']} ...", flush=True)
                    stop_rec = svc.invoke("StopExecution", {"invocation_id": key, "reason": "operator Ctrl+C"})
                    print(f"[STOP] status={stop_rec.get('status')} error={stop_rec.get('error')}", flush=True)
                    return 130

                dt = time.monotonic() - t0
                status = rec.get("status")
                print(f"[RESULT] {stage['name']}: status={status} elapsed={dt:.2f}s error={rec.get('error')}",
                      flush=True)
                if stage["role"] == "gripper_controller":
                    print("[GRIP]", json.dumps((rec.get("result") or {}).get("grippers"), ensure_ascii=False),
                          flush=True)
                diag_after = _read_diagnostics(sdk, model)
                _print_diag(diag_after, stage.get("target_tcp"), prefix="[AFTER]")

                if status == "unknown":
                    print("[HALT] 命令结果未知 (unknown)，禁止继续派发！请现场检查硬件与厂家状态。", flush=True)
                    return 3
                if status != "completed":
                    print(f"[FAIL] 阶段 {stage['name']} 未完成，停止自动推进。", flush=True)
                    if auto_confirm:
                        return 1
                    ans2 = input_fn(
                        ">>> 本步失败。输入 r 进入逐段人工确认撤回，或按 Enter/q 退出检查: "
                    ).strip().lower()
                    if ans2 in ("r", "retreat") and not retreat_only:
                        return execute_queue(build_retreat_stages(report, approach_speed=approach_speed))
                    return 1
            print("\n=== 全部阶段处理结束 ===", flush=True)
            return 0

        return execute_queue(stages)


def _latest_report() -> Path:
    root = Path(os.environ.get("SEMANTIC_ABILITY_ARTIFACT_ROOT", Path.home() / ".cache/mos2-observation"))
    base = root / "box_pick"
    reports = sorted(base.glob("*/report.json"), key=lambda p: p.stat().st_mtime, reverse=True)
    if not reports:
        raise SystemExit(f"未找到历史 report.json（目录：{base}），请传 --center-height-mm 重新采集或指定 --report")
    return reports[0]


def main(argv: list[str] | None = None) -> int:
    import argparse
    from galaxea_r1pro import R1ProSDK, RobotProfile
    from ...service.ability_service import R1ProAbilityService
    from ...service.models import ModelProfileRegistry

    p = argparse.ArgumentParser(
        prog="mos2-box-exec",
        description="MOS2 双臂抓箱方案 B 逐段人工确认联调脚本（默认仅只读预检，加 --execute 才下发真机运动）",
    )
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--center-height-mm", type=float, help="现场重新采集并规划的目标箱心离地高度（毫米）")
    src.add_argument("--report", type=Path, help="复用已有只读预览生成的 report.json 路径")
    src.add_argument("--latest-report", action="store_true", help="复用最近一次生成的 box_pick report.json")

    p.add_argument("--side-clearance-m", type=float, default=0.70, help="重新规划时的侧向净空半宽（米，默认 0.70）")
    p.add_argument("--execute", action="store_true", help="显式授权向真机下发低速动作（默认每阶段需人工确认，加 --yes 自动连续执行）")
    p.add_argument("-y", "--yes", action="store_true", help="配合 --execute 使用：跳过逐段确认提示，全自动低速连续执行")
    p.add_argument("--retreat", action="store_true", help="仅运行逐段人工确认的安全撤回序列（回到起始位）")
    p.add_argument("--approach-speed", type=float, default=0.05, help="进近与下探倍率（默认 0.05）")
    p.add_argument("--grasp-speed", type=float, default=0.04, help="内收与抬升倍率（默认 0.04）")
    p.add_argument("--no-split-pre", action="store_true", help="不拆分 approach_z -> pre 中点")
    p.add_argument("--no-gripper", action="store_true", help="跳过夹爪张开/闭合阶段，仅联调双臂轨迹")
    p.add_argument("--gripper-close", type=float, default=0.0, help="闭爪目标开度百分比（默认 0）")
    p.add_argument("--gripper-tol", type=float, default=70.0, help="闭爪到位容差百分比（默认 70，适配夹紧箱壁）")
    args = p.parse_args(argv)

    profile_path = os.environ["ROBOT_PROFILE_PATH"]
    if args.center_height_mm is not None:
        profile = RobotProfile.load(profile_path)
        models = ModelProfileRegistry.load(os.environ["MODEL_REGISTRY_PATH"])
        print(f"[PLAN] 正在用只读会话采集并规划 (center_height_mm={args.center_height_mm}, "
              f"side_clearance_m={args.side_clearance_m})...", flush=True)
        with R1ProSDK.open(profile, "DualArmBoxPick.PlanBeforeExec") as sdk:
            service = R1ProAbilityService("dual_arm_box_pick", sdk, models=models)
            try:
                rec = service.invoke("plan_nearest_gray_box", {
                    "center_height_mm": args.center_height_mm,
                    "side_clearance_m": args.side_clearance_m,
                })
                report = rec["result"]["result"]
            finally:
                service.close()
        checks = report.get("checks", {})
        app = checks.get("approach", {})
        print(f"[PLAN] Offline IK={checks.get('status')} | Approach={app.get('status')} | "
              f"warnings={report.get('plan', {}).get('warnings')}", flush=True)
        if not report.get("plan"):
            return 2
        if checks.get("status") != "sampled_ik_passed" or app.get("status") != "approach_passed":
            print("[PLAN] 离线预检未通过，拒绝进入执行阶段。", flush=True)
            return 2
    else:
        path = _latest_report() if args.latest_report else args.report
        print(f"[PLAN] 加载已有预览报告: {path}", flush=True)
        report = json.loads(path.read_text(encoding="utf-8"))

    return run_interactive_session(
        report,
        profile_path=profile_path,
        execute=args.execute,
        auto_confirm=args.yes,
        approach_speed=args.approach_speed,
        grasp_speed=args.grasp_speed,
        split_pre=not args.no_split_pre,
        include_gripper=not args.no_gripper,
        gripper_close_percent=args.gripper_close,
        gripper_tol=args.gripper_tol,
        retreat_only=args.retreat,
    )


if __name__ == "__main__":
    raise SystemExit(main())
