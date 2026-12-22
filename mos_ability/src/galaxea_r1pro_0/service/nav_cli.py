"""Offline preview by default. One explicit MOS action per invocation."""
import argparse
from dataclasses import replace
import json
import os
import time
from uuid import uuid4

from galaxea_r1pro import R1ProSDK, RobotProfile
from galaxea_r1pro.galaxea_r1pro_0.backends import create_backend
from .ability_service import R1ProAbilityService


def show(obj):
    print(json.dumps(obj, ensure_ascii=False, allow_nan=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("move_relative","execute_target"))
    parser.add_argument("--input", required=True, type=json.loads, help="JSON goal fields and optional timeout")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="read-only ROS preflight")
    mode.add_argument("--execute", action="store_true", help="send one real chassis goal")
    args = parser.parse_args()
    data = args.input
    if not isinstance(data, dict) or data.keys() & {"preview","execute","invocation_id"}:
        parser.error("Supply a goal object only. Use the mode flags to select execution.")
    role = "chassis_move" if args.task == "move_relative" else "navigationg"
    profile = RobotProfile.load(os.environ["ROBOT_PROFILE_PATH"])
    if profile.options.get("robot_type") != "lumos_mos2":
        parser.error("MOS 2.0 profile required")
    profile = replace(profile, options=dict(profile.options, navigation_control=args.execute))
    with R1ProSDK(profile, create_backend(profile)) as sdk:
        service = R1ProAbilityService(role, sdk)
        preview = service.invoke(args.task, dict(data, preview=True))
        if not (args.check or args.execute):
            show(preview)
            return 0
        sdk.connect()
        if args.check:
            show(sdk.preflight_navigation(args.task, data))
            return 0
        key = dict(invocation_id=str(uuid4()))
        try:
            result = service.invoke(args.task, dict(data, execute=True, **key))
            while result["status"] == "running":
                show(result)
                time.sleep(.5)
                result = service.invoke("GetExecution", key)
        except KeyboardInterrupt:
            if service.executions.find(key["invocation_id"]):
                show(service.invoke("StopExecution", key))
            return 130
        show(result)
        return 0 if result["status"] == "completed" else 1


if __name__ == "__main__":
    raise SystemExit(main())

