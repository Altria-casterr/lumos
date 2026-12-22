from .base import AbilityTask


class ExecuteTargetTask(AbilityTask):
    name = "execute_target"
    summary = "按当前地图中的目标名称导航"
    task_type = 0

    def execute(self, input_data):
        key = input_data.get("invocation_id")
        if not isinstance(key, str) or not key.strip() or input_data.get("execute") is not True:
            raise ValueError("Explicit execute=True and invocation_id required")
        return self.sdk.navigationg.execute_target(**input_data)


class NavigateToPoseTask(AbilityTask):
    name = "navigate_to_pose"
    summary = "按地图坐标 (x, y, yaw) 通过 /goal_pose 定点导航并复核精度"
    task_type = 1

    def execute(self, input_data):
        key = input_data.get("invocation_id")
        if not isinstance(key, str) or not key.strip() or input_data.get("execute") is not True:
            raise ValueError("Explicit execute=True and invocation_id required")
        return self.sdk.navigationg.navigate_to_pose(**input_data)
