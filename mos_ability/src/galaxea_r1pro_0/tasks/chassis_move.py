from .base import AbilityTask


class MoveRelativeTask(AbilityTask):
    name = "move_relative"
    summary = "按起始车体坐标相对移动或原地旋转"
    task_type = 0

    def execute(self, input_data):
        key = input_data.get("invocation_id")
        if not isinstance(key, str) or not key.strip() or input_data.get("execute") is not True:
            raise ValueError("Explicit execute=True and invocation_id required")
        return self.sdk.chassis_move.move_relative(**input_data)
