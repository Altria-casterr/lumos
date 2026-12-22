"""P20 lift commands, in metres."""
from .base import AbilityTask


class SetBodyHeightTask(AbilityTask):
    name = "set_body_height"
    summary = "设置躯干绝对高度"
    task_type = 0

    def execute(self, input_data):
        key = input_data.get("invocation_id")
        if not isinstance(key, str) or not key.strip() or input_data.get("execute") is not True:
            raise ValueError("Explicit execute=True and invocation_id required")
        return getattr(self.sdk.torso, self.name)(**input_data)


class MoveBodyHeightTask(SetBodyHeightTask):
    name = "move_body_height"
    summary = "按实时高度相对升降"
    task_type = 1
