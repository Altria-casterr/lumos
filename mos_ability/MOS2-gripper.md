# MOS 2.0 夹爪控制

适用 P20、mos_sdk2 1.1.0 和 WSL 工程 /opt/lumos。默认 mos2-real.json 保持只读。

## 2026-12-16 真机验收

通过 R1ProAbilityService 的 gripper_controller 依次执行以下四项，每项一次，均由 GetExecution 返回 completed 和 target_reached=true。表中开度是稳定后通过本体关节反馈再次读取的值。

| 任务 | 左开度 | 右开度 | 发布至确认用时 |
| --- | ---: | ---: | ---: |
| 左侧全闭 | 0% | 100% | 0.449 秒 |
| 右侧全闭 | 0% | 0% | 0.458 秒 |
| 双侧全开 | 100% | 100% | 0.471 秒 |
| 双侧半开 | 50% | 50% | 0.309 秒 |

半开首次到位时左侧反馈为 50.053%，右侧为 50%，后续两次回读均为 50%。未测试带物抓取或夹持力。

## 开度与任务

| Ability 任务 | 输入 | SDK 方法 |
| --- | --- | --- |
| HandleSingleGripper | hand 取 left 或 right，position 为开度 | sdk.gripper.control_single_gripper(arm_side=..., position=...) |
| HandleBothGripper | left_position 和 right_position 分别指定 | sdk.gripper.control_both_gripper(left_position=..., right_position=...) |

开度取 0 到 100，0 全闭，50 半开，100 全开。单侧仅发布所选一侧。双侧共用一条执行记录，两个独立 ROS 话题依次各发一次，无法保证硬件同时启动或撤回已发的一侧。MOS 后端的两种 SDK 调用均返回一个 CommandHandle。

每侧使用 /sdk/gripper/left_cmd 或 /sdk/gripper/right_cmd，类型 std_msgs/msg/Float64，闭合比例等于 1 − 开度/100。话题不支持通过单次命令设置 speed、speed_rate 或 effort。反馈由 /real_robot/joint_states 中的 left_gripper_joint 和 right_gripper_joint 按 p20.gripper_rad 换算。本机左右从全开至全闭分别为 0 到 −1.5 rad 和 0 到 +1.5 rad。开度是标定行程的比例，不能据此确认抓取成功或推算夹持力。

## 只读预检

在 AF 目录加载 mos_ability/mos2-observation.env 并将 mos_sdk/src、mos_ability/src 加入 PYTHONPATH。可用以下代码检查目标序列化、订阅者、开度及静止状态。预检不创建夹爪发布器。

```python
import os
from galaxea_r1pro import RobotProfile, R1ProSDK
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService

profile = RobotProfile.load(os.environ["ROBOT_PROFILE_PATH"])
task = "HandleBothGripper"
params = dict(left_position=75, right_position=50, tol=5, timeout=10)
with R1ProSDK.open(profile) as sdk:
    service = R1ProAbilityService("gripper_controller", sdk)
    print(service.invoke(task, dict(params, preview=True)))
    print(sdk.preflight_gripper(task, params))
```

## 执行与反馈

执行会使夹爪运动。先确认指间无人、无夹碰风险，打开夹爪不会掉落物品，现场有人持急停值守。使用显式启用 gripper_control 的专用会话。arm_planning 只控制机械臂权限。夹爪命令与机械臂命令串行执行。以下函数沿用上面的导入和 profile，定义函数不会发出动作。

```python
import time
from uuid import uuid4
from dataclasses import replace

def run_gripper(profile, task, params):
    opts = dict(profile.options, gripper_control=True)
    with R1ProSDK.open(replace(profile, options=opts)) as sdk:
        service = R1ProAbilityService("gripper_controller", sdk)
        key = dict(invocation_id=uuid4().hex)
        record = service.invoke(task, dict(params, execute=True, **key))
        while record["status"] == "running":
            time.sleep(.1)
            record = service.invoke("GetExecution", key)
        return record
```

每个新动作使用唯一 invocation_id，同一服务实例中的重复 ID 只查询原任务。使用同一实例查询 GetExecution，直接用 SDK 时查询 sdk.command.get(handle.command_id)。保持连接直至拿到终态。运行中可从 feedback 查看进度，终态查看 result.grippers 的 left 或 right 字段。

| 字段 | 含义 |
| --- | --- |
| target_percent、opening_percent | 目标开度和实测开度 |
| error_percent、position_rad | 绝对误差（百分点）和原始反馈角度 |
| reached、stamp | 单侧稳定到位标志、机器人反馈时间戳 |
| result.published、result.target_reached | 已调用发布的侧别、全部请求侧的到位标志 |

tol 默认 5 个百分点，timeout 默认 10 秒，loop_period 默认 0.1 秒用于反馈上报。发布后每侧至少需要 3 个新时间戳样本，连续满足误差要求至少 0.1 秒，且窗口内开度变化不超过 1 个百分点。全体到位才返回 completed。超时返回 failed 并保留最后反馈。失联、部分发布或发出后中断监测会返回 interrupted 或 SDK unknown。若夹爪在发布前已经处于目标位置，稳定回读只能说明当前开度符合目标。

厂家话题没有动作回执和可验证的撤销接口。StopExecution 在发布前可取消，发布后只能中断监测。超时和中断都不能证明夹爪已停，须检查实物及本体状态。程序不会自动重发。
