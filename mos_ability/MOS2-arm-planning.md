# MOS 2.0 第四阶段 · 机械臂规划与相机采集

适用 WSL 工作区 /opt/lumos，机器人 mos2-example，P20，mos_sdk2 1.1.0。入口仍为 galaxea_r1pro.R1ProSDK。普通 mos2-real.json 保持只读。第四阶段仅覆盖关节规划、绝对末端规划和命令管理。

## 三种检查

- `sdk.preview(task, data)` 只转换并序列化厂家目标。成功不表示目标在可达范围内。
- `sdk.preflight_arm(task, data)` 检查参数格式、起点、保持侧目标、ROS Action 服务、静止状态和反馈新鲜度，返回当前 mode 与 required_mode。不会切换模式或下发目标。两者不同时需要另外处理模式。预检通过不代表 MOS 会接受所给倍率和位姿，也不检查现场障碍物或整条路径的碰撞风险。
- `./mos_ability/mos2-check` 检查实际观测及六种预览。相机数据只临时保存。诊断退出码非零时查看 errors。

### 可直接运行的只读例子

```bash
cd /opt/lumos
source mos_ability/mos2-observation.env
export PYTHONPATH="$PWD/mos_sdk/src:$PWD/mos_ability/src"
"$ABILITY_PYTHON" -B - <<'PY'
import os
from galaxea_r1pro import R1ProSDK, RobotProfile
with R1ProSDK.open(RobotProfile.load(os.environ["ROBOT_PROFILE_PATH"])) as sdk:
    q = sdk.state.snapshot().joints.positions_rad
    data = dict(semantic_flag=True, left_positions=q[:7], right_positions=q[7:])
    print(sdk.preflight_arm("control_both_arms_joint", data))
PY
```

## 接口

| SDK 方法 | Ability 任务 | ROS Action |
| --- | --- | --- |
| sdk.joint.control_single_arm_joint | control_single_arm_joint | /sdk/arm/joint_plan_action |
| sdk.joint.control_both_arms_joint | control_both_arms_joint | /sdk/arm/joint_plan_action |
| sdk.eef.control_single_arm | control_single_arm | /sdk/arm/cartesian_plan_action |
| sdk.eef.control_both_arm | control_both_arm | /sdk/arm/cartesian_plan_action |

- 单臂关节用 arm_side、positions、joint_names。双臂用 left_ 和 right_ 前缀。关节角单位 rad，名称为 left 或 right 前缀加 shoulder_pitch、shoulder_roll、shoulder_yaw、elbow_pitch、wrist_yaw、wrist_roll、wrist_pitch，再加 _joint。可从 snapshot().joints.names 获取。Ability 兼容 semantic_flag=True 配合 position_m（单臂七个弧度值）或 left_positions、right_positions（双臂）。不接受逐轴速度与力矩。
- SDK 单臂末端用 axis、frame_id="body_link"、x/y/z（米）、orientation_xyzw。双臂用 left_、right_ 前缀分别传入，包括两个 frame_id。优先使用实测 xyzw 单位四元数。旧欧拉接口保留原约定，按度输入并按原有 YXZ 顺序转换。不要同时提供两种姿态。
- Ability 末端目标用 frame_id="body_link" 和 target_pose（也兼容 _target_pose）或 left_target_pose、right_target_pose。目标为含 target_x、target_y、target_z 和 x、y、z、w 的对象。单臂必须指定 axis。默认固定另一手本段实测 TCP，七轴冗余关节仍可能调整。右臂连续小步可传 fixed_hold=True 并以 left_hold 固定同一左手参考，格式为 position 三元数组和 orientation 四元数组。
- 如需防止旧目标在起点变化后执行，Ability 或 sdk.start_arm 可传 expected_positions（14 轴，左七右七），允许与起点最大偏差 0.008 rad。每次实际派发前都会再核对本次采集的起点。
- 双臂目标合并为一个厂家 Action，返回一个 CommandHandle。其他后端保留原有双臂分发方式。没有实现实时伺服、自动分段、相对位移或力控。夹爪使用独立话题，参见 [夹爪控制](MOS2-gripper.md)。

## 权限与执行状态

专用会话可显式设置 profile.options 中的 arm_planning=True，与旧 left_joint_steps、right_cartesian_steps 互斥。仅在已校核路径、现场清场且有人手持急停值守时启用。默认不切模式，allow_mode_switch=True 仅允许在已静止的 3、4 两种规划模式之间切换。禁止使用旧测试参数直接重放。

- SDK 的四个控制方法和 sdk.start_arm(task, data) 都是执行入口。只读请直接用 preview 或 preflight_arm。Ability 执行额外要求 execute=True 和唯一 invocation_id，查询与停止沿用同一个服务实例的 GetExecution、StopExecution。记录只在进程内有效，重连后不可据此重发。
- sdk.command.get(handle.command_id) 返回状态、反馈、错误及结果。跟踪期间可查看 feedback.metrics 中的 action_id、sequence、elapsed 和 errors。关节误差记录实测与目标、期望与目标的最大差（rad），仅供诊断。末端误差为位置距离（m）及旋转角（rad）。进度只在确认到位时为 1。两种动作都要确认 ROS 成功、序列匹配、反馈有效、厂家 target_reached 和短时静止。末端动作还校验双手 TCP 误差。
- sdk.command.stop(command_id, reason) 只请求取消当前会话的该条目标，短时间内未结束可继续 get。sdk.safety.hold((handle.resource,), reason) 仅可请求停止自己管理的当前资源并复核已静止的软停，无法锁定单臂或控制其他进程。历史确认不能代表当前状态。
- 取消可能触发厂家整机软件软停。软件不会自动解除急停、恢复运动或重试。若返回 unknown、interrupted 或无响应，请现场检查硬件和厂家状态，不得假定已停。控制链路中断时机器人端工作进程会尝试取消尚在执行的目标，不能替代现场急停。当前会话遇到未知结果后禁止继续派发。
- 不同进程由机器人端同一文件锁协调，该锁只覆盖本项目的执行器。不要并行运行其他控制器。

### 通用接口的参数传递与反馈

| 项目 | 关节 | 末端 |
| --- | --- | --- |
| speed_rate | 原值传递，省略时为 0.03 | 原值传递，省略时为 0.06 |
| 目标 | 14 轴关节角 | 双手在 body_link 下的绝对位姿 |
| 到位判定 | MOS 的 target_reached | target_reached 且误差 ≤0.004 m、≤0.015 rad |

MOS 开发说明规定 `0 < speed_rate <= 1`。调用方应传入该范围内的倍率。通用接口仅验证倍率为有限数值，不截断、不换算百分比。每次调用提交一个 ROS Action，SDK 不按主动臂的平移距离或旋转角度拒绝、分段或取消目标。MOS 拒绝或返回错误时，调用方可从命令结果查看失败信息。

通用接口将关节角范围、轨迹和可达性判定交给 MOS。SDK 校验关节名称、顺序、数量和有限数值，并按请求构造保持侧目标。末端保持只约束 TCP，肘腕可随逆解调整。起点一致性、静止确认、保持侧 TCP 偏移、厂家故障与通信检查仍有效。旧专项测试接口保留各自的测试限制。单条动作跟踪上限仍为 18 秒，长距离或低倍率动作可能超时并触发取消。

## 相机排查

当前 SSH 读取进程在容器未设置 CYCLONEDDS_URI 时使用 Cyclone DDS 的 SocketReceiveBufferSize min="16MB"。不会修改系统 sysctl、厂家服务或容器持久配置。已打开的旧 SDK 实例需要重新建立连接。自定义 DDS 配置优先，需要确保接收缓冲区足够。

该机对照抽样时，默认订阅机身、左腕、右腕期间 UDP RcvbufErrors 分别增加 1110、1228、827。使用上述配置后，依次采集每台相机 1.6 秒，各通道收到 47～49 帧，期间该计数增量为 0。该计数为网络命名空间级别。保留 3 秒采集超时、1 秒帧新鲜度与 RGB-D 时间差 ≤50 ms 的检查。抽样结果不代表长时间八路同时满帧传输能力。

## 2026-12-16 验证记录

- 通用层测试覆盖单臂与双臂合并、幂等、拒绝不明请求、结果查询、未到位、取消、故障、失联和停稳确认。运动和故障由模拟反馈验证。
- 修改前已在真机完成左臂关节抬起、右手镜像位姿测试。首段末端动作中左腕转动 0.1024 rad，左手位置变化约 0.21 mm。MOS 确认到位，旧版 SDK 因左腕变化量判定失败。修改后仅做离线回归，未重复下发真机动作。
- 修复后两组共 6 轮 mos2-check 全部通过。独立同一 SDK 会话顺序采集 5 轮共 40 帧，时间戳逐路递增。15 对 RGB-D 中机身、左腕、右腕最大时间差分别为 1.183、0.707、0.555 ms。

