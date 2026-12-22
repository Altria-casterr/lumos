# MOS CartesianServo 多路点

在 WSL 的 /opt/lumos 下使用 JointEEFPoseControl.Demo。原单目标任务继续使用 CartesianPlan。多路点由独立 SSH 会话一次发送至 Jetson 的 lumos_dev 容器，执行器按需加载到内存，无需部署常驻进程。WSL 负责提交、心跳、查询与取消。

## 输入

| taskType | taskName | 路点结构 |
|---|---|---|
| 3 | control_single_arm_trajectory | axis 取 left 或 right，每点含 position 和 orientation |
| 4 | control_both_arms_trajectory | 每点含 left_position、left_orientation、right_position、right_orientation |
| 5 / 6 | GetExecution / StopExecution | 传 invocation_id 查询或取消同一实例内的执行 |

waypoints 为非空数组，使用 body_link 下的绝对 TCP 位姿，位置 xyz（米），姿态单位四元数 xyzw。单臂模式会保持另一侧起始 TCP，其关节可能随逆解调整。禁止混入旧版星海图插值参数或规划速度倍率 speed_rate。linear_speed 和 angular_speed 分别为参考轨迹峰值上限（默认 0.05 m/s、0.3 rad/s）。timeout 默认 60 秒，需覆盖整条轨迹和终点稳定等待。

每段从实测起点或上一目标出发。两手共用同一个五次时间函数 10u³−15u⁴+6u⁵，平移沿直线，旋转使用最短弧 SLERP。段时长按两臂最大平移和转角耗时乘以 1.875 后向上取整到 10 ms。路点处参考速度与加速度归零，不做圆角过渡或逐点等待。反馈包含当前段序号 waypoint、progress、双侧 errors（米、弧度）。每帧两个 PoseStamped 共用一个时间戳，ROS 双话题不提供原子投递保证。

## 只读预检

以下只展示格式，示例坐标没有做现场路径验证。CLI 默认实时读取并预览；--check 仅检查起点、状态、服务、订阅者和消息序列化，不切模式、不发布。预检不包含整条轨迹的逆解、碰撞和可达性证明。

```bash
./mos_ability/mos2-servo control_single_arm_trajectory --check --input '{"axis":"left","waypoints":[{"position":[0.4,0.35,-0.52],"orientation":[-0.622,0.13,0.092,0.767]},{"position":[0.4,0.35,-0.53],"orientation":[-0.622,0.13,0.092,0.767]}]}'
```

双臂示例可基于已连接 SDK 的当前双手位姿构造，以下调用只做预检。

```python
from copy import deepcopy
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService
service = R1ProAbilityService("joint_eef_pose_control", sdk)
obs = R1ProAbilityService("robot_observation", sdk)
tcp = obs.invoke("get_sensors_state", {"observation":"arm_feedback"})["observations"][0]["data"]["tcp"]
home = {side+"_"+k:tcp[side][k] for side in ("left","right") for k in ("position","orientation")}
up = deepcopy(home)
for side in ("left","right"):
    up[side+"_position"][2] += 0.01
data = {"waypoints":[up,home], "linear_speed":0.03, "angular_speed":0.2}
task = "control_both_arms_trajectory"
preview = service.invoke(task, dict(data, preview=True))
checked = sdk.preflight_arm(task, data)
```

## 执行与中断

默认配置禁用。长驻服务使用单独的 MOS profile，显式开启 options.cartesian_servo 与 options.allow_mode_switch。通过 ABILITY_LOCAL_ENV 指定导出 ROBOT_PROFILE_PATH 的环境文件。Ability 执行需传 execute=true、唯一非空 invocation_id，重复 ID 仅在当前实例去重。SDK 入口 sdk.eef.control_single_arm_trajectory 和 sdk.eef.control_both_arms_trajectory 也需要 execute=True。CLI 的 --execute 只对当次进程授权，会实际移动机器人。执行前核对路径、双臂负载、夹爪及环境，确保无其他控制源、持急停全程值守。

要求静止规划模式 3 或 4，切入 2 后以 100 Hz 为目标节拍发送。检查真实 TCP、底层故障和跟踪误差。终点双手位置误差 ≤4 mm、角误差 ≤0.015 rad 且关节速度低于 0.035 rad/s，连续 0.25 秒后恢复原规划模式并复核位置。发送间隔超过 50 ms、失联、跟踪偏差超过 30 mm 或 0.12 rad 等将中止发送。不补发过期帧。取消时停止更新参考，等待实测静止后尝试恢复原模式。通信完全中断、模式恢复失败或反馈缺失时可能无法确认停稳，检查现场与控制器状态，勿自动重试。未实现硬件保护替代或自动解除软停。Jetson 隔离话题测试通过，真机运动和取消仍需专项验收。

