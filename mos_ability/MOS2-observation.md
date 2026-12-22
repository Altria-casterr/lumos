> 第四阶段通用接口、使用限制与相机诊断见 [MOS2-arm-planning.md](MOS2-arm-planning.md)。下文的单侧专用测试为早期记录。

# MOS 2 的 RobotObservation 接入

## 2026-12-17 双臂与六维力反馈

在 WSL 的 /opt/lumos 目录下可运行以下只读命令。

```bash
./mos_ability/mos2-observe arm_feedback
./mos_ability/mos2-observe joint_feedback
./mos_ability/mos2-observe force_status
./mos_ability/mos2-observe force_diagnostics --samples 300
./mos_ability/mos2-observe force_data --axis left
```

以上命令均走 RobotObservation.Demo 的 get_sensors_state。程序调用示例为
`service.invoke("get_sensors_state", {"observation":"arm_feedback"})["observations"][0]["data"]`。

- arm_feedback 在一次观测中配对 /real_robot/joint_states 和 /sdk/status，时间差上限 20 ms。用状态时间戳查询真实左右 TCP 在 body_link 下的位置（米）与 xyzw 四元数，并返回机身、头部、夹爪开度、运动状态和 force。力失效时仍返回可用的其他观测。
- joint_feedback 给出按关节名排列的两臂角度、速度与关节力矩 efforts_nm，以及夹爪电机力矩 gripper_efforts_nm。缺少力矩数据返回 null。它们不能作为夹持力（N）或腕部接触力使用。
- force_status 的 left、right 分别包含 valid、reasons、wrench、raw_bus 和 raw_state。有效的 wrench 按 Fx、Fy、Fz、Mx、My、Mz 排列，力为 N，力矩为 N·m，参考各自传感器坐标系与传感器原点。未提供传感器安装变换时不换算成 TCP 或 body_link。raw_buses 暴露 HAL 四总线原始通道，raw_hal 保留两条手臂总线的原接口。HAL 无单独有效位，坐标系未知。
- force_diagnostics 读取 2 至 300 个不同时间戳的状态帧，默认 100 帧。observed_hz 是状态帧采样频率。每侧 window 包含原始非零帧数、不同读数、极差、有效补偿帧数和仅对有效帧计算的均值。available 对应末帧双侧有效性。不能将全零读数解释为零接触力。
- force_data 的 axis 取 left、right 或 both，默认 both。仅返回所请求侧有效的厂家补偿值。厂家未启用、有效位为假、实测 FK 无效、通信超时、数据超龄或向量异常时抛出错误。不要用关节力矩或原始零值替代。诊断读取不下发运动、清零或标定指令。

本机首次验收时厂家日志报告缺少 /opt/lumos/config/mos_sdk/sensor_compensation.yaml。四条总线的原始力也持续全零。需要核对本机腕部传感器装配、下位机采集及与本机末端负载匹配的厂家标定。仅放置文件不会证明传感器在线。恢复后先看原始反馈是否随已知载荷合理变化，再核实补偿和两侧有效位。

项目根目录为 WSL 下的 /opt/lumos。此版本只读，不启动驱动、切换模式或发送控制请求。SSH 就绪仅表示能访问宿主机。

## 运行

```bash
cd /opt/lumos
./mos_ability/mos2-observe topics
./mos_ability/mos2-observe snapshot
./mos_ability/mos2-observe joint_state_left
./mos_ability/mos2-observe joint_state_right
./mos_ability/mos2-observe torso_status
./mos_ability/mos2-observe force_data
./mos_ability/mos2-observe rgb --camera left_arm
./mos_ability/mos2-observe depth --camera body
./mos_ability/mos2-observe rgbd --camera BODY_CAMERA
./mos_ability/mos2-observe camera_info
./mos_ability/mos2-observe torso_positions
./mos_ability/mos2-observe motion_status
./mos_ability/mos2-observe force_status
./mos_ability/mos2-observe localization_status
./mos_ability/mos2-observe transform --source BODY_CAMERA --target body_link --point 0 0 1
```

通过现有 Ability 框架启动时，使用 ./mos_ability/mos2-observe framework 加原框架参数。也可以让框架为该能力单独设置 ABILITY_LOCAL_ENV=/opt/lumos/mos_ability/mos2-observation.env。全局配置保留原样。

| 观测 | 所需数据 |
|---|---|
| snapshot | /real_robot/joint_states 和 /sdk/status，两个时间戳相差至多 200 ms。已确认定位并与快照相差不超过 200 ms 时附带 base_pose，其余情况为 null |
| joint_state_left 或 joint_state_right | 真实关节话题，按肩、肘、腕名称提取单臂 7 个弧度值 |
| torso_status | /sdk/status，返回机身高度（米）和急停标记 |
| force_data | /sdk/status 中两侧有效的补偿力与力矩，按各传感器轴，单位 N 和 N·m |
| rgb、depth | body、left_arm、right_arm 支持彩色和深度。head_left、head_right 仅彩色 |

## D457 与动态外参

通过 WSL 的 AF 目录执行以下命令，或者在现有服务中直接调用相同的 Ability 任务。

```bash
source mos_ability/mos2-observation.env
export PYTHONPATH="$PWD/mos_sdk/src:$PWD/mos_ability/src:$PYTHONPATH"
"$ABILITY_PYTHON" -B - <<'PY'
import os
from galaxea_r1pro import R1ProSDK, RobotProfile
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService
profile = RobotProfile.load(os.environ["ROBOT_PROFILE_PATH"])
with R1ProSDK.open(profile, "RobotObservation.Demo") as sdk:
    service = R1ProAbilityService("robot_observation", sdk)
    rgb, depth = service.invoke("capture_rgbd", {"sensor_id":"BODY_CAMERA", "axis":"both"})["observations"]
    print(rgb["value"]["exchange_path"], depth["value"]["exchange_path"])
    print(rgb["camera_info"]["intrinsics"], rgb["camera_info"]["extrinsics"])
    point = service.invoke("get_robot_state", dict(observation="transform",
        source_frame="BODY_CAMERA", target_frame="body_link",
        stamp_ns=rgb["stamp_ns"], point=[0,0,1]))
    print(point["observations"][0]["data"]["point"])
PY
```

BODY_CAMERA、body_camera、body 均可作为 D457 的传感器 ID。相机 ID 省略 axis 时默认 both。D457 的彩色 JPEG 和无损 16 位 PNG 通过 value.exchange_path 返回，路径相对 SEMANTIC_ABILITY_ARTIFACT_ROOT，默认在 ~/.cache/mos2-observation/captures。Python 直接调用 sdk.sensors.capture_rgbd("BODY_CAMERA") 返回两个 SensorFrame，data 为 OpenCV BGR 和原始深度数组，metadata["camera_info"] 含标定数据。双腕沿用原有输出。

每次读取分别调用 /mos_sensor/camera/get_intrinsics 获取彩色和深度的 K、分辨率、畸变系数。图像时间差上限 50 ms。在两帧各自的 stamp_ns 调用 /sdk/lookup_transform 读取实测 head_camera_link，结合本体当前标定 URDF 两个相机到 head_pitch_link 的不同安装变换，计算 T_body_link_body_camera_link。单独查询 camera_info 通过 /sdk/lookup_current_transform 读取当前实测 FK。时间戳变换不可用时报告失败。禁止将 head_camera_link 直接作为 D457 外参。

extrinsics.rgb 和 extrinsics.depth 表示各自曝光时刻的 D457 安装坐标系。厂家 ROS 图像消息不携带对齐标志和深度单位。SDK 依据已核验的 P20 驱动版本标记 D457 的深度到彩色图配准和 0.001 米的 16UC1 单位。未识别版本时两项保留 null。16UC1 保留原始数值。

## 状态与坐标转换

| Ability 任务 | observation | 输出 |
| --- | --- | --- |
| get_robot_state | motion_status | 模式、静止判定、关节速度、规划序号与到位标志、急停、故障和底盘速度有效位 |
| get_sensors_state | torso_positions | 机身高度与升降关节值（米）、头部偏航和俯仰（弧度） |
| get_sensors_state | joint_state_left、joint_state_right、ee_pose_left、ee_pose_right | 单臂七轴角度（弧度）或实测 TCP 位姿 |
| get_sensors_state | force_status | 原始 HAL 六分量与两侧独立的补偿有效位。原始值没有有效标志，不能用零值判断无受力 |
| get_sensors_state | force_data | 双侧补偿有效时给出力与力矩。未开启或失效时明确报错 |
| get_sensors_state | camera_info | D457 当前两组内参与动态外参 |
| get_sensors_state | localization_status、localization | 前者含 available 和不可用原因，后者要求有效地图定位 |
| get_robot_state | transform | 返回从 source_frame 到 target_frame 的 4×4 齐次矩阵、平移和 xyzw 四元数，可同时转换三维点或位姿 |

矩阵按列向量计算 p_target = T_target_source × p_source，位置单位米。point 为三维米制坐标，pose 为包含 position 和 orientation 的字典。二者任选其一，省略则只读变换。支持 body_link、base_link、BODY_CAMERA、head_camera_link、head_pitch_link、left_tcp、right_tcp、left_camera_link、right_camera_link、map。坐标系别名 body 指机身 body_link。实时调用 sdk.state.get_transform(source_frame, target_frame, point=[...])，兼容原 get_transformer_martix。历史 stamp_ns 仅在真机 TF 缓冲内有效，涉及升降或地图时只支持当前时刻。

地图使用 /center_localization 上的 nav_msgs/Odometry，要求父子坐标系为 map、base_link，消息新鲜且 /module_status 的 global_localization 就绪或运行且无错误。返回 x、y、z、orientation_xyzw、yaw_rad、yaw_deg。无定位时不会把里程计、默认单位矩阵或雷达中心当作底盘地图位姿。此接口不负责启动定位、建图或导航。

## 重启后的验证

在 WSL 执行以下命令。客户端通过 Windows 的 ssh.exe mos 进入 lumos_dev，使用 ROS 2 Humble、域 34 和本机回环网络。需要原容器及厂家接口正在运行。检查程序不会自动启动驱动或解除急停。

```bash
cd /opt/lumos
./mos_ability/mos2-check
./mos_ability/mos2-observe torso_status
./mos_ability/mos2-observe ee_pose_left
./mos_ability/mos2-observe ee_pose_right
./mos_ability/mos2-observe gripper_state_left
./mos_ability/mos2-observe gripper_state_right
```

mos2-check 读取反馈，临时采集五路彩色和三路深度图，使用当前反馈生成六种目标并检查序列化。退出时删除自检的临时图像。报告中的 errors 表示检查失败，other_arm_matches_feedback 表示单臂预览中的另一臂是否与实测一致。力补偿有效性单独看 force_enabled、left_valid、right_valid。若 /sdk/status 缺失，请先检查厂家接口和日志。现场存在硬件急停或电机异常时，不要循环重启控制器。

真实 TCP 通过 /sdk/lookup_current_transform 获取，use_real=true。查询使用 body_link、left_tcp 和 right_tcp。返回位置单位为米，四元数顺序为 xyzw。夹爪反馈按照当前 P20 控制器表换算为关节行程百分比，0 表示闭合，100 表示张开。左侧零到 −1.5 rad，右侧零到 +1.5 rad。未独立标定实际爪间距。原始关节角可从 sdk.sensors.get_gripper_state("left").output["position_rad"] 读取。

## 在 Ability 中预览目标

```bash
./mos_ability/mos2-preview HandleBothGripper '{"left_position":60,"right_position":65}'
```

支持 control_single_arm_joint、control_both_arms_joint、control_single_arm、control_both_arm、HandleSingleGripper 和 HandleBothGripper。通过服务直接调用时要显式传 preview=True，并省略 invocation_id。输出 executed=false，厂家类型在机器人端构造并序列化，不发布目标。通用接口预览不判定关节限位。序列化成功不保证可达、无碰撞或实际到位。第四阶段关节和末端的默认速度比例分别为 0.03、0.06。

- 关节目标按肩 pitch、roll、yaw，肘 pitch，腕 yaw、roll、pitch 排列，单位为弧度。语义输入带 semantic_flag=true，单臂用 position_m，双臂用 left_positions 与 right_positions。按名称输入时必须提供完整的 MOS 关节名。
- 末端目标显式填写 frame_id 为 body_link。单臂用 _target_pose，双臂用 left_target_pose、right_target_pose。每个位姿包含 target_x、target_y、target_z（米）和 x、y、z、w（单位四元数）。不会把旧机的 torso_link4 当作本机坐标系。
- 夹爪使用 position 或 left_position、right_position，单位为开度百分比。厂家话题接受闭合比例，换算为 1−开度/100。预览不接受独立的速度、力矩或力度参数。

## 验证范围

2026-12-16 在本机 WSL 验证 SDK、Ability 服务层和真机只读链路。外部框架调度未验证。默认配置禁止下发运动，以下专用会话的测试结果单独记录。导航和六维力反馈不在本轮通过项中。两个厂家接口在容器的 af_sdk 与 af_sensor 会话中运行，未设置自启动。配置文件是 mos_sdk/src/galaxea_r1pro/configs/mos2-real.json，本轮修改前的原文件备份在 AF/.mos-backups/phase2-originals.tar.gz。


## 2026-12-16 左臂真机测试补充

默认配置仍为只读和预览。仅专用测试会话为 JointControl.Demo 显式开启了 left_joint_steps。真实执行通过 control_single_arm_joint 的同步分段接口完成。每段使用 /sdk/arm/joint_plan_action，固定原右臂目标和左腕三个目标，检查起点、状态、反馈新鲜度、轨迹回执、实测误差与短时稳定性。执行过程中触发监测异常会尝试取消当前 ROS 目标。取消未在真机上触发过，不能替代现场急停。未实现外部 StopExecution 对执行中的同步调用的抢占。

本次限于空载左臂前抬路径，速度比例 0.03，8 段均到位。结束后没有自动回零。启动新动作前需要重新获取当前姿态、确认现场条件并校核轨迹。请勿直接重放历史步骤。此次不会改变其他 Ability 的默认控制权限。


## 2026-12-16 右臂末端位姿测试

通过 joint_eef_pose_control 的 control_single_arm 调用 /sdk/arm/cartesian_plan_action。厂家动作包含左右两个 TCP 目标。右手的目标在 body_link 下由左手实测 pose 镜像得到，位置为 (x, −y, z)，四元数按 xyzw 为 (−qx, qy, −qz, qw)。仅用于这台机器人当前的 TCP 定义。以下示例只预览，要求 sdk 已连接。

```python
from galaxea_r1pro.galaxea_r1pro_0.backends.mos_targets import mirror_body_pose
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService

left = sdk.sensors.get_ee_pose("left").output["data"]["pose"]
service = R1ProAbilityService("joint_eef_pose_control", sdk)
preview = service.invoke("control_single_arm", dict(
    axis="right", frame_id="body_link", _target_pose=mirror_body_pose(left),
    speed_rate=0.08, preview=True))
```

真机测试专用会话显式设置 right_cartesian_steps=True。默认关闭。只验证了空载右肘两段预弯、九个右手笛卡尔路点，机身高度约 0.4301 m。先用 0.03 关节速度比例将右肘从 −0.1052 rad 预弯到 −0.52 rad，再按 0.08 位姿速度比例逐段执行。镜像函数只计算终点。新路径需要按实测起点重新检查奇异区、限位、碰撞和现场空间。

执行要求 execute=True、唯一 invocation_id、expected_positions（左、右各 7 个关节弧度）、expected_tcp（本段右手起点）、left_hold（左手保持目标），两种位姿均使用 position 和 orientation 数组。fixed_hold=True 固定初始左手 TCP，避免逐段重复读取并累积漂移。allow_trim=True 需提供 left_reference 七关节基线，允许有限的冗余关节调整。控制器保持左手 TCP 时，左肘和腕关节仍可能运动。默认观察配置不会切换模式、解除软停或重放目标。

本次首个笛卡尔路点因左腕微调触发取消，厂家全局软停生效。现场确认授权恢复后，重新测量起点并完成运动。首个路点到位后的关节调整触发本地检查，单独复核了计划 12 的 target_reached、实测位姿和静止状态。最终计划 20 确认到位，未自动回零。实测来自 real_robot 的 FK，不能代替外部测量。未启用六维力补偿。应用层取消不能代替现场急停。
