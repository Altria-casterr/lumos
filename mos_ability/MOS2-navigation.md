# MOS 2.0 底盘相对移动与命名点导航

| Ability | taskType 0 | 厂家 Action | 类型 |
|---|---|---|---|
| chassis_move · ChassisMove.Demo | move_relative | /move_relative | mos_nav_interface/action/MoveRelative |
| navigationg · Navigationg.Demo | execute_target | /execute_target | mos_nav_interface/action/StringGoal |

每个 Ability 只有一个业务任务。框架保留 GetExecution（1）与 StopExecution（2），用 invocation_id 查询或请求取消本次执行。旧 Woosh 的速度发布、刹车操作、地图坐标直发和到达验证任务已移除。独立的 mos2-nav-pick 脚本仍走原流程。

## 在 WSL 预览

```bash
cd /opt/lumos
./mos_ability/mos2-nav move_relative --input '{"direction":0,"distance":0.1}'
./mos_ability/mos2-nav move_relative --input '{"angle":0.2}'
./mos_ability/mos2-nav execute_target --input '{"target_name":"zero_point"}'
```

默认离线预览，只做参数校验。加 `--check` 检查厂家 Action 服务、目标消息序列化、定位与 SDK 状态，不提交目标，也不验证目标名或路径可达性。需要机器人 lumos_dev、运动与传感器接口、已定位的地图和导航节点在线。使用 SSH 别名 mos、容器内 ROS_DOMAIN_ID 34。

加 `--execute` 会开启当前命令进程的导航权限并下发一次真实运动。请核对当前场景及目标、清空运动范围、确保无人同时控制并保持急停值守。Ctrl+C 请求取消。没有收到终态时检查现场及厂家状态，勿盲目重发。

## 参数与反馈

- direction 为起始车体坐标系中的方向。0 前、1 后、2 左、3 右、4 左前、5 右前、6 左后、7 右后、8 自定义（按厂家定义透传）。distance 为非负米数，斜向使用欧氏距离。平移时必须明确方向。angle 为弧度，范围 [-π, π]，可单独传入原地旋转。至少提供 distance 或 angle。默认 timeout 为 60 秒。
- target_name 为当前地图中已保存的目标名称，原样交给厂家解析。motion_type 默认为 0，0/1/2 分别对应 ALIGN_X、ALIGN_Y、ALIGN_YAW，仅 P2P 生效。默认 timeout 为 180 秒。地图与目标均不写死。开发时选中 insight_real_origin，目标文件位于 /opt/slam/map_datas/scenes/insight_real_origin/maps/target_goals.yaml。
- 长驻 Ability 使用单独的 MOS 配置副本，将 options.navigation_control 设为 true，通过 ABILITY_LOCAL_ENV 指向导出 ROBOT_PROFILE_PATH 的环境文件。默认 mos2-real.json 关闭执行。使用 service.invoke("move_relative", {"direction": 2, "distance": 0.1, "preview": True}) 预览。执行时移除 preview 并传 execute=True、唯一的非空 invocation_id。幂等范围为同一 Ability 实例。SDK 入口为 sdk.chassis_move.move_relative 和 sdk.navigationg.execute_target，执行也需要 execute=True。
- 查询返回 progress、feedback 与 result。只有 ROS 状态 SUCCEEDED、厂家 success 为真且 status 为 0 才报告 completed。拒绝和任务超时报告 failed，已确认取消报告 stopped，终态未知报告 interrupted。取消状态仅代表 Action 终态，无法证明车轮已经静止。

