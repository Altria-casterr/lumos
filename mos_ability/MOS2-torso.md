# TorsoControl.Demo

WSL 项目根目录下执行。默认连接机器人获取实时高度并预览。加 --check 进行无发布预检。

```bash
./mos_ability/mos2-torso set_body_height --input '{"height":0.48,"speed_rate":0.3}' --check
./mos_ability/mos2-torso move_body_height --input '{"delta_height":-0.01}' --check
```

只有 --execute 会在该进程中启用真实升降。执行前确认空间、机身上下净空及夹爪位置，保持空载，停止其他操控并由现场人员持急停值守。双臂下垂时厂家建议高度 0.45 至 0.499 m。模型仅按静止双臂、标定 URDF、前臂及手部碰撞球检查整个升降行程与底盘、立柱和地面的间隙，预留 10 mm。外部障碍、工具和负载未建模。

| taskType | 任务 | 参数 |
|---|---|---|
| 0 | set_body_height | height 为升降零位起算的米数 |
| 1 | move_body_height | delta_height 为带符号米数，向上为正 |
| 2 | GetExecution | invocation_id |
| 3 | StopExecution | invocation_id，reason 可选 |

两个业务任务共用 speed_rate（默认 0.3，范围 (0,1]）、tol（默认 0.005 m）及 timeout（默认 15 s）。绝对目标范围为 [-0.3,0.499] m。运行时在锁内用 /real_robot/joint_states 中 body_joint 最新测量值计算一次目标，越界拒绝。Topic 为 /sdk/body/height_cmd，Float64MultiArray 的两个元素分别为目标和倍率。到位要求至少 3 个递增时间戳、容差内稳定 0.18 s。相对量小于容差时到位不证明发生了相应位移。

长期服务用单独配置将 options.torso_control 设为 true，默认 mos2-real.json 关闭执行。Ability 通过 service.invoke("move_body_height", {"delta_height":0.01,"preview":True}) 预览。真实执行移除 preview，传 execute=True 和唯一 invocation_id。仅在同一实例内去重，进程重启或 CLI 重跑是新请求。SDK 入口为 sdk.torso.set_body_height 和 sdk.torso.move_body_height，执行也需 execute=True。sdk.preflight_torso(task, data) 不发布命令。

超时、取消或心跳中断且反馈有效时，尝试用当前高度覆盖目标，检查高度反馈是否稳定。无法确认时返回 interrupted，需现场检查。厂家话题没有独立取消应答，停止请求不能代替急停。若出现其他高度命令则放弃控制，不覆盖外部目标。实机已验证下降和回升。/sdk/status.body_height 会提前显示目标，改用 body_joint 后仍待动态复验。中断保持效果尚未实机验收。
