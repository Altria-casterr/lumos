# MOS P20 双臂灰箱预览

在 WSL 工程根目录运行以下命令。每次传入当前目标的箱心离地高度，单位毫米。

```bash
cd /opt/lumos
./mos_ability/mos2-box-preview --center-height-mm 955
```

入口使用 mos2-yolo.env 和只读 mos2-real.json。输出路径默认为 ~/.cache/mos2-observation/box_pick/<stamp_ns>/，可用 SEMANTIC_ABILITY_ARTIFACT_ROOT 指定根目录。目录中有 RGB 原图、16 位配准深度 PNG、report.json 和有目标时的 preview.png。无有效目标时 CLI 返回 2。检查 report 内部的 status、checks.status 与 plan.warnings。生成报告成功只表示调用完成。

## Ability 调用

```python
from galaxea_r1pro_0.service.ability_service import R1ProAbilityService

service = R1ProAbilityService("dual_arm_box_pick", sdk, models=models)
try:
    rec = service.invoke("plan_nearest_gray_box", {"center_height_mm": 955})
    report = rec["result"]["result"]
finally:
    service.close()
```

sdk 使用只读配置，models 使用 models.mos2.json。每次新采集省略 invocation_id 或传入新的 ID。任务只允许 dry_run=True，报告固定为 executable=false。没有运动、闭爪、切换模式或恢复服务的代码。首次启动需要当前项目的 mos-yolo 环境和已在运行的机器人状态与相机接口。

## 计算约定

1. 复用 YOLO generate_point_cloud 采集和点云处理流程。同一帧 D457 RGB-D 使用当帧标定和时间戳对应的外参。只保留 gray_box。按 body_link 下可见点云包围盒中心的 hypot(x,y) 排序，B1 最近。存在缺深度的灰箱时报告 missing_depth_indices，不能确认全场最近目标。不会为改善逆解而换箱。
2. 场景假设为底盘与升降静止、水平地面、箱子与机器人坐标轴平行。机身 X 沿箱子 410 mm 方向，Y 沿 530 mm 方向。固定高度 240 mm。画面前后分别读取 floating_base，并与 arm_feedback 的升降量核对。地面在 base_link 下方 63 mm，来源为本机 arm_controller/mos_p20_collision.yaml。以米计算 z_center = T_body_base[2,3] - 0.063 + H_mm/1000。
3. 两侧均保持 x_center，左加右减。粉色 rim 为夹持参考点，y 偏移 265 mm，z 比箱心高 120 mm。新版 pre（pregrasp_version=2）位于箱沿外侧 100 mm、箱沿上方 200 mm，相对箱心的左右偏移分别为 (0, +0.365, +0.320) m 和 (0, −0.365, +0.320) m。预览先在外侧下降 40 mm 到 lower（箱沿上方 160 mm），再水平内收 60 mm 到 grasp（箱沿外侧 40 mm、上方 160 mm），最后上抬 100 mm 到 lift。各点均为 body_link 绝对坐标。可见点云的 z 仅用来诊断。rim_checks 在每侧参考点附近取顶层深度带的中位值，正值表示深度点比模型更高或更靠左。10 mm 是预览提示阈值，遮挡或反光也会引起偏差。不会自动修改实测高度。
4. 附带的 p20 模型来自本机 /opt/lumos/config/arm_controller/，标定 URDF 在此重命名为 p20.urdf。双臂实测关节与 TCP 的 FK 偏差超过 5 mm 或 0.02 rad 时拒绝使用此模型。各点采用固定朝向，TCP 的 +X 朝前，+Z 分别朝外。orientation_xyzw 左为 (−√½, 0, 0, √½)，右为 (√½, 0, 0, √½)。已包含相对初版绕机身 Y 轴 −90° 的修正，调用方不要再次旋转。因标定 URDF 中左右 `*_end_joint` 相对标称对称点 `[0.23282, 0, 0]` 存在不对称偏置（右臂局部 `+Y` 偏 `+25.7 mm`），`plan.points` 与 `approach_z` 会自动补偿该刚体偏置使左右物理夹爪高度与前探对称，原始对称几何点保存在 `plan.symmetric_points`（用于投影可视化），偏置明细记录在 `plan.tcp_compensation`。夹指实际闭合方向和 100 mm 补偿仍需实物核验。
5. 本地 SciPy 在厂家软限位内做逆解，检查腕部半径和配置中的碰撞球及地面间隙。预抓取检查一次，下降、内收和上抬每 10 mm 检查一次，共 31 个采样点。每侧位置残差不超过 2 mm、旋转残差不超过 0.01 rad，邻近样本的关节变化大于 0.15 rad 会标为不连续。求解失败只表示当前算法未找到合适解。通过也不代表厂家规划器会选择相同解。
6. 进近阶段默认以 `[0.70, 0, 0, -1.90, 0, 0, 0]` 为标准起始姿态，采用全笛卡尔 `Y → Z → X+Z`（方案 B）生成三段 `cartesian_plan` 路点 `approach_y → approach_z → pre`（输出在 `plan.approach.waypoints`）：先沿 `Y` 移至 `pre.y` 并顺带将姿态调平为目标抓取朝向 `orientation_xyzw`，随后保持末端姿态不变沿 `Z` 垂直抬升至 `max(z_start, min(pre.z, -0.34))`（高于下层箱顶且避开肘部限位），最后高位沿 `X+Z` 进入 `pre`，并与后续 `lower → grasp → lift` 保持同一连续分支（全程 `cartesian_plan`，无需切模式）。对 `start → approach_y → approach_z → pre` 每段 10 采样共 30 点及抓取段做逆解连续性、自碰撞、双手最小中心距（`≥ 0.40 m`）、下层箱区（`x >= x_min_m, z <= z_max_m`，含视野内凸出下层灰箱，默认安全裕度 50 mm）与侧向净空（`|Y| + r <= side_clearance_m`，默认 `0.70 m`，可通过 `--side-clearance-m` 调整）预检。
7. 未覆盖采样点之间的连续碰撞、模型外未建模的外部障碍、夹具实体细节、接触或负载保持。不得将预览作为真机抓取许可。更换机器人、升级固件或修改工具后重新核对模型与参数。

## 逐段人工确认联调脚本（mos2-box-exec）

用于排查定位误差、夹爪顶撞或限位问题。默认只跑只读预检，必须显式传 `--execute` 才下发动作，且每阶段执行前需人工按键确认（`y/Enter` 执行、`s` 跳过、`r` 进入逐段人工确认撤回、`q` 退出）：

```bash
cd /opt/lumos
# 1. 先只读预检最近一次预览报告（不运动）
./mos_ability/mos2-box-exec --latest-report
# 2. 重新采集并逐段人工确认低速执行（仅双臂空跑可加 --no-gripper）
./mos_ability/mos2-box-exec --center-height-mm 955 --execute
# 3. 复用指定报告，仅运行逐段人工确认的安全撤回序列回起始位
./mos_ability/mos2-box-exec --latest-report --retreat --execute
```

每步执行前后自动输出规划器状态、实测 TCP 与目标逐轴偏差（`dxyz_mm` / `rot_err_deg`）、各臂最紧关节软限位余量及关节力矩（`efforts_nm`），执行中每秒打印追踪误差；若检测到急停/软停/碰撞或 `unknown` 状态立即中止。
