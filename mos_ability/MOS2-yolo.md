# MOS 2.0 的 YOLO Ability

在 WSL 的 `/opt/lumos/mos_ability` 下使用。机器人需已运行传感器与运动状态接口，采集过程不发送运动命令。

```bash
./mos2-yolo
./mos2-yolo generate_point_cloud --input '{"top_k":3}'
./mos2-yolo generate_point_cloud --input '{"gray_box_only":true}'
```

`./mos2-yolo framework` 启动原有 AbilityFramework 入口。直接调用 Python 服务时，先加载 `mos2-yolo.env`，使用其中的 ABILITY_PYTHON 并将 ABILITY_SRC、GALAXEA_SDK_SRC 加到 PYTHONPATH。已有进程需重启该 Ability 才能加载新代码。

## 接口

- `yolo_detect` 返回检测框、类别、置信度和原图掩码。命令行默认省略大数组，可加 `--input '{"include_masks":true}'`。完整标定在 `result.result.metadata.camera_info`。
- `generate_point_cloud` 将掩码有效深度反投影，返回可见点云的包围盒中心 `result.result.objects[].center_robot`、边界与过滤统计。默认按相机距离选前两个。中心单位为米，默认在 `body_link` 下。中心不保证等于实际物体几何中心。
- `match_target` 传入同一坐标系下的 `target_point` 三元数组，匹配新一帧中的目标。
- `estimate_object_pose` 还需要 `reference_points` 和 `reference_frame` 或独立的历史图片与 `reference_camera`。参考图使用拍摄时的标定。默认估计相对偏航角。

## 标定与驱动

YOLO 只在 Ability 侧推理。每次新调用通过 `sdk.sensors.capture_rgbd("BODY_CAMERA")` 获取躯干 D457 配对图像。旧请求的 head_camera 在 MOS 上映射到 BODY_CAMERA。不使用旧相机配置，实时任务传入手工内外参或深度比例会报错。每个新观测请用新的 invocation_id，或省略该参数。

SDK 查询 `/mos_sensor/camera/get_intrinsics` 获取两路内参，按各帧时间向 `/sdk/lookup_transform` 查询实测头部姿态，结合本机标定 URDF 得到 `body_camera_link` 到 `body_link` 的变换。RGB-D 允许的时间差上限为 50 ms。已配准深度用 RGB 内参、畸变系数和 RGB 时间戳对应的外参反投影。输出的 `stamp_ns` 用于追溯这次观测。可指定支持历史变换的输出坐标系，例如 left_tcp。base_link 和 map 缺少历史升降或定位数据，不能作为当前实现的输出坐标系。

ROS Image 未提供深度配准和单位。已核对当前 P20 的 libmos_sensor.so，D457 初始化启用 D2C，realsense_camera_align.h 定义深度每计数 0.001 米。SDK 使用相机驱动 SHA-256 识别此约定。升级到未知驱动时仍可做二维检测，三维任务需先核实新版驱动的深度约定。

## 模型

默认模型为 `models/yolo11x-seg_for_WAIC_0715.pt`，可在启动进程前设置 YOLO_CHECKPOINT_PATH 指向受信任的分割权重。另一份 yolo_model.pt 一并保留。config/models.mos2.json 仅配置模型和推理参数。WSL 使用独立的 ~/.venvs/mos-yolo 环境，复用 ~/.venvs/ability 的基础包和无界面 OpenCV，另装 torch 2.8.0+cpu、torchvision 0.23.0+cpu、ultralytics 8.4.240 及推理依赖。
