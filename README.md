# lumos
MOS 2 机器人 SDK 与 Ability 源码。两个目录需保持同级，原有 Python 包名和能力标识保持不变。

- [mos_sdk](mos_sdk/) 包含机器人接口、传输层、配置示例和测试。
- [mos_ability](mos_ability/) 包含能力实现、启动脚本、MCP 服务和测试。可从 [观测说明](mos_ability/MOS2-observation.md) 开始。

## 本地依赖

公开版本使用示例设备标识、网络地址和路径。部署前按实际环境配置 SSH 别名、Python 环境、设备配置与能力清单。原有文档中部分分支及安装步骤面向上游开发环境。

仓库不含模型权重、相机参考图、机器专用配置、AbilityFramework、openapi-tool 或预编译 wheel。使用相关功能时，请从获授权的来源单独准备对应依赖。请先验证只读观测和安全配置，再进行真机控制。
