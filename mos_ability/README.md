# 从零开始，完成一个机械臂控制能力的**定义 → 生成 → 实现 → 打包 → 部署 → 自然语言调用**全流程。

## Step1、获取源码

~~~bash
git clone https://github.com/Altria-casterr/lumos.git
cd lumos/mos_ability
~~~

本仓库只发布源码。以下为上游框架的开发参考，使用前需另行准备本地工具和依赖包。

## Step2、安装依赖项

### 硬件环境
Linux x86_64（Ubuntu 20.04+） 

### python环境安装
```bash
# 切换到相关环境路径
cd requirments

# 使用Conda创建环境
conda create -n xxx python=3.12

# 启用Conda环境
conda activate xxx

# 安装python环境依赖
pip install ability_py-0.4.0-py3-none-any.whl
pip install ability_scaffold-1.2.0-py3-none-any.whl
pip install -r requirements.txt
```

### 能力创建快捷工具安装

```bash
# 切换到相关环境路径
cd requirments

chmod +x openapi-tool
```

### 能力框架快捷使用工具安装

```bash
# 切换到相关环境路径
cd requirments

chmod +x ability_tool
sudo cp ability_tool /usr/local/bin/
```

## Step3、编写新能力
- 新能力（abilities/xxx）创建具体流程请参考[Ability创建流程](docs/Ability_Create.md)

## Step4、能力调用
- 能力调用请参考[Ability能力调用](docs/Galaxea_Ability_Test.md)

## Step5（可选）、MCP调用
- 能力调用请参考[MCP能力调用](docs/Ability_Mcp.md)

# 开发过程中遇到任何问题请联系能力开发组人员进行修改



