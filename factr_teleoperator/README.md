# FACTR Dynamixel 遥操作

基于 Dynamixel 舵机的低成本力反馈遥操作，配合 MuJoCo 仿真。

基于 [FACTR](https://github.com/jasonjyliu/factr_teleop)（Jason Jingzhou Liu、Yulong Li）修改与扩展。

## 快速开始

**克隆本仓库时**请带上 submodule（MuJoCo 模型在 [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie)）：

```bash
git clone --recurse-submodules <本仓库地址>
# 若已克隆未带 submodule，执行：
# git submodule update --init --recursive
```

### 使用 pixi（推荐，同时支持仿真与真实机器人）

[pixi](https://pixi.sh) 统一管理 Python 依赖和 C++ 构建工具（包括 libfranka），适合真实机器人测试。

```bash
# 安装 pixi（若尚未安装）
curl -fsSL https://pixi.sh/install.sh | sh

# 在工作区根目录安装所有依赖（Python + C++ 工具链）
cd factr_ws
pixi install

# 生成 Protobuf Python 绑定
pixi run gen-proto

# 运行 MuJoCo 仿真
pixi run sim

# 构建 C++ franka_server（用于真实机器人）
pixi run build-franka-server
```

**真实机器人运行流程：**

```bash
# 机器人控制 PC（172.16.0.1）上执行：
ROBOT_IP=172.16.0.1 pixi run run-franka-server

# FACTR PC（172.16.0.2）上执行：
pixi run real
```

> **注意：** conda-forge 的 `libfranka` 版本为 0.20.x，需要机器人控制器固件 **>= 5.2.0**。
> 若固件版本较低，请在 `pixi.toml` 中将 `libfranka = "*"` 改为 `libfranka = "0.15.*"` 或 `"0.18.*"`。

### 使用 uv（仅仿真）

```bash
# 安装依赖
uv sync

# 运行 MuJoCo 遥操作
uv run python main.py

# 运行硬件测试（示例：连接测试）
uv run python -m test_hardware.test_01_connection
```

## 串口设置（Dynamixel USB）

未配置时打开 USB 串口会报 **Permission denied**。需做一次性配置：

```bash
chmod +x scripts/setup_serial.sh
./scripts/setup_serial.sh
```

脚本会安装 udev 规则（`scripts/99-ftdi-dynamixel.rules`），为 FTDI 设备设置 `GROUP="dialout"`、`MODE="0660"`，并把当前用户加入 `dialout` 组；**脚本里已设置 USB 延迟（latency_timer）**，无需再手动改。

**重要：执行完脚本之后，必须 登出再登录（或重启），并 重新插拔 USB 线**，串口权限和延迟设置才会生效。

- 若使用其他 FTDI 设备，先改 `scripts/99-ftdi-dynamixel.rules` 里的 `ATTRS{serial}=="FTAO51S3"` 再执行脚本。
- 配置 YAML 可继续使用 `/dev/serial/by-id/usb-...` 路径。

## 项目结构

```
Factr_Dynamiexel/
├── main.py                 # 入口
├── pyproject.toml
├── src/
│   ├── factr_teleop/       # 遥操作核心
│   │   ├── configs/        # YAML 配置
│   │   ├── dynamixel/      # Dynamixel 驱动
│   │   ├── factr_teleop.py
│   │   └── factr_teleop_franka_mujoco.py
│   └── python_utils/       # 工具（ZMQ、配置等）
├── scripts/
│   ├── setup_serial.sh     # 串口/udev 一次性配置
│   └── 99-ftdi-dynamixel.rules
├── test_hardware/          # 硬件测试脚本
└── external/
    └── mujoco_menagerie/   # MuJoCo 机器人模型（git submodule，来自 google-deepmind/mujoco_menagerie）
```

更新 submodule：`git submodule update --remote external/mujoco_menagerie`
