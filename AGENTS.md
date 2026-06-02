# AGENTS.md

本文件为 Qoder (qoder.com) 在此仓库中工作时提供指导。

## 环境搭建与常用命令

### 环境安装（仅支持 Ubuntu 22.04/24.04）

```bash
# 推荐方式：使用 Conda
bash setup_conda.sh --conda xr-robotics   # 创建 conda 环境
conda activate xr-robotics
bash setup_conda.sh --install              # 安装依赖及本体包

# 或系统 Python 安装
bash setup.sh
```

安装脚本会克隆 `dependencies/` 目录下的 XRoboToolkit SDK 和 ARX R5 SDK，然后以 `pip install -e .` 安装本项目。

**Piper 机械臂额外依赖：**
```bash
pip install -e piper_sdk/piper_sdk/   # 安装 Piper SDK（需单独安装，不在 pyproject.toml 中）
```

### 运行仿真

```bash
# MuJoCo 仿真（双 UR5e）
python scripts/simulation/teleop_dual_ur5e_mujoco.py

# Placo 可视化（ARX X7S）
python scripts/simulation/teleop_x7s_placo.py

# Shadow Hand MuJoCo 仿真
python scripts/simulation/teleop_shadow_hand_mujoco.py

# 灵巧手 Placo 仿真
python scripts/simulation/teleop_inspire_hand_placo.py
```

### 运行硬件控制

```bash
python scripts/hardware/teleop_dual_ur5e_hardware.py           # 双 UR5e + Dynamixel 头部
python scripts/hardware/teleop_dual_ur5e_hardware.py --reset   # 重置手臂到初始位置
python scripts/hardware/teleop_dual_ur5e_hardware.py --visualize_placo  # 带 Placo 可视化
python scripts/hardware/teleop_dual_arx_r5_hardware.py         # ARX R5 双臂
python scripts/hardware/teleop_r1lite_hardware.py              # Galaxea R1 Lite 人形机器人
python scripts/hardware/teleop_dual_piper_hardware.py          # 双 Piper 机械臂（需先安装 piper_sdk）
```

### 坐标标定（Piper）

```bash
# 标定右臂
python scripts/misc/calibrate_piper_xr.py --arm right --can-port can0
# 标定双臂
python scripts/misc/calibrate_piper_xr.py --arm both --left-can can1 --right-can can0
```

### 代码格式化

```bash
black .   # 行宽 120，配置在 pyproject.toml 中
```

### 数据日志分析

```bash
python scripts/misc/test_data_log_analysis.py logs/<robot_name>/teleop_log_YYYYMMDD_HHMMSS_<session_id>.pkl
```

## 架构概览

### 分层控制器设计

项目核心是基于继承的控制器分层架构：

```
BaseTeleopController (抽象基类，xrobotoolkit_teleop/common/base_teleop_controller.py)
├── PlacoTeleopController (纯 Placo 可视化仿真)
├── MujocoTeleopController (MuJoCo 物理仿真)
└── HardwareTeleopController (硬件抽象基类，xrobotoolkit_teleop/common/base_hardware_teleop_controller.py)
    ├── ARXR5TeleopController
    └── GalaxeaR1LiteTeleopController
```

**注意：** `DualArmURController` 和 `DualPiperController` 是独立的实现（未继承基类），有自己的线程模型。`DualPiperController` 不需要 URDF/Placo（Piper 固件内置 IK）。

### 控制流程

1. **XR 输入采集** → `XrClient` 从 VR/AR 设备读取控制器位姿、按键、扳机、摇杆、手部追踪、运动追踪器数据
2. **位姿处理** → `_process_xr_pose()` 将 XR 控制器位姿转换为相对于 `R_headset_world` 的增量位移和旋转（angle-axis）
3. **IK 求解** → Placo `KinematicsSolver` 根据末端执行器任务（Frame Task 或 Position Task）求解关节角
4. **指令下发** → `_send_command()` 将求解结果发送到仿真引擎或硬件接口
5. **并发执行** → 硬件控制器使用多线程（IK线程、控制线程、数据记录线程、相机线程）

### 关键抽象方法（子类必须实现）

| 方法 | 用途 |
|------|------|
| `_robot_setup()` | 初始化后端（连接机器人/启动仿真） |
| `_update_robot_state()` | 读取当前关节状态并更新 `placo_robot.state.q` |
| `_send_command()` | 将目标关节角发送到机器人/仿真 |
| `_get_link_pose(link_name)` | 获取指定连杆的世界坐标系位姿 |
| `run()` | 主循环入口 |

硬件控制器额外需要实现：`_initialize_camera()`, `_get_robot_state_for_logging()`, `_get_camera_frame_for_logging()`, `_shutdown_robot()`

### manipulator_config 字典

这是定义遥操作任务的核心配置，每个末端执行器一个键值对：

```python
{
    "right_arm": {
        "link_name": "right_link6",         # URDF 中的末端连杆名
        "pose_source": "right_controller",   # XR 位姿来源
        "control_trigger": "right_grip",     # 激活控制的按键
        "control_mode": "pose",              # 可选: "pose"(6DOF) 或 "position"(3DOF)
        "gripper_config": {                  # 可选：夹爪配置
            "type": "parallel",
            "gripper_trigger": "right_trigger",
            "joint_names": ["right_joint7"],
            "open_pos": [4.9],
            "close_pos": [0.0],
        },
        "motion_tracker": {                  # 可选：额外运动追踪器
            "serial": "DEVICE_SERIAL",
            "link_target": "link4",
        },
        "vis_target": "right_target",        # 可选：MuJoCo 中的可视化目标体
    },
}
```

### 硬件接口层

`xrobotoolkit_teleop/hardware/interface/` 包含底层硬件通信封装：

| 文件 | 用途 |
|------|------|
| `universal_robots.py` | UR 机器人 RTDE 接口 + Robotiq 夹爪 |
| `arx_r5.py` | ARX R5 机械臂 CAN 总线接口 |
| `galaxea.py` | Galaxea A1X 手臂 + R1 Lite 底盘/躯干 ROS 接口 |
| `dynamixel.py` | Dynamixel 舵机控制 |
| `realsense.py` | RealSense 相机接口 |
| `ros_camera.py` | ROS 话题相机接口 |
| `base_camera.py` | 相机接口抽象基类 |
| `robotiq_gripper.py` | Robotiq 2F-85 夹爪 Modbus 接口 |
| `piper.py` | Piper 机械臂 CAN 总线接口（EndPoseCtrl 末端位姿控制） |

### 线程模型（HardwareTeleopController）

硬件控制器 `run()` 启动以下守护线程：
- **IK 线程** (`_ik_thread`)：读取机器人状态 → 更新夹爪目标 → `_pre_ik_update()` 钩子 → IK 求解 → 可视化
- **控制线程** (`_control_thread`)：以 `control_rate_hz` 频率发送指令到硬件
- **数据记录线程** (`_data_logging_thread`)：以 `log_freq` 频率记录，通过 B 键切换开关
- **相机线程** (`_camera_thread`)：管理相机生命周期和图像流显示

### 线程模型（DualPiperController）

Piper 双臂控制器使用 3 线程（不需要 Placo IK）：
- **坐标变换线程** (`transform_thread`)：读取 XR 输入 → 坐标变换（XR→Piper 基座）→ 计算双臂目标末端位姿和夹爪目标
- **左臂控制线程**：以 `control_rate_hz` 频率发送左臂 `EndPoseCtrl` + 夹爪指令
- **右臂控制线程**：以 `control_rate_hz` 频率发送右臂 `EndPoseCtrl` + 夹爪指令

Piper 固件内置 IK，直接接受笛卡尔末端位姿指令（`EndPoseCtrl(X,Y,Z,RX,RY,RZ)`，单位: 0.001mm / 0.001° 欧拉角）。首次运行需执行坐标标定脚本 `scripts/misc/calibrate_piper_xr.py`。

### MuJoCo 与 Placo 的状态同步

`mujoco_utils.py` 提供 MuJoCo qpos 和 Placo（Pinocchio）关节配置之间的双向转换。关键点：
- MuJoCo 使用四元数格式 `(w, x, y, z)`，Pinocchio/Placo 使用 `(x, y, z, w)`
- 浮动基座（floating_base）模型的基座自由度需要特殊处理
- 仿真需要同时提供 `.xml`（MuJoCo）和 `.urdf`（Placo）文件，关节名需保持一致

### 资源路径

`path_utils.py` 定义 `ASSET_PATH` 指向 `assets/` 目录。所有 URDF 加载必须使用绝对路径。

### 灵巧手支持

`dex_hand_utils.py` 提供手部追踪到灵巧手（Shadow Hand、Inspire Hand）的重定向（retargeting），使用 `dex_retargeting` 库。包含 PICO 手部关节索引到 MediaPipe 索引的映射，以及 `DexHandTracker` 类。

## 添加新机器人

1. 选择合适的基类继承（仿真用 `MujocoTeleopController`/`PlacoTeleopController`，硬件用 `HardwareTeleopController`）。如果机器人固件内置 IK（如 Piper），可参考 `DualPiperController` 做独立实现
2. 实现所有抽象方法（独立控制器则自行实现控制逻辑）
3. 如需新硬件接口，在 `hardware/interface/` 中添加封装类
4. 在 `assets/` 中放置 URDF 文件（Placo IK 求解必需）；如需 MuJoCo 仿真，还需对应的 `.xml` 文件。内置 IK 的机器人无需 URDF
5. 定义 `manipulator_config` 字典
6. 在 `scripts/simulation/` 或 `scripts/hardware/` 中创建入口脚本

## 开发约定

- **代码风格**：PEP 8，使用 `black` 格式化，行宽 120
- **命名**：变量和函数用 `snake_case`，类用 `PascalCase`
- **Placo 版本**：使用 `placo==0.9.4`
- **数据日志格式**：pickle 文件（`.pkl`），存储在 `logs/<robot_name>/` 下
- **VR 按键映射**：Grip 键激活手臂控制（阈值 > 0.9），Trigger 控制夹爪（0.0=全开，1.0=全闭），B 键切换数据记录，右摇杆点击丢弃当前记录
