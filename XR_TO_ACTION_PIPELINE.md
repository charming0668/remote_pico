# XR 输入到机械臂执行的数据流

## 数据流总览

```
VR控制器原始位姿 ─→ 坐标系变换 ─→ 增量计算 ─→ 目标位姿合成 ─→ IK求解 ─→ 关节指令下发
     (7D)            (3D旋转)     (Δpos,Δrot)   (pos,quat)     (N关节角)   (硬件/仿真)
```

---

## 第 1 步：采集 XR 原始数据

**来源：** `XrClient` → `xrobotoolkit_sdk`

### 控制器位姿（7维向量）

```
xr_pose = [x, y, z, qx, qy, qz, qw]
           └─────┘  └────────────┘
           位置(3D)  四元数(w,x,y,z 重排后)
```

- SDK 返回格式：`[x, y, z, qx, qy, qz, qw]`（索引 0-6）
- 代码内部重排为 `(w, x, y, z)` 格式供后续计算

### 按键/扳机值（标量 float）

| 键名 | 用途 | 值域 |
|------|------|------|
| `left_grip` / `right_grip` | 激活手臂控制 | 0.0 ~ 1.0（阈值 > 0.9 判定为激活） |
| `left_trigger` / `right_trigger` | 控制夹爪开合 | 0.0（全开）~ 1.0（全闭） |

### 其他输入

- **摇杆** `[x, y]`：移动机器人底盘速度指令
- **B 按钮**：切换数据记录
- **手部追踪** `(27, 7)` 数组：27 个关节的位姿，用于灵巧手控制
- **运动追踪器**：额外追踪设备的 6DOF 位姿

---

## 第 2 步：坐标系变换

**代码位置：** `BaseTeleopController._process_xr_pose()`

XR 设备的坐标系与机器人世界坐标系不一致，需要通过旋转矩阵 `R_headset_world` 对齐：

```python
R_HEADSET_TO_WORLD = [[ 0,  0, -1],
                      [-1,  0,  0],
                      [ 0,  1,  0]]
```

**位置变换：**
```
controller_xyz_world = R_headset_world @ controller_xyz_headset
```

**旋转变换：**
```
R_quat = quaternion_from_matrix(R_headset_world)
controller_quat_world = R_quat × controller_quat_headset × conjugate(R_quat)
```

> 这是标准的四元数相似变换：将控制器旋转从 headset 坐标系旋转到 world 坐标系。

---

## 第 3 步：增量计算（差分）

**核心思路：** 不使用控制器的绝对位姿，而是计算相对于**激活时刻**的位移增量。

### 首次激活（记录参考帧）

按下 Grip 键时，记录当前控制器位姿作为参考：
```
ref_controller_xyz = controller_xyz_world    # 参考位置
ref_controller_quat = controller_quat_world  # 参考旋转
ref_ee_xyz, ref_ee_quat = 当前末端执行器位姿  # 从机器人模型读取
```

### 后续每帧（计算增量）

**位置增量：**
```
delta_xyz = (controller_xyz_world - ref_controller_xyz) × scale_factor
```

**旋转增量（angle-axis 格式）：**
```
delta_q = controller_quat_world × inverse(ref_controller_quat)
delta_rot = quaternion_to_angle_axis(delta_q)   # → [ax·θ, ay·θ, az·θ]
```

> `scale_factor` 用于缩放位移（默认 1.0），可实现"放大/缩小"操控。

---

## 第 4 步：目标位姿合成

将增量叠加到**激活时刻的末端执行器位姿**上：

### 6DOF 模式（`control_mode = "pose"`）

```
target_xyz = ref_ee_xyz + delta_xyz
target_quat = apply_delta_pose(ref_ee_quat, delta_rot)
             → angle_axis_to_quaternion(delta_rot) × ref_ee_quat
```

合成 4×4 齐次变换矩阵作为 IK 目标：
```
T_target = [[R(quat),  xyz],
            [0, 0, 0,   1 ]]
```

### 3DOF 模式（`control_mode = "position"`）

仅使用位置增量，忽略旋转：
```
target_xyz = ref_ee_xyz + delta_xyz
```

---

## 第 5 步：逆运动学求解（IK）

**求解器：** Placo `KinematicsSolver`（基于 QP 二次规划）

### Placo 任务体系

| 任务类型 | 作用 |
|----------|------|
| **Frame Task** | 约束末端连杆的 6DOF 位姿（position 模式下用 Position Task） |
| **Manipulability Task** | 远离奇异位形，保持可操纵性 |
| **Kinetic Energy Regularization** | 最小化动能，使运动平滑 |

### 求解过程

```
1. 读取当前关节角 → 更新 placo_robot.state.q
2. 设置末端执行器任务目标 = T_target（第 4 步输出）
3. 更新运动追踪器任务（如有）
4. solver.solve() → QP 求解，得到新的关节角
```

**输出：** `placo_robot.state.q` — 完整的关节配置向量

---

## 第 6 步：关节指令下发

### 仿真环境（MuJoCo）

```
placo_q ──→ calc_mujoco_qpos_from_placo_q() ──→ mujoco_qpos
                                                      ↓
                                              calc_mujoco_ctrl_from_qpos()
                                                      ↓
                                               mj_data.ctrl（控制信号）
```

关键转换：
- Placo 关节名 → MuJoCo 关节 ID（按名称映射）
- 四元数格式转换：Placo `(x,y,z,w)` ↔ MuJoCo `(w,x,y,z)`

### 硬件环境

关节角直接切片后发送到对应硬件接口：
```python
q_des = placo_robot.state.q[joint_slice]  # 按手臂切片
controller.set_joint_positions(q_des)     # 发送到 CAN/ROS/RTDE
```

---

## 夹爪控制流（并行处理）

```
trigger_value (0.0~1.0) ──→ calc_parallel_gripper_position()
                                    ↓
                    gripper_pos = open_pos + (close_pos - open_pos) × trigger_value
                                    ↓
                              发送到夹爪关节/硬件
```

---

## 完整数据格式汇总

| 数据 | 格式 | 说明 |
|------|------|------|
| XR 控制器位姿 | `[x,y,z, qx,qy,qz,qw]` (7D) | SDK 原始格式 |
| 内部四元数 | `(w,x,y,z)` (4D) | meshcat/Placo 约定 |
| 位置增量 `delta_xyz` | `(3,)` | 世界坐标系下的位移 |
| 旋转增量 `delta_rot` | `(3,)` | angle-axis 格式 |
| 目标位姿 | `4×4` 矩阵或 `(pos, quat)` | 末端执行器目标 |
| Placo 关节配置 `q` | `(N,)` | N = 7(基座) + 关节数 |
| MuJoCo ctrl | `(nu,)` | nu = 执行器数 |
