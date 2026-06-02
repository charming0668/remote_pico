"""双 Piper 机械臂遥操作控制器。

独立控制器（不继承 BaseTeleopController），参考 DualArmURController 的设计模式。
Piper 固件内置 IK，直接通过 EndPoseCtrl 发送笛卡尔末端位姿。

线程模型:
  - transform_thread: 读取 XR 输入 → 坐标变换 → 计算双臂目标末端位姿和夹爪目标
  - left_arm_thread:  发送左臂末端位姿 + 夹爪指令到 Piper
  - right_arm_thread: 发送右臂末端位姿 + 夹爪指令到 Piper
"""

import json
import os
import threading
import time
from typing import Dict, Optional

import meshcat.transformations as tf
import numpy as np

from xrobotoolkit_teleop.common.xr_client import XrClient
from xrobotoolkit_teleop.hardware.interface.piper import (
    CONTROLLER_DEADZONE,
    DEFAULT_CAN_PORTS,
    DEFAULT_MOVE_SPEED,
    GRIPPER_CLOSE_MM,
    GRIPPER_OPEN_MM,
    PiperController,
)
from xrobotoolkit_teleop.utils.geometry import (
    R_HEADSET_TO_WORLD,
    apply_delta_pose,
    quat_diff_as_angle_axis,
)

# ─── 默认配置 ───────────────────────────────────────────────

DEFAULT_MANIPULATOR_CONFIG = {
    "left_arm": {
        "pose_source": "left_controller",
        "control_trigger": "left_grip",
        "gripper_trigger": "left_trigger",
    },
    "right_arm": {
        "pose_source": "right_controller",
        "control_trigger": "right_grip",
        "gripper_trigger": "right_trigger",
    },
}

# 安全限幅参数
MAX_DELTA_POS_MM = 5.0  # 每帧最大位移 (mm)
MAX_DELTA_ROT_DEG = 5.0  # 每帧最大旋转 (度)

# EMA 滤波系数 (越小越平滑)
EMA_ALPHA = 0.5


def _quat_to_euler_xyz_deg(quat_wxyz: np.ndarray) -> np.ndarray:
    """四元数 (w,x,y,z) → 欧拉角 (RX, RY, RZ) 度。

    使用 XYZ 外旋顺序（与 Piper 的欧拉角约定一致）。
    """
    w, x, y, z = quat_wxyz
    # 旋转矩阵
    R = tf.quaternion_matrix(quat_wxyz)[:3, :3]
    # XYZ 欧拉角提取
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    singular = sy < 1e-6
    if not singular:
        rx = np.arctan2(R[2, 1], R[2, 2])
        ry = np.arctan2(-R[2, 0], sy)
        rz = np.arctan2(R[1, 0], R[0, 0])
    else:
        rx = np.arctan2(-R[1, 2], R[1, 1])
        ry = np.arctan2(-R[2, 0], sy)
        rz = 0.0
    return np.degrees([rx, ry, rz])


def _euler_xyz_deg_to_quat(rpy_deg: np.ndarray) -> np.ndarray:
    """欧拉角 (RX, RY, RZ) 度 → 四元数 (w,x,y,z)。"""
    return tf.quaternion_from_euler(
        np.radians(rpy_deg[0]),
        np.radians(rpy_deg[1]),
        np.radians(rpy_deg[2]),
    )


def _clamp_delta(delta: np.ndarray, max_val: float) -> np.ndarray:
    """限幅：确保向量的模不超过 max_val。"""
    norm = np.linalg.norm(delta)
    if norm > max_val:
        return delta * (max_val / norm)
    return delta


def _load_calibration(calib_file: str) -> Dict[str, np.ndarray]:
    """加载标定文件，返回 {arm_name: R_xr_to_piper (3x3)} 字典。

    如果文件不存在，使用 R_HEADSET_TO_WORLD 作为默认值。
    """
    result = {}

    if calib_file and os.path.exists(calib_file):
        with open(calib_file, "r") as f:
            data = json.load(f)
        for arm_name, arm_data in data.items():
            result[arm_name] = np.array(arm_data["R_xr_to_piper"])
        print(f"已加载标定文件: {calib_file}")
        return result

    # 默认: 使用 R_HEADSET_TO_WORLD
    print(f"未找到标定文件 ({calib_file})，使用默认变换 R_HEADSET_TO_WORLD。")
    for arm_name in DEFAULT_MANIPULATOR_CONFIG.keys():
        result[arm_name] = R_HEADSET_TO_WORLD.copy()
    return result


class DualPiperController:
    """双 Piper 机械臂遥操作控制器。

    通过 XR 控制器的 6DOF 位姿增量控制 Piper 末端执行器，
    Piper 固件内置 IK 求解，直接发送笛卡尔末端位姿指令。
    """

    def __init__(
        self,
        xr_client: XrClient,
        can_ports: Dict[str, str] = DEFAULT_CAN_PORTS,
        manipulator_config: dict = DEFAULT_MANIPULATOR_CONFIG,
        calib_file: str = "config/piper_calibration.json",
        scale_factor: float = 0.5,
        move_speed: int = DEFAULT_MOVE_SPEED,
        control_rate_hz: int = 50,
    ):
        self.xr_client = xr_client
        self.can_ports = can_ports
        self.manipulator_config = manipulator_config
        self.scale_factor = scale_factor
        self.move_speed = move_speed
        self.control_rate_hz = control_rate_hz
        self.dt = 1.0 / control_rate_hz

        # 加载坐标变换
        self.R_xr_to_piper = _load_calibration(calib_file)

        # Piper 硬件接口（延迟初始化）
        self.pipers: Dict[str, PiperController] = {}

        # 目标位姿（由 transform_thread 写入，arm_thread 读取）
        self.target_end_pose: Dict[str, Optional[list]] = {}
        self.target_gripper_mm: Dict[str, float] = {}
        self.arm_active: Dict[str, bool] = {}

        # 参考帧（首次激活时记录）
        self.ref_controller_xyz: Dict[str, Optional[np.ndarray]] = {}
        self.ref_controller_quat: Dict[str, Optional[np.ndarray]] = {}
        self.ref_ee_piper_xyz: Dict[str, Optional[np.ndarray]] = {}
        self.ref_ee_piper_rpy_deg: Dict[str, Optional[np.ndarray]] = {}

        # EMA 滤波的上一次输出
        self.prev_target_xyz: Dict[str, Optional[np.ndarray]] = {}
        self.prev_target_rpy: Dict[str, Optional[np.ndarray]] = {}

        for arm_name in manipulator_config:
            self.target_end_pose[arm_name] = None
            self.target_gripper_mm[arm_name] = GRIPPER_OPEN_MM
            self.arm_active[arm_name] = False
            self.ref_controller_xyz[arm_name] = None
            self.ref_controller_quat[arm_name] = None
            self.ref_ee_piper_xyz[arm_name] = None
            self.ref_ee_piper_rpy_deg[arm_name] = None
            self.prev_target_xyz[arm_name] = None
            self.prev_target_rpy[arm_name] = None

    def _setup_arms(self):
        """初始化双臂 Piper 硬件接口。"""
        for arm_name, can_port in self.can_ports.items():
            print(f"连接 {arm_name} Piper (CAN: {can_port})...")
            self.pipers[arm_name] = PiperController(
                can_port=can_port,
                move_speed=self.move_speed,
            )
            time.sleep(0.5)
        print("双臂 Piper 初始化完成。")

    def _process_xr_pose(self, xr_pose: np.ndarray, arm_name: str):
        """处理 XR 控制器位姿，计算增量。

        Args:
            xr_pose: [x, y, z, qx, qy, qz, qw]
            arm_name: 手臂名称

        Returns:
            (delta_xyz, delta_rot) 在世界坐标系下
        """
        # 提取位置和四元数
        controller_xyz = np.array(xr_pose[:3])
        controller_quat = np.array([
            xr_pose[6],  # w
            xr_pose[3],  # x
            xr_pose[4],  # y
            xr_pose[5],  # z
        ])

        # 变换到世界坐标系
        controller_xyz = R_HEADSET_TO_WORLD @ controller_xyz
        R_transform = np.eye(4)
        R_transform[:3, :3] = R_HEADSET_TO_WORLD
        R_quat = tf.quaternion_from_matrix(R_transform)
        controller_quat = tf.quaternion_multiply(
            tf.quaternion_multiply(R_quat, controller_quat),
            tf.quaternion_conjugate(R_quat),
        )

        # 首次激活：记录参考帧
        if self.ref_controller_xyz[arm_name] is None:
            self.ref_controller_xyz[arm_name] = controller_xyz.copy()
            self.ref_controller_quat[arm_name] = controller_quat.copy()

            # 同时读取 Piper 当前末端位姿作为起始点
            ee_pose = self.pipers[arm_name].get_end_pose()
            self.ref_ee_piper_xyz[arm_name] = np.array(ee_pose[:3])
            self.ref_ee_piper_rpy_deg[arm_name] = np.array(ee_pose[3:])

            # 初始化 EMA 状态
            self.prev_target_xyz[arm_name] = self.ref_ee_piper_xyz[arm_name].copy()
            self.prev_target_rpy[arm_name] = self.ref_ee_piper_rpy_deg[arm_name].copy()

            print(f"  {arm_name} 已激活。Piper 末端: {ee_pose[:3]}")
            return None, None

        # 计算增量
        delta_xyz = (controller_xyz - self.ref_controller_xyz[arm_name]) * self.scale_factor
        delta_rot = quat_diff_as_angle_axis(
            self.ref_controller_quat[arm_name], controller_quat
        )

        return delta_xyz, delta_rot

    def _calc_target_for_arm(self, arm_name: str):
        """计算单臂的目标末端位姿。"""
        config = self.manipulator_config[arm_name]

        # 检查 grip 按键
        grip_val = self.xr_client.get_key_value_by_name(config["control_trigger"])
        active = grip_val > (1.0 - CONTROLLER_DEADZONE)
        self.arm_active[arm_name] = active

        if not active:
            # 未激活：重置参考帧
            if self.ref_controller_xyz[arm_name] is not None:
                print(f"  {arm_name} 已取消激活。")
                self.ref_controller_xyz[arm_name] = None
                self.ref_controller_quat[arm_name] = None
                self.ref_ee_piper_xyz[arm_name] = None
                self.ref_ee_piper_rpy_deg[arm_name] = None
                self.prev_target_xyz[arm_name] = None
                self.prev_target_rpy[arm_name] = None
            return

        # 获取 XR 位姿并计算增量
        xr_pose = self.xr_client.get_pose_by_name(config["pose_source"])
        delta_xyz, delta_rot = self._process_xr_pose(xr_pose, arm_name)

        if delta_xyz is None:
            return  # 首次激活帧，跳过

        # 变换增量到 Piper 坐标系
        R = self.R_xr_to_piper.get(arm_name, R_HEADSET_TO_WORLD)
        delta_xyz_piper = R @ delta_xyz
        delta_rot_piper = R @ delta_rot

        # 限幅（安全）
        delta_xyz_piper = _clamp_delta(delta_xyz_piper, MAX_DELTA_POS_MM)
        delta_rot_piper = _clamp_delta(delta_rot_piper, np.radians(MAX_DELTA_ROT_DEG))

        # 叠加到参考末端位姿
        target_xyz = self.ref_ee_piper_xyz[arm_name] + delta_xyz_piper

        # 旋转: 参考欧拉角(度) → 四元数 → 叠加增量 → 转回欧拉角
        ref_quat = _euler_xyz_deg_to_quat(self.ref_ee_piper_rpy_deg[arm_name])
        angle = np.linalg.norm(delta_rot_piper)
        if angle > 1e-6:
            axis = delta_rot_piper / angle
            delta_quat = tf.quaternion_about_axis(angle, axis)
            target_quat = tf.quaternion_multiply(delta_quat, ref_quat)
        else:
            target_quat = ref_quat.copy()
        target_rpy = _quat_to_euler_xyz_deg(target_quat)

        # EMA 滤波（平滑运动）
        if self.prev_target_xyz[arm_name] is not None:
            target_xyz = EMA_ALPHA * target_xyz + (1 - EMA_ALPHA) * self.prev_target_xyz[arm_name]
            target_rpy = EMA_ALPHA * target_rpy + (1 - EMA_ALPHA) * self.prev_target_rpy[arm_name]

        self.prev_target_xyz[arm_name] = target_xyz.copy()
        self.prev_target_rpy[arm_name] = target_rpy.copy()

        self.target_end_pose[arm_name] = [
            target_xyz[0], target_xyz[1], target_xyz[2],
            target_rpy[0], target_rpy[1], target_rpy[2],
        ]

        # 夹爪: trigger 值线性映射到夹爪行程
        trigger_val = self.xr_client.get_key_value_by_name(config["gripper_trigger"])
        self.target_gripper_mm[arm_name] = (
            GRIPPER_OPEN_MM + (GRIPPER_CLOSE_MM - GRIPPER_OPEN_MM) * trigger_val
        )

    def _transform_thread(self, stop_event: threading.Event):
        """坐标变换线程：读取 XR → 计算目标位姿。"""
        while not stop_event.is_set():
            start_time = time.time()
            for arm_name in self.manipulator_config:
                try:
                    self._calc_target_for_arm(arm_name)
                except Exception as e:
                    print(f"[transform_thread] {arm_name} 计算出错: {e}")
            elapsed = time.time() - start_time
            sleep_time = self.dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
        print("[transform_thread] 已停止。")

    def _arm_control_thread(self, arm_name: str, stop_event: threading.Event):
        """单臂控制线程：发送目标位姿和夹爪指令。"""
        piper = self.pipers[arm_name]
        while not stop_event.is_set():
            start_time = time.time()

            # 发送末端位姿
            target = self.target_end_pose.get(arm_name)
            if target is not None and self.arm_active.get(arm_name, False):
                try:
                    piper.send_end_pose(*target)
                except Exception as e:
                    print(f"[{arm_name}_control] EndPoseCtrl 出错: {e}")

            # 发送夹爪指令
            gripper_mm = self.target_gripper_mm.get(arm_name, GRIPPER_OPEN_MM)
            try:
                piper.set_gripper(gripper_mm)
            except Exception as e:
                print(f"[{arm_name}_control] GripperCtrl 出错: {e}")

            elapsed = time.time() - start_time
            sleep_time = self.dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
        print(f"[{arm_name}_control] 已停止。")

    def _shutdown(self):
        """安全关闭所有 Piper 臂。"""
        for arm_name, piper in self.pipers.items():
            try:
                piper.close()
            except Exception as e:
                print(f"关闭 {arm_name} 时出错: {e}")

    def run(self):
        """主入口：初始化硬件 → 启动线程 → 等待 Ctrl+C。"""
        self._setup_arms()

        stop_event = threading.Event()
        threads = []

        # 坐标变换线程
        threads.append(
            threading.Thread(
                name="transform_thread",
                target=self._transform_thread,
                args=(stop_event,),
            )
        )

        # 每臂独立控制线程
        for arm_name in self.pipers:
            threads.append(
                threading.Thread(
                    name=f"{arm_name}_control_thread",
                    target=self._arm_control_thread,
                    args=(arm_name, stop_event),
                )
            )

        for t in threads:
            t.daemon = True
            t.start()

        print(f"双臂 Piper 遥操作运行中 ({self.control_rate_hz}Hz)。按 Ctrl+C 退出。")
        try:
            while not stop_event.is_set():
                all_alive = all(t.is_alive() for t in threads)
                if not all_alive:
                    print("检测到线程异常退出，正在关闭...")
                    break
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("\n收到 Ctrl+C，正在关闭...")
        finally:
            stop_event.set()
            for t in threads:
                t.join(timeout=2.0)
            self._shutdown()
            print("所有线程已停止，Piper 已断开。")
