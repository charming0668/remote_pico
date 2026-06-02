import math
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

from piper_sdk import C_PiperInterface_V2

# ─── 常量定义 ───────────────────────────────────────────────

DEFAULT_CAN_PORTS: Dict[str, str] = {"left_arm": "can0", "right_arm": "can1"}

# Piper 初始末端位姿 (mm, degrees)，来自 piper_fk.py init_pos
PIPER_HOME_POSE_MM_DEG = [55.0, 0.0, 205.0, 0.0, 85.0, 0.0]

# 夹爪参数 (mm)
GRIPPER_OPEN_MM = 80.0  # 全开行程，需实测确认
GRIPPER_CLOSE_MM = 0.0  # 全闭行程
GRIPPER_EFFORT = 1000  # 夹爪力矩 (0.001 N·m 单位)

# 遥操作参数
DEFAULT_MOVE_SPEED = 50  # MotionCtrl_2 速度百分比 (0-100)，保守值
CONTROLLER_DEADZONE = 0.1


class PiperController:
    """单条 Piper 机械臂的硬件接口封装。

    对 C_PiperInterface_V2 做薄封装，提供统一的 API 风格。
    末端位姿控制通过 EndPoseCtrl（Piper 固件内置 IK），
    位置单位 mm，旋转单位度（欧拉角 RX, RY, RZ）。
    """

    def __init__(self, can_port: str = "can0", move_speed: int = DEFAULT_MOVE_SPEED):
        """初始化 Piper 机械臂连接。

        Args:
            can_port: CAN 端口名称，如 "can0"。双臂需使用不同端口。
            move_speed: 末端控制速度百分比 (0-100)。
        """
        self.can_port = can_port
        self.move_speed = move_speed

        self.piper = C_PiperInterface_V2(can_port)
        self.piper.ConnectPort()

        # 等待使能
        print(f"[Piper {can_port}] 等待使能...")
        while not self.piper.EnablePiper():
            time.sleep(0.01)
        print(f"[Piper {can_port}] 使能完成。")

        # 使能夹爪
        self.piper.GripperCtrl(0, GRIPPER_EFFORT, 0x01, 0)

        # 切换到末端控制模式: CAN控制(0x01), MOVE P(0x00)
        self._set_end_pose_mode()

    def _set_end_pose_mode(self):
        """设置末端位姿控制模式（每次发送 EndPoseCtrl 前需调用）。"""
        self.piper.MotionCtrl_2(0x01, 0x00, self.move_speed, 0x00)

    def send_end_pose(
        self,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        rx_deg: float,
        ry_deg: float,
        rz_deg: float,
    ):
        """发送末端位姿命令。

        自动将 mm/度 转换为 Piper 所需的 0.001mm/0.001度 整数格式。

        Args:
            x_mm: X 坐标 (mm)
            y_mm: Y 坐标 (mm)
            z_mm: Z 坐标 (mm)
            rx_deg: 绕 X 轴旋转 (度)
            ry_deg: 绕 Y 轴旋转 (度)
            rz_deg: 绕 Z 轴旋转 (度)
        """
        self._set_end_pose_mode()
        X = round(x_mm * 1000)
        Y = round(y_mm * 1000)
        Z = round(z_mm * 1000)
        RX = round(rx_deg * 1000)
        RY = round(ry_deg * 1000)
        RZ = round(rz_deg * 1000)
        self.piper.EndPoseCtrl(X, Y, Z, RX, RY, RZ)

    def get_end_pose(self) -> List[float]:
        """读取当前末端位姿。

        Returns:
            [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]
            位置单位 mm，旋转单位度。
        """
        msg = self.piper.GetArmEndPoseMsgs()
        ep = msg.end_pose
        return [
            ep.X_axis / 1000.0,
            ep.Y_axis / 1000.0,
            ep.Z_axis / 1000.0,
            ep.RX_axis / 1000.0,
            ep.RY_axis / 1000.0,
            ep.RZ_axis / 1000.0,
        ]

    def get_joint_positions(self) -> List[float]:
        """读取当前关节角度。

        Returns:
            6 个关节角度 (弧度)。
        """
        msg = self.piper.GetArmJointMsgs()
        js = msg.joint_state
        return [
            math.radians(js.joint_1 / 1000.0),
            math.radians(js.joint_2 / 1000.0),
            math.radians(js.joint_3 / 1000.0),
            math.radians(js.joint_4 / 1000.0),
            math.radians(js.joint_5 / 1000.0),
            math.radians(js.joint_6 / 1000.0),
        ]

    def set_gripper(self, angle_mm: float, effort: int = GRIPPER_EFFORT):
        """控制夹爪开合。

        Args:
            angle_mm: 夹爪开度 (mm)，0 = 全闭，GRIPPER_OPEN_MM = 全开。
            effort: 夹爪力矩 (0.001 N·m 单位)。
        """
        angle_int = max(0, round(angle_mm * 1000))
        self.piper.GripperCtrl(angle_int, effort, 0x01, 0)

    def get_gripper_state(self) -> Tuple[float, float]:
        """读取夹爪状态。

        Returns:
            (angle_mm, effort): 夹爪开度 (mm) 和当前力矩。
        """
        msg = self.piper.GetArmGripperMsgs()
        gs = msg.gripper_state
        angle_mm = gs.grippers_angle / 1000.0 / 1000.0  # µm → mm
        return (angle_mm, gs.grippers_effort)

    def close(self):
        """安全关闭：切待机模式后断开端口。"""
        try:
            self.piper.MotionCtrl_2(0x00, 0x00, 0, 0x00)
            time.sleep(0.1)
            self.piper.DisconnectPort()
            print(f"[Piper {self.can_port}] 已断开。")
        except Exception as e:
            print(f"[Piper {self.can_port}] 关闭时出错: {e}")

    def __del__(self):
        """确保资源释放。"""
        try:
            self.close()
        except Exception:
            pass
