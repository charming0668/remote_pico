#!/usr/bin/env python3
"""Piper 与 XR 控制器坐标系标定脚本。

通过三点标定法确定 XR 控制器坐标系到 Piper 基座坐标系的旋转矩阵 R_xr_to_piper。
标定结果保存为 JSON 文件，供 DualPiperController 运行时加载。

用法:
    # 标定右臂
    python scripts/misc/calibrate_piper_xr.py --arm right --can-port can0

    # 标定左臂
    python scripts/misc/calibrate_piper_xr.py --arm left --can-port can1

    # 双臂都标定
    python scripts/misc/calibrate_piper_xr.py --arm both --left-can can1 --right-can can0

    # 仅打印结果不保存
    python scripts/misc/calibrate_piper_xr.py --arm right --can-port can0 --dry-run
"""

import argparse
import json
import os
import sys
import time

import numpy as np

# 将项目根目录添加到 path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))

from xrobotoolkit_teleop.common.xr_client import XrClient
from xrobotoolkit_teleop.hardware.interface.piper import PiperController
from xrobotoolkit_teleop.utils.geometry import R_HEADSET_TO_WORLD

DEFAULT_CALIB_FILE = "config/piper_calibration.json"


def wait_for_button(xr_client: XrClient, button_name: str, timeout: float = 60.0) -> bool:
    """等待用户按下指定按钮。"""
    print(f"  请按 {button_name} 键确认...")
    start = time.time()
    prev_state = False
    while time.time() - start < timeout:
        state = xr_client.get_button_state_by_name(button_name)
        if state and not prev_state:
            return True
        prev_state = state
        time.sleep(0.05)
    print("  超时！")
    return False


def read_xr_position(xr_client: XrClient, controller_name: str) -> np.ndarray:
    """读取 XR 控制器位置（米），并变换到世界坐标系。"""
    pose = xr_client.get_pose_by_name(controller_name)
    xyz = np.array(pose[:3])
    xyz_world = R_HEADSET_TO_WORLD @ xyz
    return xyz_world


def calibrate_single_arm(
    piper: PiperController,
    xr_client: XrClient,
    controller_name: str,
    arm_name: str,
) -> dict:
    """标定单臂的 XR → Piper 坐标变换。

    三点标定法:
      P0: XR 控制器与 Piper 末端重合点（原点）
      P1: 沿 Piper X 轴方向移动
      P2: 在 Piper XY 平面内移动

    Returns:
        标定数据字典，包含 R_xr_to_piper 和 offset_mm。
    """
    print(f"\n{'='*50}")
    print(f"开始标定 {arm_name}")
    print(f"{'='*50}")

    # 读取 Piper 当前末端位姿
    ee_pose = piper.get_end_pose()
    print(f"Piper 当前末端位姿 (mm, °): X={ee_pose[0]:.1f} Y={ee_pose[1]:.1f} Z={ee_pose[2]:.1f} "
          f"RX={ee_pose[3]:.1f} RY={ee_pose[4]:.1f} RZ={ee_pose[5]:.1f}")

    points_xr = []  # XR 世界坐标系下的点 (米)
    points_piper_direction = []  # Piper 坐标系下的方向参考

    # ── 第 0 点: 参考原点 ──
    print("\n[步骤 1/3] 请将 XR 控制器放到 Piper 末端执行器附近作为参考点。")
    if not wait_for_button(xr_client, "A"):
        raise RuntimeError("标定取消")
    p0_xr = read_xr_position(xr_client, controller_name)
    print(f"  P0 (XR世界, m): {p0_xr}")

    # ── 第 1 点: Piper X 方向 ──
    print("\n[步骤 2/3] 请沿 Piper 基座 X 轴正方向移动 XR 控制器（约 10-20cm）。")
    print("  Piper X 轴方向：面对机械臂时的正前方。")
    if not wait_for_button(xr_client, "A"):
        raise RuntimeError("标定取消")
    p1_xr = read_xr_position(xr_client, controller_name)
    print(f"  P1 (XR世界, m): {p1_xr}")

    # ── 第 2 点: Piper XY 平面 ──
    print("\n[步骤 3/3] 请将 XR 控制器移回 P0 附近，然后沿 Piper Y 轴正方向移动（约 10-20cm）。")
    print("  Piper Y 轴方向：面对机械臂时的左方。")
    if not wait_for_button(xr_client, "A"):
        raise RuntimeError("标定取消")
    p2_xr = read_xr_position(xr_client, controller_name)
    print(f"  P2 (XR世界, m): {p2_xr}")

    # ── 计算旋转矩阵 ──
    # XR 世界坐标系下的基向量
    x_axis = p1_xr - p0_xr
    x_axis_norm = np.linalg.norm(x_axis)
    if x_axis_norm < 0.01:
        raise ValueError(f"P0-P1 距离太短 ({x_axis_norm*1000:.1f}mm)，请重新标定。")
    x_axis = x_axis / x_axis_norm

    temp = p2_xr - p0_xr
    z_axis = np.cross(x_axis, temp)
    z_axis_norm = np.linalg.norm(z_axis)
    if z_axis_norm < 0.001:
        raise ValueError("P2 与 P0-P1 共线，请重新标定。")
    z_axis = z_axis / z_axis_norm

    y_axis = np.cross(z_axis, x_axis)
    y_axis = y_axis / np.linalg.norm(y_axis)

    # R_xr_to_piper: 将 XR 世界坐标系下的向量变换到 Piper 基座坐标系
    # Piper 基座: X=前, Y=左, Z=上
    R_xr_to_piper = np.array([x_axis, y_axis, z_axis])

    # 位置偏移: P0 在 XR 世界坐标系下对应 Piper 基座原点
    offset_mm = (p0_xr * 1000.0).tolist()

    print(f"\n标定结果:")
    print(f"  R_xr_to_piper:\n{R_xr_to_piper}")
    print(f"  offset (mm): {offset_mm}")
    print(f"  行列式 (应为 ±1): {np.linalg.det(R_xr_to_piper):.6f}")

    # 验证正交性
    I_check = R_xr_to_piper @ R_xr_to_piper.T
    ortho_error = np.max(np.abs(I_check - np.eye(3)))
    print(f"  正交性误差: {ortho_error:.6e}")

    return {
        "R_xr_to_piper": R_xr_to_piper.tolist(),
        "offset_mm": offset_mm,
        "piper_ee_ref_mm_deg": ee_pose,
    }


def main():
    parser = argparse.ArgumentParser(description="Piper-XR 坐标系标定")
    parser.add_argument("--arm", choices=["left", "right", "both"], default="right",
                        help="要标定的机械臂")
    parser.add_argument("--can-port", type=str, default="can0",
                        help="单臂时的 CAN 端口（--arm 为 left 或 right 时使用）")
    parser.add_argument("--left-can", type=str, default="can1",
                        help="左臂 CAN 端口（--arm both 时使用）")
    parser.add_argument("--right-can", type=str, default="can0",
                        help="右臂 CAN 端口（--arm both 时使用）")
    parser.add_argument("--output", type=str, default=DEFAULT_CALIB_FILE,
                        help="输出标定文件路径")
    parser.add_argument("--dry-run", action="store_true",
                        help="仅打印结果，不保存文件")
    args = parser.parse_args()

    # 初始化 XR
    print("初始化 XRoboToolkit SDK...")
    xr_client = XrClient()

    calibration_data = {}

    try:
        if args.arm in ("right", "both"):
            can_port = args.right_can if args.arm == "both" else args.can_port
            print(f"\n连接右臂 Piper (CAN: {can_port})...")
            piper_right = PiperController(can_port=can_port, move_speed=20)
            time.sleep(1)
            calib_right = calibrate_single_arm(
                piper_right, xr_client, "right_controller", "right_arm"
            )
            calibration_data["right_arm"] = calib_right
            piper_right.close()

        if args.arm in ("left", "both"):
            can_port = args.left_can if args.arm == "both" else args.can_port
            print(f"\n连接左臂 Piper (CAN: {can_port})...")
            piper_left = PiperController(can_port=can_port, move_speed=20)
            time.sleep(1)
            calib_left = calibrate_single_arm(
                piper_left, xr_client, "left_controller", "left_arm"
            )
            calibration_data["left_arm"] = calib_left
            piper_left.close()

    except Exception as e:
        print(f"\n标定失败: {e}")
        xr_client.close()
        sys.exit(1)

    # 保存结果
    if not args.dry_run:
        os.makedirs(os.path.dirname(args.output) if os.path.dirname(args.output) else ".", exist_ok=True)
        with open(args.output, "w") as f:
            json.dump(calibration_data, f, indent=2)
        print(f"\n标定结果已保存到: {args.output}")
    else:
        print(f"\n[dry-run] 标定结果（未保存）:")
        print(json.dumps(calibration_data, indent=2))

    xr_client.close()
    print("\n标定完成！")


if __name__ == "__main__":
    main()
