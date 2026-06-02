"""双 Piper 机械臂遥操作入口脚本。

用法:
    # 默认配置运行
    python scripts/hardware/teleop_dual_piper_hardware.py

    # 自定义 CAN 端口和参数
    python scripts/hardware/teleop_dual_piper_hardware.py \
        --left-can can1 --right-can can0 \
        --scale-factor 0.3 --move-speed 30 --control-rate-hz 50

    # 无标定文件时使用默认坐标变换
    python scripts/hardware/teleop_dual_piper_hardware.py --calib-file ""
"""

import tyro

from xrobotoolkit_teleop.common.xr_client import XrClient
from xrobotoolkit_teleop.hardware.dual_piper_controller import (
    DEFAULT_MANIPULATOR_CONFIG,
    DualPiperController,
)
from xrobotoolkit_teleop.hardware.interface.piper import DEFAULT_CAN_PORTS


def main(
    left_can: str = DEFAULT_CAN_PORTS["left_arm"],
    right_can: str = DEFAULT_CAN_PORTS["right_arm"],
    calib_file: str = "config/piper_calibration.json",
    scale_factor: float = 0.5,
    move_speed: int = 50,
    control_rate_hz: int = 50,
):
    """运行双 Piper 机械臂遥操作。

    Args:
        left_can: 左臂 CAN 端口名称。
        right_can: 右臂 CAN 端口名称。
        calib_file: 坐标标定文件路径（留空使用默认变换）。
        scale_factor: XR 位移缩放因子（0.5 = XR 移动 1m → Piper 移动 0.5m）。
        move_speed: Piper 末端控制速度百分比 (0-100)。
        control_rate_hz: 控制频率 (Hz)。
    """
    print("=" * 50)
    print("双 Piper 机械臂遥操作")
    print("=" * 50)
    print(f"  左臂 CAN: {left_can}")
    print(f"  右臂 CAN: {right_can}")
    print(f"  标定文件: {calib_file or '(使用默认)'}")
    print(f"  缩放因子: {scale_factor}")
    print(f"  移动速度: {move_speed}%")
    print(f"  控制频率: {control_rate_hz} Hz")
    print("=" * 50)

    # 初始化 XR SDK
    xr_client = XrClient()

    # 创建控制器
    controller = DualPiperController(
        xr_client=xr_client,
        can_ports={"left_arm": left_can, "right_arm": right_can},
        manipulator_config=DEFAULT_MANIPULATOR_CONFIG,
        calib_file=calib_file,
        scale_factor=scale_factor,
        move_speed=move_speed,
        control_rate_hz=control_rate_hz,
    )

    # 运行（阻塞直到 Ctrl+C）
    controller.run()

    xr_client.close()


if __name__ == "__main__":
    tyro.cli(main)
