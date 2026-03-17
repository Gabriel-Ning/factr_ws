#!/usr/bin/env python3
"""测试 6: 关节校准偏移量计算

Writes joint_offsets into the target config yaml so that when the leader arm
is physically at the calibration pose, computed joint positions equal
calibration_joint_pos.

Usage:
  # Calibrate for MuJoCo sim (default):
  python -m test_hardware.test_06_calibration

  # Calibrate for real Franka:
  python -m test_hardware.test_06_calibration --config src/factr_teleop/configs/franka_real.yaml
"""
import os
import sys
import argparse
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ruamel.yaml import YAML
from ruamel.yaml.comments import CommentedSeq
from test_hardware.common import (
    separator, DEFAULT_CONFIG, DEFAULT_REAL_CONFIG,
    create_teleop, safe_shutdown, wait_for_enter,
)
import numpy as np


def main():
    parser = argparse.ArgumentParser(description="Leader arm joint offset calibration")
    parser.add_argument(
        "--config",
        type=str,
        default=DEFAULT_CONFIG,
        help="Path to the YAML config file to write offsets into "
             f"(default: franka_mujoco.yaml, use --config {DEFAULT_REAL_CONFIG} for real)",
    )
    args = parser.parse_args()
    config_path = args.config

    separator("测试 6: 校准偏移量")
    print(f"目标配置文件: {config_path}")
    print("\n将 Leader 臂移动到校准位姿: [0°, -45°, 0°, -135°, 0°, 90°, 0°]")
    wait_for_enter("摆好位姿后按 Enter 开始校准...")

    teleop = create_teleop(config_path=config_path, force_recalibrate=True)
    if teleop is None:
        return

    try:
        joint_offsets = teleop.joint_offsets
        print(f"\n计算得到的偏移量:")
        print(f"  offsets (rad): {[f'{x:.4f}' for x in joint_offsets]}")
        print(f"  offsets (π/2): {[f'{int(np.round(x/(np.pi/2)))}*π/2' for x in joint_offsets]}")

        arm_pos, _, _, _ = teleop.get_leader_joint_states()
        cal_pos = teleop.calibration_joint_pos
        print(f"\n校准后关节位置 (rad): {[f'{x:.4f}' for x in arm_pos]}")
        print(f"校准后关节位置 (deg): {[f'{np.degrees(x):.1f}' for x in arm_pos]}")
        print(f"期望校准位置   (deg): {[f'{np.degrees(x):.1f}' for x in cal_pos]}")

        error = np.abs(arm_pos - cal_pos)
        max_err = np.max(error)
        max_err_deg = np.degrees(max_err)
        print(f"\n最大校准误差: {max_err_deg:.2f}°")
        if max_err < np.radians(10):
            print("[OK] 校准精度良好")
        elif max_err < np.radians(15):
            print("[OK] 校准可接受（误差 < 15°）")
        else:
            print("[WARN] 校准误差较大，请重新摆放 Leader 臂后再试")

        if max_err < np.radians(15):
            yaml = YAML()
            yaml.preserve_quotes = True
            with open(config_path) as f:
                cfg = yaml.load(f)
            cfg.setdefault("dynamixel", {})
            offsets_list = CommentedSeq([round(float(x), 6) for x in joint_offsets])
            offsets_list.fa.set_flow_style()
            cfg["dynamixel"]["joint_offsets"] = offsets_list

            # Record the raw gripper servo position at the calibration pose.
            # This is used as the "neutral / open" reference for the OPEN/CLOSE
            # threshold decision in update_communication.
            gripper_zero_pos = float(joint_offsets[-1])
            cfg.setdefault("gripper_teleop", {})
            cfg["gripper_teleop"]["gripper_zero_pos"] = round(gripper_zero_pos, 6)
            print(f"  gripper_zero_pos (rad): {gripper_zero_pos:.4f}")

            with open(config_path, "w") as f:
                yaml.dump(cfg, f)
            print(f"\n[OK] offset 已写入配置 {config_path}")
        else:
            print(f"\n[SKIP] 误差过大，offset 未写入。请重新摆放后再试。")
    finally:
        print("\n正在安全关闭...")
        safe_shutdown(teleop)

    os._exit(0)


if __name__ == "__main__":
    main()

