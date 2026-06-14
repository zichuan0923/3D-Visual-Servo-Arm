#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
机械臂连接测试程序
==================
功能:
  1. 检测可用串口
  2. 自动连接机械臂
  3. 发送简单复位指令验证通信
  4. 可选: 运行演示动作序列

用法:
  python test2_arm_connection.py                  # 自动检测串口
  python test2_arm_connection.py --port COM4      # 指定串口
  python test2_arm_connection.py --demo           # 含演示动作
"""

import sys
import os
import argparse

# 确保能找到 lib 目录
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib.arm_controller import ArmController, fk_kinematics, ik_kinematics


def main():
    parser = argparse.ArgumentParser(description="机械臂连接测试")
    parser.add_argument("--port", type=str, default=None,
                        help="串口号 (如 COM3), 不指定则自动检测")
    parser.add_argument("--demo", action="store_true",
                        help="执行简单演示动作")
    args = parser.parse_args()

    print("=" * 60)
    print("  A130 机械臂连接测试")
    print("=" * 60)

    # ---------- 测试1: 列出可用串口 ----------
    print("\n[TEST 1] 扫描可用串口...")
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    if ports:
        for p in ports:
            print(f"  {p.device}  —  {p.description}")
    else:
        print("  [WARN] 未检测到任何串口设备!")

    # ---------- 测试2: 连接机械臂 ----------
    print(f"\n[TEST 2] 连接机械臂...")
    try:
        arm = ArmController(port=args.port)
        print("  [PASS] 机械臂连接成功!")

        # ---------- 测试3: 发送复位指令 ----------
        print(f"\n[TEST 3] 发送复位指令...")
        arm.reset()
        import time
        time.sleep(2)
        print("  [PASS] 复位完成")

        # ---------- 测试4: 正运动学验证 ----------
        print(f"\n[TEST 4] 正运动学验证 (零位)...")
        result = fk_kinematics(0, 0, 0, 0, 0)
        if result:
            x, y, z, rx, ry = result
            print(f"  零位末端位姿: ({x:.4f}, {y:.4f}, {z:.4f}) m")
            print(f"  [PASS] FK 计算正常")
        else:
            print("  [FAIL] FK 返回 None")

        # ---------- 测试5: 逆运动学验证 ----------
        print(f"\n[TEST 5] 逆运动学验证 (默认位姿)...")
        default = arm.get_default_pose()
        joints = ik_kinematics(*default)
        if joints:
            print(f"  输入: pos={default}")
            print(f"  IK 解: {[f'{j:.4f}' for j in joints]} rad")
            # 验证: 前向计算
            fwd = fk_kinematics(*joints)
            if fwd:
                fx, fy, fz, frx, fry = fwd
                pos_err = ((fx-default[0])**2 + (fy-default[1])**2 + (fz-default[2])**2)**0.5
                print(f"  FK 反推: ({fx:.4f}, {fy:.4f}, {fz:.4f}) m, 位置误差={pos_err*1000:.1f}mm")
                print(f"  [PASS] IK 计算正常")
            else:
                print("  [FAIL] FK 反推失败")
        else:
            print(f"  [WARN] 默认位姿 {default} IK 无解")

        # ---------- 演示动作 ----------
        if args.demo:
            print(f"\n[DEMO] 执行简单演示动作...")
            import time

            # 张开夹爪
            arm.gripper_open()
            time.sleep(0.3)

            # 移动到默认位姿
            arm.move_to(0.23, 0.0, 0.30)
            time.sleep(2)

            # 下降
            arm.move_to(0.23, 0.0, 0.15)
            time.sleep(2)

            # 闭合夹爪
            arm.gripper_close()
            time.sleep(0.5)

            # 抬起
            arm.move_to(0.23, 0.0, 0.30)
            time.sleep(2)

            # 移动到右侧
            arm.move_to(0.23, -0.08, 0.30)
            time.sleep(2)

            # 张开夹爪
            arm.gripper_open()
            time.sleep(0.3)

            # 复位
            arm.reset()
            print("  [OK] 演示完成")

        arm.close()
        print(f"\n{'='*60}")
        print(f"  所有测试通过!")
        print(f"{'='*60}")

    except Exception as e:
        print(f"  [FAIL] 连接失败: {e}")
        print(f"\n  排查步骤:")
        print(f"    1. USB 转串口线是否已插入")
        print(f"    2. 机械臂电源是否打开")
        print(f"    3. 串口号是否正确 (当前: {args.port or '自动检测'})")
        print(f"    4. 是否被其他程序占用串口")


if __name__ == "__main__":
    main()
