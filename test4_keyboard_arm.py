#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
键盘控制机械臂测试程序
======================
功能:
  1. 自动连接机械臂（串口）
  2. 键盘实时控制末端移动
  3. 终端显示当前位置

键盘控制:
  W / X       Y 轴前后
  A / D       X 轴左右
  Q / E       Z 轴升降
  R           机械臂复位
  O           张开夹爪
  C           闭合夹爪
  ESC         退出

用法:
  python test4_keyboard_arm.py                    # 自动检测串口
  python test4_keyboard_arm.py --com COM4         # 指定串口
  python test4_keyboard_arm.py --step 0.01        # 自定义步长(默认0.02m)
"""

import sys
import os
import time
import argparse
import math

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib.arm_controller import ArmController, ik_kinematics


def main():
    parser = argparse.ArgumentParser(description="键盘控制机械臂测试")
    parser.add_argument("--com", type=str, default=None, help="串口号 (如 COM4)")
    parser.add_argument("--step", type=float, default=0.02, help="移动步长 m (默认0.02)")
    args = parser.parse_args()

    step = args.step

    # 连接机械臂
    print("=" * 50)
    print("  键盘控制机械臂测试")
    print("=" * 50)
    print(f"[INFO] 步长: {step:.3f} m")

    try:
        arm = ArmController(port=args.com)
        print("[OK] 机械臂已连接")
    except Exception as e:
        print(f"[FAIL] 连接失败: {e}")
        return

    # 初始位置
    arm.reset()
    time.sleep(1.5)

    x = 0.23
    y = 0.0
    z = 0.30

    # 俯仰联动：Z越低爪子越下倾
    Z_LEVEL = 0.25   # 高于此，爪子水平 (ry=0)
    Z_STEEP = 0.10   # 低于此，爪子最大下倾
    MAX_RY   = 1.0   # 最大下倾角 (rad, ~57°)

    def compute_ry(zz):
        """ZZ → 自动算出俯仰角 ry"""
        if zz >= Z_LEVEL:
            return 0.0
        elif zz <= Z_STEEP:
            return MAX_RY
        else:
            return (Z_LEVEL - zz) / (Z_LEVEL - Z_STEEP) * MAX_RY

    def move():
        ry = compute_ry(z)
        joints = arm.move_to(x, y, z, rx=0, ry=ry)
        if joints is None:
            print(f"  [WARN] 位置 ({x:.3f},{y:.3f},{z:.3f}) 自动ry={math.degrees(ry):+.0f}° 不可达")
            return False
        degs = [f"{math.degrees(j):+6.1f}°" for j in joints]
        print(f"  [IK] Z={z:.3f}, 自动ry={math.degrees(ry):+.0f}°, J1~J5 = {', '.join(degs)}")
        return True

    print(f"\n  初始位置: ({x:.3f}, {y:.3f}, {z:.3f}), 自动ry={math.degrees(compute_ry(z)):.0f}°")
    print(f"\n  按键一览:")
    print(f"    W/X = Y±{step:.3f}    A/D = X±{step:.3f}    Q/E = Z±{step:.3f}")
    print(f"    (Z<{Z_LEVEL:.2f}时爪子自动下倾, 越低倾角越大)")
    print(f"    R = 复位    O/P = 夹爪开/闭    ESC = 退出")
    print(f"\n  开始控制...\n")

    # 先移动到初始位置
    arm.move_to(x, y, z, rx=0, ry=compute_ry(z))
    time.sleep(1.5)

    last_move = 0
    running = True

    while running:
        try:
            cmd = input("  > ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if time.time() - last_move < 0.15:
            continue

        if cmd in ('w',):
            y -= step
            label = f"Y- → ({x:.3f}, {y:.3f}, {z:.3f})"
        elif cmd in ('x',):
            y += step
            label = f"Y+ → ({x:.3f}, {y:.3f}, {z:.3f})"
        elif cmd in ('a',):
            x += step
            label = f"X+ → ({x:.3f}, {y:.3f}, {z:.3f})"
        elif cmd in ('d',):
            x -= step
            label = f"X- → ({x:.3f}, {y:.3f}, {z:.3f})"
        elif cmd in ('q',):
            z += step
            label = f"Z+ → ({x:.3f}, {y:.3f}, {z:.3f})"
        elif cmd in ('e',):
            z -= step
            label = f"Z- → ({x:.3f}, {y:.3f}, {z:.3f})"
        elif cmd in ('r',):
            arm.reset()
            x, y, z = 0.23, 0.0, 0.30
            print(f"  [RESET] 机械臂已复位")
            time.sleep(1.5)
            continue
        elif cmd in ('o',):
            arm.gripper_open()
            print(f"  [GRIP] 夹爪张开")
            time.sleep(0.3)
            continue
        elif cmd in ('p',):
            arm.gripper_close()
            print(f"  [GRIP] 夹爪闭合")
            time.sleep(0.3)
            continue
        elif cmd in ('esc', 'quit', 'exit'):
            break
        elif cmd == '':
            continue
        else:
            print(f"  [INFO] 未知命令: {cmd}")
            print(f"         可用: w/x/a/d/q/e 移动, r 复位, o/p 夹爪, esc 退出")
            continue

        print(f"  [MOVE] {label}")
        if move():
            last_move = time.time()
        else:
            # 不可达，回退坐标
            if cmd in ('w',):    y += step
            elif cmd in ('x',):  y -= step
            elif cmd in ('a',):  x -= step
            elif cmd in ('d',):  x += step
            elif cmd in ('q',):  z -= step
            elif cmd in ('e',):  z += step

    arm.close()
    print("\n[OK] 测试结束")


if __name__ == "__main__":
    main()
