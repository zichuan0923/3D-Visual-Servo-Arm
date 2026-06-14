#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
步骤2：手眼标定程序 (Eye-to-Hand)
===================================
功能:
  1. 可选加载相机内参，标定过程实时畸变矫正
  2. 连接摄像头 + 机械臂（串口），显示实时画面
  3. 键盘控制机械臂移动到桌面9个位置
  4. 按空格拍照 → 鼠标点击画面中的标记点 → 自动记录机械臂坐标
  5. 计算单应矩阵 H 并保存 calib_result.npy

坐标转换流水线 (Eye-to-Hand 固定相机):
  原始像素(u,v) → 畸变矫正 → 矫正后像素(u',v') → 单应矩阵H → 机械臂平面坐标(x,y)

用法:
  python step2_handeye_calibrate.py                                    # 不连机械臂
  python step2_handeye_calibrate.py --com COM4                         # 指定串口
  python step2_handeye_calibrate.py --arm                              # 自动检测串口
  python step2_handeye_calibrate.py --cam 1 --arm --com COM4           # 全部指定
  
键盘控制机械臂:
  W / X       Y 轴前后 (±0.02m)
  A / D       X 轴左右 (±0.02m)  
  Q / E       Z 轴升降 (±0.02m)
  R           机械臂复位
"""

import cv2
import numpy as np
import argparse
import os
import sys
import time
import math

# 导入机械臂模块
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib.arm_controller import ArmController


# ======================== 配置 ========================
GRID_ROWS = 2
GRID_COLS = 2
SAVE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_result.npy")
STEP_NORMAL  = 0.02   # 普通步长 (m)
STEP_FINE    = 0.005  # 微调步长 (m)


def mouse_callback(event, x, y, flags, param):
    state = param
    if event == cv2.EVENT_LBUTTONDOWN and state["waiting_click"]:
        state["pixel"] = (x, y)
        state["clicked"] = True
        state["waiting_click"] = False


def main():
    parser = argparse.ArgumentParser(description="步骤2：手眼标定")
    parser.add_argument("--cam", type=int, default=None, help="摄像头ID (默认自动检测)")
    parser.add_argument("--camera-params", type=str, default="camera_params.npy",
                        help="相机内参文件路径")
    parser.add_argument("--arm", action="store_true",
                        help="连接机械臂 (自动检测串口)")
    parser.add_argument("--com", type=str, default=None,
                        help="机械臂串口号 (如 COM4)")
    args = parser.parse_args()

    # ------------------ 加载相机内参 ------------------
    camera_matrix = None
    dist_coeffs = None
    mapx = mapy = None
    use_undistort = False

    if os.path.exists(args.camera_params):
        cam = np.load(args.camera_params, allow_pickle=True).item()
        camera_matrix = cam["camera_matrix"]
        dist_coeffs = cam["dist_coeffs"]
        use_undistort = True
        print(f"[OK] 已加载相机内参: {args.camera_params}")
        print(f"     重投影误差: {cam.get('mean_error_px', 0):.3f} px")
    else:
        print(f"[INFO] 未找到 {args.camera_params}, 跳过畸变矫正")

    # ------------------ 连接机械臂 ------------------
    arm = None
    arm_position = [0.23, 0.0, 0.30]  # 默认起始位置 (x,y,z)

    if args.com:
        # 指定端口
        try:
            arm = ArmController(port=args.com)
            print(f"[OK] 机械臂已连接")
            arm.reset()
            time.sleep(1.5)
        except Exception as e:
            print(f"[WARN] 机械臂连接失败: {e}")
            arm = None
    elif args.arm:
        # 自动检测
        try:
            arm = ArmController(port=None)
            print(f"[OK] 机械臂已连接")
            arm.reset()
            time.sleep(1.5)
        except Exception as e:
            print(f"[WARN] 机械臂连接失败: {e}")
            arm = None
    else:
        # 无 --arm 参数，也尝试自动连接，失败静默跳过
        try:
            arm = ArmController(port=None)
            print(f"[OK] 机械臂已连接 (自动检测)")
            arm.reset()
            time.sleep(1.5)
        except Exception:
            arm = None

    if arm is None:
        print("[INFO] 未连接机械臂，将手动输入坐标")
        print("       按空格键后终端输入机械臂坐标(x y)")
    else:
        print("[INFO] 键盘控制机械臂: W/X=Y  A/D=X  Q/E=Z  O/P=夹爪  R=复位")
        print("       (Z<0.25时爪子自动下倾)  空格键拍照")

    # ------------------ 打开摄像头 ------------------
    from lib import open_camera
    cap = open_camera(args.cam)
    if cap is None:
        return

    w = int(cap.get(3))
    h = int(cap.get(4))
    print(f"[OK] 摄像头已打开: {w}x{h}")

    if use_undistort:
        mapx, mapy = cv2.initUndistortRectifyMap(
            camera_matrix, dist_coeffs, None,
            camera_matrix, (w, h), cv2.CV_32FC1
        )
        print(f"[OK] 畸变矫正映射表已初始化")

    cv2.namedWindow("Calibration")
    state = {"waiting_click": False, "clicked": False, "pixel": None}
    cv2.setMouseCallback("Calibration", mouse_callback, state)

    # ------------------ 收集标定点 ------------------
    pixel_points = []
    robot_points = []
    z_calib = 0.08  # 标定时的 Z 高度 (桌面平面)
    total = GRID_ROWS * GRID_COLS
    current = 0
    last_arm_move = 0

    print("\n" + "=" * 60)
    print("  步骤2：四点手眼标定向导")
    print("=" * 60)
    print()
    print("操作步骤:")
    print(f"  1. 键盘移动机械臂末端到桌面标定位置")
    print(f"  2. 按空格键拍照 → 鼠标点击画面中末端位置")
    print(f"  3. 坐标自动记录，无需手动输入")
    print(f"  4. 重复 {total} 次，标定自动完成")
    if arm:
        print(f"\n  初始位置: ({arm_position[0]:.3f}, {arm_position[1]:.3f}, {arm_position[2]:.3f})")
    print()

    # 俯仰联动：Z越低爪子越下倾
    Z_LEVEL = 0.25
    Z_STEEP = 0.10
    MAX_RY   = 1.0

    def compute_ry(zz):
        if zz >= Z_LEVEL:
            return 0.0
        elif zz <= Z_STEEP:
            return MAX_RY
        else:
            return (Z_LEVEL - zz) / (Z_LEVEL - Z_STEEP) * MAX_RY

    while current < total:
        ret, frame = cap.read()
        if not ret:
            continue

        if use_undistort and mapx is not None:
            frame = cv2.remap(frame, mapx, mapy, cv2.INTER_LINEAR)

        h_cur, w_cur = frame.shape[:2]

        # 网格引导
        for i in range(1, GRID_COLS):
            x_line = int(w_cur * i / GRID_COLS)
            cv2.line(frame, (x_line, 0), (x_line, h_cur), (0, 255, 0), 1)
        for i in range(1, GRID_ROWS):
            y_line = int(h_cur * i / GRID_ROWS)
            cv2.line(frame, (0, y_line), (w_cur, y_line), (0, 255, 0), 1)

        # 信息叠加
        cv2.putText(frame, f"Point {current+1}/{total}  |  SPACE to capture",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.putText(frame, f"Robot: X={arm_position[0]:.3f}  Y={arm_position[1]:.3f}  Z={arm_position[2]:.3f}",
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 1)
        if current > 0:
            cv2.putText(frame, f"Collected: {current}",
                        (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        if arm:
            shortcuts = [
                "W/X=Y  A/D=X  Q/E=Z  O/P=Grip  R=Reset",
                "SPACE=Capture  ESC=Quit",
            ]
        else:
            shortcuts = [
                "SPACE=Capture (terminal input)  ESC=Quit",
            ]
        for i, text in enumerate(shortcuts):
            cv2.putText(frame, text, (10, h_cur - 15 - (1 - i) * 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        for px, py in pixel_points:
            cv2.circle(frame, (px, py), 5, (0, 0, 255), -1)

        cv2.imshow("Calibration", frame)
        key = cv2.waitKey(1) & 0xFF

        # ---------- 键盘控制机械臂 ----------
        if arm and time.time() - last_arm_move > 0.15:
            moved = False
            step = STEP_NORMAL
            prev_pos = arm_position.copy()  # 备份，失败时回退

            if key == ord('w') or key == ord('W'):
                arm_position[1] -= step
                moved = True
            elif key == ord('x') or key == ord('X'):
                arm_position[1] += step
                moved = True
            elif key == ord('a') or key == ord('A'):
                arm_position[0] += step
                moved = True
            elif key == ord('d') or key == ord('D'):
                arm_position[0] -= step
                moved = True
            elif key == ord('q') or key == ord('Q'):
                arm_position[2] += step
                moved = True
            elif key == ord('e') or key == ord('E'):
                arm_position[2] -= step
                moved = True
            elif key == ord('r') or key == ord('R'):
                arm.reset()
                arm_position = [0.23, 0.0, 0.30]
                print("  [RESET] 机械臂已复位")
                time.sleep(1.5)
                continue
            elif key == ord('o') or key == ord('O'):
                arm.gripper_open()
                print("  [GRIP] 夹爪张开")
                time.sleep(0.3)
                continue
            elif key == ord('p') or key == ord('P'):
                arm.gripper_close()
                print("  [GRIP] 夹爪闭合")
                time.sleep(0.3)
                continue

            if moved:
                ry = compute_ry(arm_position[2])
                result = arm.move_to(arm_position[0], arm_position[1], arm_position[2], ry=ry)
                if result is None:
                    arm_position = prev_pos  # 回退
                    print(f"  [WARN] 不可达, 位置已回退")
                else:
                    print(f"  [MOVE] → ({arm_position[0]:.3f}, {arm_position[1]:.3f}, {arm_position[2]:.3f}) ry={math.degrees(ry):+.0f}°")
                last_arm_move = time.time()
                continue  # 跳过拍照处理

        # ---------- ESC 退出 ----------
        if key == 27:
            print("\n用户中断")
            break

        # ---------- 空格: 拍照 + 记录坐标 ----------
        if key == 32:
            if arm:
                rx, ry = arm_position[0], arm_position[1]
                z_calib = arm_position[2]  # 记录当前 Z
                print(f"\n  [AUTO] 机械臂当前坐标: ({rx:.3f}, {ry:.3f}, z={z_calib:.3f})")
            else:
                # 手动输入
                while True:
                    try:
                        inp = input(f"\n  Point {current+1}: 请输入机械臂末端坐标(x y): ").strip()
                        parts = inp.split()
                        if len(parts) >= 2:
                            rx, ry = float(parts[0]), float(parts[1])
                            break
                        print("    请输入两个数, 如: 0.23 0.0")
                    except ValueError:
                        print("    格式错误，重新输入")
                    except KeyboardInterrupt:
                        cv2.destroyAllWindows()
                        return

            # 等待鼠标点击
            frozen = frame.copy()
            cv2.putText(frozen, f"Click arm tip on image (x={rx:.3f} y={ry:.3f})",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            cv2.putText(frozen, "ESC = skip / retry",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (100, 100, 100), 1)

            state["waiting_click"] = True
            state["clicked"] = False
            state["pixel"] = None

            while not state["clicked"]:
                display = frozen.copy()
                if state["waiting_click"]:
                    cv2.putText(display, ">>> Click NOW <<<",
                                (10, h_cur - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                cv2.imshow("Calibration", display)
                if cv2.waitKey(1) & 0xFF == 27:
                    state["waiting_click"] = False
                    state["pixel"] = None
                    break

            if state["pixel"] is not None:
                u, v = state["pixel"]
                pixel_points.append((u, v))
                robot_points.append((rx, ry))
                current += 1
                print(f"  [OK] Point {current}: 像素({u},{v}) ↔ 机械臂({rx:.3f},{ry:.3f})")
            else:
                print("  [SKIP] 跳过此点")

    cap.release()
    cv2.destroyAllWindows()

    # ------------------ 计算单应矩阵 ------------------
    print("\n" + "=" * 60)
    print("  计算单应矩阵")
    print("=" * 60)

    if len(pixel_points) < 4:
        print(f"[ERROR] 至少需要4个点，当前只有 {len(pixel_points)}")
        return

    pixel_arr = np.array(pixel_points, dtype=np.float32).reshape(-1, 1, 2)
    robot_arr = np.array(robot_points, dtype=np.float32).reshape(-1, 1, 2)

    H, mask = cv2.findHomography(pixel_arr, robot_arr, cv2.RANSAC, 5.0)

    if H is None:
        print("[ERROR] 单应矩阵计算失败")
        return

    print(f"\n  单应矩阵 H ({len(pixel_points)} 个点):\n")
    print(f"  {H[0]}")
    print(f"  {H[1]}")
    print(f"  {H[2]}")

    errors = []
    for i in range(len(pixel_points)):
        px = np.array([[[pixel_points[i][0], pixel_points[i][1]]]], dtype=np.float32)
        pred = cv2.perspectiveTransform(px, H)[0][0]
        err = np.linalg.norm(pred - np.array(robot_points[i]))
        errors.append(err)
        print(f"  Point {i+1}: 实际({robot_points[i][0]:.3f},{robot_points[i][1]:.3f}) "
              f"→ 反推({pred[0]:.3f},{pred[1]:.3f}), 误差={err*1000:.1f}mm")

    mean_err = np.mean(errors) * 1000
    max_err = np.max(errors) * 1000
    print(f"\n  平均误差: {mean_err:.1f} mm")
    print(f"  最大误差: {max_err:.1f} mm")

    if mean_err > 10:
        print(f"\n  [WARNING] 平均误差 {mean_err:.0f}mm > 10mm，建议重新标定")
    else:
        print(f"\n  [OK] 精度良好, 平均误差 {mean_err:.0f}mm")

    save_data = {
        "H": H,
        "pixel_points": pixel_points,
        "robot_points": robot_points,
        "num_points": len(pixel_points),
        "mean_error_mm": mean_err,
        "z_calib": z_calib,     # 标定时的桌面 Z 高度
        "camera_calibrated": use_undistort,
        "camera_params_file": args.camera_params if use_undistort else None,
    }

    np.save(SAVE_FILE, save_data, allow_pickle=True)
    print(f"\n  [SAVED] 标定结果已保存到: {SAVE_FILE}")
    print(f"  坐标转换: 像素(u,v) → cv2.perspectiveTransform(H) → 机械臂(x,y)")
    print(f"\n  >>> 下一步: cd yolo_training && python step3_convert_dataset.py ...")

    # 关闭机械臂
    if arm:
        arm.close()


if __name__ == "__main__":
    main()
