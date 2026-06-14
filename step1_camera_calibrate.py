#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
步骤1：相机内参标定程序 (棋盘格法)
==================================
功能:
  1. 实时显示摄像头画面
  2. 按空格拍照，自动检测棋盘格角点
  3. 采集 20+ 张不同角度的棋盘格图片
  4. 使用 OpenCV calibrateCamera 计算内参矩阵 + 畸变系数
  5. 保存 camera_params.npy 供后续步骤使用

棋盘格要求 (课程规定):
  - 每个方格边长 20mm
  - 表面平整、无反光

用法:
  python step1_camera_calibrate.py                     # 默认 8x6 棋盘格
  python step1_camera_calibrate.py --cols 9 --rows 7   # 自定义棋盘格
  python step1_camera_calibrate.py --square 20          # 方格边长(mm)
"""

import cv2
import numpy as np
import argparse
import os
import sys
import glob

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import open_camera

# ======================== 配置 ========================
SAVE_FILE = "camera_params.npy"      # 标定结果保存文件
IMG_DIR   = "calib_images"           # 标定图片临时存储
MIN_IMAGES = 20                      # 最少采集张数


def main():
    parser = argparse.ArgumentParser(description="步骤1：相机内参标定")
    parser.add_argument("--cam", type=int, default=None, help="摄像头ID")
    parser.add_argument("--cols", type=int, default=8,
                        help="棋盘格内角点列数 (默认: 8)")
    parser.add_argument("--rows", type=int, default=11,
                        help="棋盘格内角点行数 (默认: 11)")
    parser.add_argument("--square", type=float, default=20.0,
                        help="方格边长 mm (默认: 20)")
    parser.add_argument("--from-images", type=str, default=None,
                        help="从已有图片文件夹标定 (不拍照)")
    args = parser.parse_args()

    pattern_size = (args.cols, args.rows)
    square_size = args.square

    print("=" * 60)
    print("  步骤1：相机内参标定 - 棋盘格法")
    print("=" * 60)
    print(f"  棋盘格: {args.cols} x {args.rows} (内角点)")
    print(f"  方格边长: {square_size} mm")
    print()

    if args.from_images:
        calibrate_from_images(args.from_images, pattern_size, square_size)
        return

    calibrate_live(args.cam, pattern_size, square_size)


def calibrate_live(cam_id, pattern_size, square_size):
    """实时拍照采集标定"""
    cap = open_camera(cam_id)
    if cap is None:
        return

    w = int(cap.get(3))
    h = int(cap.get(4))
    print(f"[OK] 摄像头: {w}x{h}")

    os.makedirs(IMG_DIR, exist_ok=True)
    for f in glob.glob(f"{IMG_DIR}/*.jpg"):
        os.remove(f)

    print()
    print("操作说明:")
    print(f"  1. 手持棋盘格，在摄像头前变换不同角度/位置")
    print(f"  2. 画面中出现彩色角点标记时，按空格拍照")
    print(f"  3. 至少采集 {MIN_IMAGES} 张，建议 25-30 张")
    print(f"  4. 按 Q 或采集够 {MIN_IMAGES} 张后自动开始标定")
    print(f"  5. 标定完按 ESC 退出")
    print()

    collected = 0
    calibrating = False
    calib_done = False
    camera_matrix = None
    dist_coeffs = None

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        found, corners = cv2.findChessboardCorners(
            gray, pattern_size,
            flags=cv2.CALIB_CB_ADAPTIVE_THRESH +
                  cv2.CALIB_CB_NORMALIZE_IMAGE +
                  cv2.CALIB_CB_FAST_CHECK
        )

        display = frame.copy()

        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners_sub = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            cv2.drawChessboardCorners(display, pattern_size, corners_sub, found)
            cv2.putText(display, "READY - Press SPACE to capture",
                        (10, h - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.rectangle(display, (0, 0), (w, 70), (0, 0, 0), -1)
        cv2.putText(display, f"Collected: {collected}/{MIN_IMAGES}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1)

        if calibrating:
            cv2.putText(display, "Calibrating...",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
        elif calib_done:
            cv2.putText(display, "DONE! Mean error shown below",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)

        if calib_done and camera_matrix is not None:
            dst = cv2.undistort(frame, camera_matrix, dist_coeffs)
            small_h = h // 2
            small_w = w // 2
            orig_small = cv2.resize(frame, (small_w, small_h))
            dst_small = cv2.resize(dst, (small_w, small_h))
            display = np.vstack([
                np.hstack([orig_small, dst_small]),
                display[small_h:, :]
            ])
            cv2.putText(display, "Original",
                        (10, small_h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            cv2.putText(display, "Undistorted",
                        (small_w + 10, small_h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow("Camera Calibration", display)
        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            break

        if key == 32 and found and not calibrating:
            fname = os.path.join(IMG_DIR, f"calib_{collected:03d}.jpg")
            cv2.imwrite(fname, frame)
            collected += 1
            print(f"  [OK] {fname}  ({collected}/{MIN_IMAGES})")

        if key == 27:
            if calib_done:
                break

        if collected >= MIN_IMAGES and not calibrating and not calib_done:
            print(f"\n  [INFO] 已采集 {collected} 张, 开始标定...")
            calibrating = True
            camera_matrix, dist_coeffs, error = do_calibrate(
                IMG_DIR, pattern_size, square_size
            )
            calibrating = False
            calib_done = True

    cap.release()
    cv2.destroyAllWindows()

    if not calib_done and collected >= 5:
        print(f"\n  [INFO] 已采集 {collected} 张, 手动标定...")
        do_calibrate(IMG_DIR, pattern_size, square_size)


def calibrate_from_images(img_dir, pattern_size, square_size):
    """从已有图片文件夹标定"""
    print(f"[INFO] 从文件夹标定: {img_dir}")
    do_calibrate(img_dir, pattern_size, square_size)


def do_calibrate(img_dir, pattern_size, square_size):
    """执行相机标定，返回 (camera_matrix, dist_coeffs, error)"""
    cols, rows = pattern_size

    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_size

    obj_points = []
    img_points = []
    img_shape = None

    images = sorted(glob.glob(f"{img_dir}/*.jpg")) + \
             sorted(glob.glob(f"{img_dir}/*.png"))

    print(f"\n  处理 {len(images)} 张图片...")
    valid = 0

    for fname in images:
        img = cv2.imread(fname)
        if img is None:
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img_shape = gray.shape[::-1]

        found, corners = cv2.findChessboardCorners(
            gray, pattern_size,
            flags=cv2.CALIB_CB_ADAPTIVE_THRESH +
                  cv2.CALIB_CB_NORMALIZE_IMAGE +
                  cv2.CALIB_CB_FAST_CHECK
        )

        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners_sub = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            obj_points.append(objp)
            img_points.append(corners_sub)
            valid += 1
        else:
            print(f"  [SKIP] {os.path.basename(fname)} - 未检测到棋盘格")

    if valid < 5:
        print(f"\n[ERROR] 仅 {valid} 张检测成功, 至少需要5张")
        return None, None, None

    print(f"\n  [OK] {valid}/{len(images)} 张检测成功")

    print("  计算内参...")
    ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, img_shape, None, None
    )

    mean_error = 0
    for i in range(len(obj_points)):
        img_proj, _ = cv2.projectPoints(
            obj_points[i], rvecs[i], tvecs[i],
            camera_matrix, dist_coeffs
        )
        error = cv2.norm(img_points[i], img_proj, cv2.NORM_L2) / len(img_proj)
        mean_error += error

    mean_error /= len(obj_points)

    print(f"\n{'='*60}")
    print(f"  标定结果")
    print(f"{'='*60}")
    print(f"  图像尺寸: {img_shape[0]} x {img_shape[1]}")
    print(f"  有效图片: {valid}")
    print(f"  重投影误差: {mean_error:.4f} px")
    print(f"\n  内参矩阵 K:")
    print(f"  [{camera_matrix[0][0]:.2f},  {camera_matrix[0][1]:.4f},  {camera_matrix[0][2]:.2f}]")
    print(f"  [{camera_matrix[1][0]:.4f},  {camera_matrix[1][1]:.2f},  {camera_matrix[1][2]:.2f}]")
    print(f"  [{camera_matrix[2][0]:.4f},  {camera_matrix[2][1]:.4f},  {camera_matrix[2][2]:.4f}]")
    print(f"\n  畸变系数 (k1,k2,p1,p2,k3):")
    print(f"  {dist_coeffs.ravel()}")
    print(f"\n  fx = {camera_matrix[0][0]:.2f}   fy = {camera_matrix[1][1]:.2f}")
    print(f"  cx = {camera_matrix[0][2]:.2f}   cy = {camera_matrix[1][2]:.2f}")

    if mean_error < 0.5:
        print(f"\n  [GOOD] 重投影误差 {mean_error:.3f} < 0.5 px, 标定质量好")
    elif mean_error < 1.0:
        print(f"\n  [OK] 重投影误差 {mean_error:.3f} < 1.0 px, 标定可接受")
    else:
        print(f"\n  [WARN] 重投影误差 {mean_error:.3f} >= 1.0 px, 建议重新标定")

    save_data = {
        "camera_matrix": camera_matrix,
        "dist_coeffs": dist_coeffs,
        "image_size": img_shape,
        "mean_error_px": mean_error,
        "square_size_mm": square_size,
        "pattern_size": pattern_size,
    }

    np.save(SAVE_FILE, save_data, allow_pickle=True)
    print(f"\n  [SAVED] 标定结果已保存: {SAVE_FILE}")
    print(f"\n  >>> 下一步: python step2_handeye_calibrate.py --camera-params camera_params.npy")

    return camera_matrix, dist_coeffs, mean_error


if __name__ == "__main__":
    main()
