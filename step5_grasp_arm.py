#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
步骤5：机械臂视觉抓取主程序
===========================
功能:
  1. 加载标定结果 calib_result.npy (单应矩阵 H)
  2. 加载相机内参 camera_params.npy (畸变矫正)
  3. 连接机械臂 (通过 lib/arm_controller)
  4. 打开摄像头实时显示
  5. 检测目标物体:
       - 有 YOLO 模型 → 自动检测, 显示边界框
       - 无 YOLO 模型 → 手动鼠标点击选目标
  6. 像素坐标 → 畸变矫正 → 单应矩阵 → 机械臂坐标
  7. 执行抓取流程: 靠近 → 下降 → 夹取 → 抬起 → 放置

前提:
  1. 已完成 step1_camera_calibrate.py → camera_params.npy
  2. 已完成 step2_handeye_calibrate.py → calib_result.npy
  3. (可选) 已完成 step4_train_yolo.py → best.pt

用法:
  python step5_grasp_arm.py                        # 默认参数
  python step5_grasp_arm.py --model best.pt        # 使用 YOLO 模型
  python step5_grasp_arm.py --cam 1 --com COM4     # 指定摄像头和串口
  python step5_grasp_arm.py --no-model             # 手动点击模式
"""

import cv2
import numpy as np
import argparse
import time
import os
import sys

# 导入机械臂控制模块 (lib/ 子目录)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib.arm_controller import ArmController, fk_kinematics
from lib import open_camera


# ======================== 配置 ========================
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE       = os.path.join(SCRIPT_DIR, "calib_result.npy")     # 手眼标定结果
CAM_PARAMS_FILE  = os.path.join(SCRIPT_DIR, "camera_params.npy")    # 相机内参 + 畸变系数
DEFAULT_MODEL    = os.path.join(SCRIPT_DIR, "best.pt")

# 抓取参数 (根据实际桌面和物体高度调整)
Z_APPROACH = 0.20   # 接近高度 (物体上方悬停, m)
Z_GRAB     = 0.08   # 抓取高度 (桌面高度 + 物体厚度, m)
Z_LIFT     = 0.22   # 抓起后抬升高度 (m)
GRIP_OPEN  = 0.7    # 夹爪张开值 (rad)
GRIP_CLOSE = -0.5   # 夹爪闭合值 (rad)

# 放置位置 (机械臂基坐标系)
DROP_X = 0.20
DROP_Y = -0.10
DROP_Z = 0.18

# 置信度阈值
CONF_THRESHOLD = 0.25


class VisualGraspSystem:
    """视觉抓取系统主类"""

    def __init__(self, cam_id=None, com_port=None, model_path=None):
        # ---------- 加载手眼标定 ----------
        if not os.path.exists(CALIB_FILE):
            raise FileNotFoundError(
                f"未找到标定文件 {CALIB_FILE}\n"
                f"请先运行 step2_handeye_calibrate.py 完成手眼标定"
            )
        calib = np.load(CALIB_FILE, allow_pickle=True).item()
        self.H = calib["H"]
        self.mean_err = calib.get("mean_error_mm", 0)

        # 从标定数据读取桌面 Z 高度
        z_calib = calib.get("z_calib", Z_GRAB)
        self.z_grab = z_calib
        self.z_approach = z_calib + 0.10  # 接近高度 = 桌面上10cm
        self.z_lift = z_calib + 0.12      # 抬起高度
        print(f"[OK] 手眼标定已加载, 平均误差: {self.mean_err:.1f} mm")
        print(f"     桌面Z={z_calib:.3f}, 接近Z={self.z_approach:.3f}, 抬起Z={self.z_lift:.3f}")

        # ---------- 加载相机内参 ----------
        self.use_undistort = False
        self.camera_matrix = None
        self.dist_coeffs = None
        self.mapx = None
        self.mapy = None

        if os.path.exists(CAM_PARAMS_FILE):
            cam = np.load(CAM_PARAMS_FILE, allow_pickle=True).item()
            self.camera_matrix = cam["camera_matrix"]
            self.dist_coeffs = cam["dist_coeffs"]
            self.use_undistort = True
            print(f"[OK] 相机内参已加载 (重投影误差: {cam.get('mean_error_px', 0):.3f} px)")
        else:
            print(f"[WARN] 未找到相机标定文件 {CAM_PARAMS_FILE}, 跳过畸变矫正")

        # ---------- 连接机械臂 ----------
        try:
            self.arm = ArmController(port=com_port)
            self.arm_connected = True
        except Exception as e:
            print(f"[WARN] 机械臂未连接: {e}")
            print(f"       将进入演示模式 (仅显示坐标, 不控制机械臂)")
            self.arm_connected = False
            self.arm = None

        # ---------- 加载 YOLO 模型 ----------
        self.model = None
        self.model_loaded = False
        if model_path and os.path.exists(model_path):
            try:
                from ultralytics import YOLO
                self.model = YOLO(model_path)
                self.model_loaded = True
                print(f"[OK] YOLO模型已加载: {model_path}")
            except ImportError:
                print("[WARN] ultralytics 未安装, 无法加载 YOLO 模型")
            except Exception as e:
                print(f"[WARN] 模型加载失败: {e}")
        elif model_path:
            print(f"[WARN] 模型文件不存在: {model_path}, 进入手动点击模式")

        if not self.model_loaded:
            print("[INFO] 当前为手动点击模式: 鼠标点击画面即可选目标")

        # ---------- 打开摄像头 ----------
        self.cap = open_camera(cam_id)
        if self.cap is None:
            raise RuntimeError("无法打开摄像头")
        w = int(self.cap.get(3))
        h = int(self.cap.get(4))
        print(f"[OK] 摄像头已打开: {w}x{h}")

        # ---------- 初始化畸变矫正映射表 ----------
        if self.use_undistort:
            self.mapx, self.mapy = cv2.initUndistortRectifyMap(
                self.camera_matrix, self.dist_coeffs, None,
                self.camera_matrix, (w, h), cv2.CV_32FC1
            )
            print(f"[OK] 畸变矫正映射表已初始化")

        # ---------- 状态 ----------
        self.target_pixel = None
        self.target_robot = None
        self.detections = []
        self.grabbing = False
        self.click_mode = not self.model_loaded

        # 鼠标回调
        cv2.namedWindow("Visual Grasp")
        cv2.setMouseCallback("Visual Grasp", self._on_mouse)

    def _on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self.click_mode:
            self.target_pixel = (x, y)

    def undistort_frame(self, frame):
        if self.use_undistort and self.mapx is not None:
            return cv2.remap(frame, self.mapx, self.mapy, cv2.INTER_LINEAR)
        return frame

    def pixel_to_robot(self, u, v):
        """
        像素坐标 → 机械臂基坐标系 (桌面平面)
        Eye-to-Hand 固定相机流水线:
          畸变矫正 → 单应矩阵 H → 机械臂(x,y)
        """
        px = np.array([[[u, v]]], dtype=np.float32)
        result = cv2.perspectiveTransform(px, self.H)[0][0]
        return float(result[0]), float(result[1])

    def _run_yolo(self, frame):
        self.detections = []
        results = self.model(frame, verbose=False)

        for r in results:
            boxes = r.boxes
            if boxes is None:
                continue
            for box in boxes:
                conf = float(box.conf[0])
                if conf < CONF_THRESHOLD:
                    continue
                cls_id = int(box.cls[0])
                name = self.model.names.get(cls_id, str(cls_id))
                xyxy = box.xyxy[0].cpu().numpy()
                x1, y1, x2, y2 = map(int, xyxy)

                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2

                self.detections.append({
                    "name": name,
                    "conf": conf,
                    "box": (x1, y1, x2, y2),
                    "center": (cx, cy),
                })

        if self.detections and not self.click_mode:
            best = max(self.detections, key=lambda d: d["conf"])
            self.target_pixel = best["center"]

    def _draw_overlay(self, frame):
        h, w = frame.shape[:2]

        for det in self.detections:
            x1, y1, x2, y2 = det["box"]
            cx, cy = det["center"]
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            label = f"{det['name']} {det['conf']:.2f}"
            cv2.putText(frame, label, (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.circle(frame, (cx, cy), 4, (0, 0, 255), -1)

        if self.target_pixel:
            u, v = self.target_pixel
            cv2.circle(frame, (u, v), 8, (0, 255, 255), 2)
            cv2.line(frame, (u - 15, v), (u + 15, v), (0, 255, 255), 2)
            cv2.line(frame, (u, v - 15), (u, v + 15), (0, 255, 255), 2)

            rx, ry = self.pixel_to_robot(u, v)
            self.target_robot = (rx, ry)
            cv2.putText(frame, f"Robot: ({rx:.3f}, {ry:.3f}) m",
                        (u + 20, v - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        status_lines = [
            "MODE: YOLO Auto" if self.model_loaded else "MODE: Manual Click",
            f"Target: {self.target_robot}" if self.target_robot else "Target: None",
            f"Arm: {'CONNECTED' if self.arm_connected else 'DEMO ONLY'}",
        ]
        for i, line in enumerate(status_lines):
            cv2.putText(frame, line, (10, 25 + i * 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)

        shortcuts = [
            "G=Grab  |  R=Reset  |  O=Open Gripper  |  C=Close Gripper",
            "ESC=Quit |  Mode:" + ("Auto" if self.model_loaded else "Click"),
        ]
        for i, text in enumerate(shortcuts):
            cv2.putText(frame, text, (10, h - 15 - (1 - i) * 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        return frame

    def grab_sequence(self):
        """执行完整抓取流程: 接近 → 下降 → 闭合 → 抬起 → 放置 → 松开 → 回中"""
        if not self.target_robot:
            print("[ERROR] 未选择目标")
            return False
        if not self.arm_connected:
            print("[DEMO] 演示模式 - 模拟抓取")
            print(f"       模拟: 移动到 {self.target_robot}")
            return True

        rx, ry = self.target_robot
        z_grab = self.z_grab
        z_approach = self.z_approach
        z_lift = self.z_lift

        # 俯仰联动: Z低时爪子下倾
        def _ry(z):
            if z >= 0.25:
                return 0.0
            elif z <= 0.10:
                return 1.0
            else:
                return (0.25 - z) / 0.15 * 1.0

        print("\n" + "=" * 40)
        print(f"  开始抓取: ({rx:.3f}, {ry:.3f})")
        print("=" * 40)

        print(f"  1. 打开夹爪, 移动到 ({rx:.3f}, {ry:.3f}, {z_approach:.3f})")
        self.arm.gripper_open()
        time.sleep(0.3)
        self.arm.move_to(rx, ry, z_approach)
        time.sleep(2)

        print(f"  2. 下降抓取 ({rx:.3f}, {ry:.3f}, {z_grab:.3f})")
        self.arm.move_to(rx, ry, z_grab, ry=_ry(z_grab))
        time.sleep(2.0)

        print(f"  3. 闭合夹爪")
        self.arm.gripper_close()
        time.sleep(1.5)

        print(f"  4. 抬起 ({rx:.3f}, {ry:.3f}, {z_lift:.3f})")
        self.arm.move_to(rx, ry, z_lift)
        time.sleep(2.0)

        print(f"  5. 移动到放置点 ({DROP_X:.3f}, {DROP_Y:.3f}, {z_lift:.3f})")
        self.arm.move_to(DROP_X, DROP_Y, z_lift)
        time.sleep(2.0)

        print(f"  6. 下降放置 ({DROP_X:.3f}, {DROP_Y:.3f}, {z_grab:.3f})")
        self.arm.move_to(DROP_X, DROP_Y, z_grab, ry=_ry(z_grab))
        time.sleep(1.5)

        print(f"  7. 松开夹爪")
        self.arm.gripper_open()
        time.sleep(1.0)

        print(f"  8. 抬起")
        self.arm.move_to(DROP_X, DROP_Y, z_approach)
        time.sleep(1.5)

        print("  [OK] 抓取完成!\n")
        return True

    def run(self):
        print("\n" + "=" * 60)
        print("  步骤5：视觉抓取 — 操作说明:")
        if self.model_loaded:
            print("  - 自动检测目标 (置信度最高者)")
        else:
            print("  - 鼠标点击画面选择目标")
        print("  - G 键: 执行抓取")
        print("  - O 键: 张开夹爪")
        print("  - C 键: 闭合夹爪")
        print("  - R 键: 机械臂复位")
        print("  - ESC: 退出")
        print("=" * 60)
        print("\n按任意键开始...")
        # 先抓一帧显示，否则窗口空白
        ret, frame = self.cap.read()
        if ret:
            frame = self.undistort_frame(frame)
            frame = self._draw_overlay(frame)
            cv2.imshow("Visual Grasp", frame)
        cv2.waitKey(0)

        fps_counter = 0
        fps_timer = time.time()
        fps_display = 0.0

        while True:
            ret, frame = self.cap.read()
            if not ret:
                break

            frame_undist = self.undistort_frame(frame)

            if self.model_loaded:
                self._run_yolo(frame_undist)

            frame = self._draw_overlay(frame_undist)

            fps_counter += 1
            if fps_counter >= 10:
                elapsed = time.time() - fps_timer
                fps_display = fps_counter / elapsed if elapsed > 0 else 0
                fps_counter = 0
                fps_timer = time.time()

            cv2.putText(frame, f"FPS: {fps_display:.1f}",
                        (frame.shape[1] - 180, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)

            cv2.imshow("Visual Grasp", frame)
            key = cv2.waitKey(1) & 0xFF

            if key == 27:  # ESC
                break
            elif key == ord('g'):
                self.grabbing = True
                self.grab_sequence()
                self.grabbing = False
            elif key == ord('o'):
                if self.arm_connected:
                    self.arm.gripper_open()
                    print("[OK] 夹爪已张开")
                else:
                    print("[DEMO] 模拟: 夹爪张开")
            elif key == ord('c'):
                if self.arm_connected:
                    self.arm.gripper_close()
                    print("[OK] 夹爪已闭合")
                else:
                    print("[DEMO] 模拟: 夹爪闭合")
            elif key == ord('r'):
                if self.arm_connected:
                    self.arm.reset()
                else:
                    print("[DEMO] 模拟: 机械臂复位")

        self.cleanup()

    def cleanup(self):
        self.cap.release()
        cv2.destroyAllWindows()
        if self.arm_connected and self.arm:
            self.arm.close()
        print("[OK] 程序退出")


def main():
    parser = argparse.ArgumentParser(description="步骤5：视觉抓取")
    parser.add_argument("--cam", type=int, default=None, help="摄像头ID")
    parser.add_argument("--com", type=str, default=None, help="串口号 (如 COM3)")
    parser.add_argument("--model", type=str, default=DEFAULT_MODEL,
                        help="YOLO模型路径")
    parser.add_argument("--no-model", action="store_true",
                        help="不使用YOLO模型, 手动点击模式")
    args = parser.parse_args()

    model_path = None if args.no_model else args.model

    try:
        system = VisualGraspSystem(
            cam_id=args.cam,
            com_port=args.com,
            model_path=model_path,
        )
        system.run()
    except Exception as e:
        print(f"[ERROR] {e}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()
