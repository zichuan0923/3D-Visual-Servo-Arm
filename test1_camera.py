#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
摄像头测试程序
==============
功能:
  1. 打开摄像头，显示实时画面
  2. 显示分辨率、帧率信息
  3. 按空格截图保存，按 Q 退出

用法:
  python test_camera.py              # 默认摄像头 0
  python test_camera.py --cam 1      # 指定摄像头
"""

import cv2
import argparse
import time
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import open_camera


def main():
    parser = argparse.ArgumentParser(description="摄像头测试")
    parser.add_argument("--cam", type=int, default=None, help="摄像头ID")
    args = parser.parse_args()

    cap = open_camera(args.cam)
    if cap is None:
        return

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)

    print(f"[OK] 摄像头已打开: {w}x{h}, 标称 {fps:.1f} FPS")
    print("  按空格截图  |  按 Q 退出")
    print()

    frame_count = 0
    t_start = time.time()

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        frame_count += 1

        # 计算实际 FPS
        elapsed = time.time() - t_start
        actual_fps = frame_count / elapsed if elapsed > 0 else 0

        # 信息叠加
        cv2.putText(frame, f"Resolution: {w}x{h}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
        cv2.putText(frame, f"FPS: {actual_fps:.1f}", (10, 55),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
        cv2.putText(frame, f"Frames: {frame_count}", (10, 85),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)

        cv2.imshow("Camera Test", frame)

        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            break
        elif key == 32:
            fname = f"screenshot_{int(time.time())}.jpg"
            cv2.imwrite(fname, frame)
            print(f"  [SAVED] {fname}")

    cap.release()
    cv2.destroyAllWindows()
    print(f"\n[OK] 摄像头测试完成 ({frame_count} 帧, {actual_fps:.1f} FPS)")


if __name__ == "__main__":
    main()
