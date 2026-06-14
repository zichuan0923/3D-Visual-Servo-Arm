# 核心功能模块
# ============
# arm_controller.py — 机械臂串口控制、正/逆运动学

import cv2


def open_camera(cam_id=None, width=1280, height=720):
    """
    打开摄像头，默认先尝试 cam 1 再尝试 cam 0
    参数:
        cam_id: None=自动检测, 其他值=指定摄像头编号
        width, height: 目标分辨率
    返回: cv2.VideoCapture 对象, 失败返回 None
    """
    if cam_id is not None and cam_id != 0:
        cap = cv2.VideoCapture(cam_id)
        if cap.isOpened():
            print(f"[OK] 摄像头 {cam_id} 已打开")
        else:
            print(f"[ERROR] 无法打开摄像头 {cam_id}")
            return None
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        return cap

    for cid in [1, 0]:
        cap = cv2.VideoCapture(cid)
        if cap.isOpened():
            print(f"[OK] 摄像头 {cid} 已打开 (自动检测)")
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            return cap

    print("[ERROR] 未找到可用摄像头 (cam 0 和 cam 1 均不可用)")
    return None
