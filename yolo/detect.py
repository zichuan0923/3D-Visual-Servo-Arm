"""
YOLOv8 推理脚本 — A130 机械臂实时检测
支持: 摄像头 / 图片 / 视频
"""
import os
os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"

import cv2
from ultralytics import YOLO
import argparse


MODEL_PATH = r"C:\Users\超级fufu大王\Desktop\rzks\yolo\runs\a130_detect\weights\last.pt"



def detect_camera(model, cam_id=1, width=1280, height=720):
    """摄像头实时检测"""
    cap = cv2.VideoCapture(cam_id)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 30)

    if not cap.isOpened():
        print(f"无法打开摄像头 {cam_id}")
        return

    print(f"摄像头已打开 — 按 Q 退出")
    print(f"分辨率: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}")

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        results = model(frame, conf=0.5, iou=0.5, imgsz=640, verbose=False)
        annotated = results[0].plot(
            conf=True,
            labels=True,
            boxes=True,
        )

        # FPS 显示
        speed = results[0].speed if hasattr(results[0], "speed") else {}
        fps = speed.get("inference", 0)
        real_fps = 1000 / fps if fps > 0 else 0
        cv2.putText(annotated, f"FPS: {real_fps:.0f}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        cv2.imshow("A130 Detection", annotated)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


def detect_image(model, img_path):
    """单张图片检测"""
    results = model(img_path, conf=0.5, iou=0.5, imgsz=640)
    annotated = results[0].plot(conf=True, labels=True, boxes=True)

    cv2.imshow("Detection", annotated)
    print("按任意键退出...")
    cv2.waitKey(0)
    cv2.destroyAllWindows()


def detect_video(model, video_path):
    """视频文件检测"""
    cap = cv2.VideoCapture(video_path)
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        results = model(frame, conf=0.5, iou=0.5, imgsz=640, verbose=False)
        annotated = results[0].plot(conf=True, labels=True, boxes=True)
        cv2.imshow("Video Detection", annotated)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cap.release()
    cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description="A130 机械臂目标检测")
    parser.add_argument("--source", "-s", type=str, default="0",
                        help="0=摄像头 / 图片路径 / 视频路径")
    parser.add_argument("--cam", type=int, default=0, help="摄像头 ID")
    parser.add_argument("--conf", type=float, default=0.5, help="置信度阈值")
    parser.add_argument("--model", type=str, default=MODEL_PATH, help="模型路径")
    args = parser.parse_args()

    print(f"\n  加载模型: {args.model}")
    model = YOLO(args.model)
    model.to("cuda" if hasattr(model, "to") else "cpu")

    src = args.source
    if src == "0":
        detect_camera(model, cam_id=args.cam)
    elif os.path.isfile(src):
        ext = os.path.splitext(src)[1].lower()
        if ext in (".jpg", ".jpeg", ".png", ".bmp"):
            detect_image(model, src)
        elif ext in (".mp4", ".avi", ".mov"):
            detect_video(model, src)
        else:
            print(f"不支持的文件格式: {ext}")
    else:
        print(f"无效输入: {src}")


if __name__ == "__main__":
    main()
