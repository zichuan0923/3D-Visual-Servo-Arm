"""
YOLOv8n 训练脚本 — A130 机械臂目标检测
目标: 720p 30fps 摄像头实时推理
"""
import os
import sys
os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"

from ultralytics import YOLO
import torch


def main():
    DATA_YAML = r"C:\Users\超级fufu大王\Desktop\rzks\yolo\yolo_dataset\data.yaml"
    PROJECT   = r"C:\Users\超级fufu大王\Desktop\rzks\yolo\runs"
    NAME      = "a130_detect"

    device = 0 if torch.cuda.is_available() else "cpu"
    print(f"  设备: {'CUDA' if device == 0 else 'CPU'}")
    if device == 0:
        print(f"  GPU: {torch.cuda.get_device_name(0)}")

    # 加载模型
    print(f"\n  加载 yolov8n.pt ...")
    model = YOLO("yolov8n.pt")

    # 训练
    print(f"\n  开始训练 (200 epochs, 640 imgsz, batch 16)")
    results = model.train(
        data=DATA_YAML,
        epochs=50,
        imgsz=320,
        batch=36,
        device=device,
        workers=0,             # Windows 兼容
        lr0=0.01,
        lrf=0.01,
        momentum=0.937,
        weight_decay=0.0005,
        warmup_epochs=3,
        optimizer="AdamW",
        hsv_h=0.015, hsv_s=0.7, hsv_v=0.4,
        degrees=10.0, translate=0.1, scale=0.5, shear=0.0,
        flipud=0.0, fliplr=0.5,
        mosaic=0.5, mixup=0.1, close_mosaic=10,
        patience=30,
        project=PROJECT, name=NAME,
        exist_ok=True, save=True, save_period=20,
    )

    # 验证
    print("\n" + "=" * 55)
    print("  训练完成 — 验证")
    print("=" * 55)

    best_pt = f"{PROJECT}/{NAME}/weights/best.pt"
    if os.path.exists(best_pt):
        val_model = YOLO(best_pt)
        m = val_model.val(data=DATA_YAML, split="val")
        print(f"\n  验证集: mAP@50={m.box.map50:.4f}  mAP@50-95={m.box.map:.4f}")
        print(f"  P={m.box.p[0]:.4f}  R={m.box.r[0]:.4f}")

        tm = val_model.val(data=DATA_YAML, split="test")
        print(f"  测试集: mAP@50={tm.box.map50:.4f}  mAP@50-95={tm.box.map:.4f}")

    print("\n  [✓] 完成")


if __name__ == "__main__":
    main()
