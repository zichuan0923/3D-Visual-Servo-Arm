#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
步骤6：系统评估程序
===================
功能:
  1. 视觉检测精度评估: Precision, Recall, mAP@0.5, mAP@0.5:0.95
  2. 实时性评估: 实际推理帧率 (FPS), 对比 ≥20fps 要求
  3. 定位精度评估: 标定反推误差 (mm)
  4. 抓取成功率评估: 引导式实测, 逐次记录成功/失败

用法:
  # 完整评估 (需 best.pt + calib_result.npy + camera_params.npy)
  python step6_evaluate.py

  # 仅评估检测精度 (在测试集上)
  python step6_evaluate.py --detection-only --data yolo_training/dataset/data.yaml

  # 仅评估实时性
  python step6_evaluate.py --fps-only --cam 1

  # 评估抓取成功率 (需连机械臂)
  python step6_evaluate.py --grasp-only --cam 1 --com COM4
"""

import os
import sys
import time
import argparse
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import open_camera


# ======================== 1. 检测精度评估 ========================
def evaluate_detection(model_path, data_yaml, calib_file, cam_params_file):
    """在测试集上评估目标检测精度"""
    print("\n" + "=" * 60)
    print("  评估 1/4：目标检测精度")
    print("=" * 60)

    from ultralytics import YOLO

    if not os.path.exists(model_path):
        print(f"[SKIP] 模型文件不存在: {model_path}")
        return None
    if not os.path.exists(data_yaml):
        print(f"[SKIP] 数据集配置不存在: {data_yaml}")
        return None

    model = YOLO(model_path)
    results = model.val(data=data_yaml, verbose=True)

    metrics = {
        "mAP50": float(results.box.map50) * 100,
        "mAP50_95": float(results.box.map) * 100,
        "precision": float(results.box.mp) * 100,
        "recall": float(results.box.mr) * 100,
    }

    print(f"\n  检测精度结果:")
    print(f"    mAP@0.5:       {metrics['mAP50']:.2f}%")
    print(f"    mAP@0.5:0.95:  {metrics['mAP50_95']:.2f}%")
    print(f"    Precision:     {metrics['precision']:.2f}%")
    print(f"    Recall:        {metrics['recall']:.2f}%")

    if metrics['mAP50'] >= 80:
        print(f"    [GOOD] mAP@0.5 ≥ 80%, 检测精度良好")
    elif metrics['mAP50'] >= 60:
        print(f"    [OK]   mAP@0.5 ≥ 60%, 检测精度可接受")
    else:
        print(f"    [WARN] mAP@0.5 < 60%, 建议增加数据或调整训练参数")

    return metrics


# ======================== 2. 实时性评估 ========================
def evaluate_fps(model_path, cam_id, duration=30):
    """测量实际推理帧率"""
    print("\n" + "=" * 60)
    print("  评估 2/4：实时性 (推理帧率)")
    print("=" * 60)

    import cv2

    # 加载模型
    model = None
    if model_path and os.path.exists(model_path):
        from ultralytics import YOLO
        model = YOLO(model_path)
        print(f"[OK] 模型已加载: {model_path}")
    else:
        print(f"[WARN] 模型不存在, 仅测试纯采集帧率")

    # 打开摄像头
    cap = open_camera(cam_id)
    if cap is None:
        return None

    w = int(cap.get(3))
    h = int(cap.get(4))
    print(f"[OK] 摄像头: {w}x{h}, 测试时长: {duration}s")
    print(f"    请确保画面中有目标物体...")

    # 预热
    for _ in range(10):
        ret, frame = cap.read()
        if model:
            model(frame, verbose=False)

    # 正式测试
    frames = 0
    infer_times = []
    total_start = time.time()

    print(f"    测试中...")
    while time.time() - total_start < duration:
        ret, frame = cap.read()
        if not ret:
            break

        if model:
            t0 = time.time()
            model(frame, verbose=False)
            infer_times.append(time.time() - t0)

        frames += 1

    total_duration = time.time() - total_start
    cap.release()

    fps_total = frames / total_duration if total_duration > 0 else 0

    metrics = {
        "total_fps": fps_total,
        "frames": frames,
        "duration_s": total_duration,
    }

    if infer_times:
        infer_times = infer_times[2:]  # 丢弃前2帧
        avg_infer = np.mean(infer_times) * 1000
        metrics["avg_infer_ms"] = avg_infer
        metrics["fps_infer"] = 1000 / avg_infer if avg_infer > 0 else 0
        print(f"    推理耗时: {avg_infer:.1f} ms/frame")
        print(f"    推理帧率: {1000/avg_infer:.1f} FPS")

    print(f"\n  实时性结果:")
    print(f"    采集帧数: {frames}")
    print(f"    测试时长: {total_duration:.1f}s")
    print(f"    总帧率:   {fps_total:.1f} FPS")

    if model:
        if fps_total >= 25:
            print(f"    [GOOD] 帧率 ≥ 25 FPS, 满足实时性要求")
        elif fps_total >= 20:
            print(f"    [OK]   帧率 ≥ 20 FPS, 满足实时性要求")
        else:
            print(f"    [WARN] 帧率 < 20 FPS, 建议使用轻量模型或降低分辨率")
        print(f"    影响因素: 模型复杂度、GPU性能、图像分辨率")
    else:
        print(f"    纯采集帧率 (无推理), 仅供参考")

    return metrics


# ======================== 3. 定位精度评估 ========================
def evaluate_localization(calib_file, cam_params_file):
    """评估标定反推精度"""
    print("\n" + "=" * 60)
    print("  评估 3/4：定位精度 (标定误差)")
    print("=" * 60)

    metrics = {}

    if os.path.exists(calib_file):
        calib = np.load(calib_file, allow_pickle=True).item()
        mean_err = calib.get("mean_error_mm", None)
        num_points = calib.get("num_points", 0)

        metrics["mean_error_mm"] = mean_err
        metrics["num_points"] = num_points

        print(f"    标定点数: {num_points}")
        print(f"    反推平均误差: {mean_err:.2f} mm" if mean_err else "    误差: N/A")

        if mean_err is not None:
            if mean_err < 5:
                print(f"    [GOOD] 误差 < 5mm, 定位精度高")
            elif mean_err < 10:
                print(f"    [OK]   误差 < 10mm, 定位精度可接受")
            else:
                print(f"    [WARN] 误差 ≥ 10mm, 建议重新标定")
    else:
        print(f"    [SKIP] 标定文件不存在: {calib_file}")

    if os.path.exists(cam_params_file):
        cam = np.load(cam_params_file, allow_pickle=True).item()
        reproj = cam.get("mean_error_px", None)
        metrics["camera_reproj_error_px"] = reproj

        print(f"\n    相机标定重投影误差: {reproj:.4f} px" if reproj else "")
        if reproj is not None:
            if reproj < 0.5:
                print(f"    [GOOD] 重投影误差 < 0.5 px, 相机标定质量好")
            elif reproj < 1.0:
                print(f"    [OK]   重投影误差 < 1.0 px")
            else:
                print(f"    [WARN] 重投影误差 ≥ 1.0 px, 建议重新标定相机")
    else:
        print(f"\n    [SKIP] 相机标定文件不存在: {cam_params_file}")

    return metrics


# ======================== 4. 抓取成功率评估 ========================
def evaluate_grasping(model_path, cam_id, com_port, calib_file, cam_params_file):
    """引导式抓取成功率实测"""
    print("\n" + "=" * 60)
    print("  评估 4/4：抓取成功率")
    print("=" * 60)

    import cv2
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from lib.arm_controller import ArmController

    # 加载配置
    if not os.path.exists(calib_file):
        print(f"[SKIP] 标定文件不存在: {calib_file}")
        return None

    calib = np.load(calib_file, allow_pickle=True).item()
    H = calib["H"]

    cam_matrix = None
    dist_coeffs = None
    mapx = mapy = None
    use_undistort = False
    if os.path.exists(cam_params_file):
        cam_data = np.load(cam_params_file, allow_pickle=True).item()
        cam_matrix = cam_data["camera_matrix"]
        dist_coeffs = cam_data["dist_coeffs"]
        use_undistort = True

    # 加载模型
    model = None
    if model_path and os.path.exists(model_path):
        from ultralytics import YOLO
        model = YOLO(model_path)

    # 连接机械臂
    try:
        arm = ArmController(port=com_port)
        arm_ok = True
        print("[OK] 机械臂已连接")
    except Exception as e:
        print(f"[WARN] 机械臂未连接: {e}")
        print("       将进入演示模式 (不实际控制机械臂)")
        arm_ok = False
        arm = None

    # 打开摄像头
    cap = open_camera(cam_id)
    if cap is None:
        return None

    w = int(cap.get(3))
    h = int(cap.get(4))

    if use_undistort:
        mapx, mapy = cv2.initUndistortRectifyMap(
            cam_matrix, dist_coeffs, None, cam_matrix, (w, h), cv2.CV_32FC1
        )

    # 抓取参数
    Z_APPROACH = 0.20
    Z_GRAB = 0.08
    Z_LIFT = 0.22
    GRIP_OPEN = 0.7
    GRIP_CLOSE = -0.5
    DROP_X, DROP_Y = 0.20, -0.10

    print(f"\n  抓取成功率实测说明:")
    print(f"    1. 将物体放在桌面上任一位置")
    print(f"    2. 程序自动检测目标")
    print(f"    3. 按 G 键执行抓取")
    print(f"    4. 观察结果, 终端输入 s(成功) / f(失败)")
    print(f"    5. 重复测试, 按 Q 结束并输出统计")
    print(f"\n  按下空格键开始...")

    records = []
    test_num = 0
    fps_counter = 0
    fps_timer = time.time()
    fps_display = 0.0

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        if use_undistort and mapx is not None:
            frame = cv2.remap(frame, mapx, mapy, cv2.INTER_LINEAR)

        # YOLO 推理
        detections = []
        target_pixel = None
        if model:
            results = model(frame, verbose=False)
            for r in results:
                boxes = r.boxes
                if boxes is None:
                    continue
                for box in boxes:
                    conf = float(box.conf[0])
                    if conf < 0.5:
                        continue
                    xyxy = box.xyxy[0].cpu().numpy()
                    x1, y1, x2, y2 = map(int, xyxy)
                    detections.append({
                        "box": (x1, y1, x2, y2),
                        "conf": conf,
                        "center": ((x1 + x2) // 2, (y1 + y2) // 2),
                    })
            if detections:
                best = max(detections, key=lambda d: d["conf"])
                target_pixel = best["center"]

        # FPS
        fps_counter += 1
        if fps_counter >= 10:
            elapsed = time.time() - fps_timer
            fps_display = fps_counter / elapsed if elapsed > 0 else 0
            fps_counter = 0
            fps_timer = time.time()

        # 画面渲染
        for d in detections:
            x1, y1, x2, y2 = d["box"]
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, f"{d['conf']:.2f}", (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        if target_pixel:
            u, v = target_pixel
            cv2.circle(frame, (u, v), 6, (0, 0, 255), -1)
            px = np.array([[[u, v]]], dtype=np.float32)
            robot_pt = cv2.perspectiveTransform(px, H)[0][0]
            cv2.putText(frame, f"({robot_pt[0]:.3f},{robot_pt[1]:.3f})m",
                        (u + 15, v - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        status = [
            f"Test #{test_num+1}  |  Success: {sum(1 for r in records if r['result'])}/{test_num}",
            f"FPS: {fps_display:.1f}  |  G=Grab  F=Skip  Q=Done",
        ]
        for i, line in enumerate(status):
            cv2.putText(frame, line, (10, 25 + i * 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)

        cv2.imshow("Grasp Evaluation", frame)
        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            break
        elif key == ord('g') and target_pixel is not None:
            u, v = target_pixel
            rx, ry = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float32), H)[0][0]
            test_num += 1

            print(f"\n  --- 测试 #{test_num} ---")
            print(f"  目标坐标: ({rx:.3f}, {ry:.3f})")

            if arm_ok:
                # 执行抓取
                arm.gripper_open()
                time.sleep(0.3)
                arm.move_to(rx, ry, Z_APPROACH)
                time.sleep(2)
                arm.move_to(rx, ry, Z_GRAB)
                time.sleep(1.5)
                arm.gripper_close()
                time.sleep(0.5)
                arm.move_to(rx, ry, Z_LIFT)
                time.sleep(1.5)
                arm.move_to(DROP_X, DROP_Y, Z_LIFT)
                time.sleep(1.5)
                arm.move_to(DROP_X, DROP_Y, Z_GRAB)
                time.sleep(1)
                arm.gripper_open()
                time.sleep(0.5)
                arm.move_to(DROP_X, DROP_Y, Z_APPROACH)
                time.sleep(1)
                print("  抓取动作完成")
            else:
                print(f"  [DEMO] 模拟抓取: ({rx:.3f}, {ry:.3f})")
                time.sleep(0.5)

            # 记录结果
            while True:
                ans = input("  结果 (s=成功 / f=失败): ").strip().lower()
                if ans in ('s', 'f'):
                    break
                print("  请输入 s 或 f")

            records.append({
                "test": test_num,
                "pixel": (u, v),
                "robot": (float(rx), float(ry)),
                "result": ans == 's',
            })

            status_str = "[OK] 成功" if ans == 's' else "[FAIL] 失败"
            print(f"  {status_str}")

        elif key == ord('f') and detections:
            # 跳过当前目标, 不执行
            test_num += 1
            u, v = target_pixel
            rx, ry = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float32), H)[0][0]
            records.append({
                "test": test_num,
                "pixel": (u, v),
                "robot": (float(rx), float(ry)),
                "result": False,
            })
            print(f"\n  [SKIP] 测试 #{test_num} 跳过 (手动标记为失败)")

    cap.release()
    cv2.destroyAllWindows()
    if arm_ok and arm:
        arm.close()

    # 统计
    print(f"\n{'='*60}")
    print(f"  抓取成功率统计")
    print(f"{'='*60}")
    success = sum(1 for r in records if r['result'])
    total = len(records)
    rate = success / total * 100 if total > 0 else 0

    print(f"    总测试次数: {total}")
    print(f"    成功次数:   {success}")
    print(f"    成功率:     {rate:.1f}%")

    if total > 0:
        if rate >= 90:
            print(f"    [GOOD] 成功率 ≥ 90%, 系统抓取可靠")
        elif rate >= 70:
            print(f"    [OK]   成功率 ≥ 70%, 抓取基本可靠")
        else:
            print(f"    [WARN] 成功率 < 70%, 建议检查标定/机械臂精度")

    return {
        "total": total,
        "success": success,
        "rate": rate,
    }


# ======================== 汇总 ========================
def print_summary(results):
    print(f"\n{'='*60}")
    print(f"  评估汇总")
    print(f"{'='*60}")

    _print_section("1. 检测精度", results.get("detection"))
    _print_section("2. 实时性", results.get("fps"))
    _print_section("3. 定位精度", results.get("localization"))
    _print_section("4. 抓取成功率", results.get("grasping"))

    print(f"\n  >>> 以上数据请记录到课程设计报告中")


def _print_section(title, data):
    if data is None:
        print(f"\n  {title}: [SKIP] 未评估")
        return
    print(f"\n  {title}:")
    for k, v in data.items():
        if isinstance(v, float):
            print(f"    {k}: {v:.2f}")
        else:
            print(f"    {k}: {v}")


# ======================== Main ========================
def main():
    parser = argparse.ArgumentParser(description="步骤6：系统评估")
    parser.add_argument("--model", type=str, default="best.pt", help="YOLO模型路径")
    parser.add_argument("--data", type=str, default="yolo_training/dataset/data.yaml",
                        help="数据集配置文件")
    parser.add_argument("--calib", type=str, default="calib_result.npy", help="标定结果文件")
    parser.add_argument("--cam-params", type=str, default="camera_params.npy", help="相机内参文件")
    parser.add_argument("--cam", type=int, default=None, help="摄像头ID")
    parser.add_argument("--com", type=str, default=None, help="机械臂串口号")

    parser.add_argument("--detection-only", action="store_true", help="仅评估检测精度")
    parser.add_argument("--fps-only", action="store_true", help="仅评估实时性")
    parser.add_argument("--localization-only", action="store_true", help="仅评估定位精度")
    parser.add_argument("--grasp-only", action="store_true", help="仅评估抓取成功率")

    args = parser.parse_args()

    results = {}

    only_mode = args.detection_only or args.fps_only or args.localization_only or args.grasp_only
    do_all = not only_mode

    print("=" * 60)
    print("  步骤6：系统性能评估")
    print("=" * 60)

    if do_all or args.detection_only:
        results["detection"] = evaluate_detection(
            args.model, args.data, args.calib, args.cam_params
        )

    if do_all or args.fps_only:
        results["fps"] = evaluate_fps(args.model, args.cam)

    if do_all or args.localization_only:
        results["localization"] = evaluate_localization(args.calib, args.cam_params)

    if do_all or args.grasp_only:
        results["grasping"] = evaluate_grasping(
            args.model, args.cam, args.com, args.calib, args.cam_params
        )

    if do_all:
        print_summary(results)


if __name__ == "__main__":
    main()
