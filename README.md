# 基于A130 6自由度STM32机械臂及YOLOv8的手在眼外的视觉抓取系统

基于 WHEELTEC A130 六自由度机械臂的 Eye-to-Hand 固定相机视觉伺服抓取系统。YOLOv8 目标检测 + 4 点 Homography 手眼标定 + STM32F103 串口舵机控制。

## 项目简介

基于 WHEELTEC A130 六自由度机械臂的 Eye-to-Hand 固定相机视觉伺服抓取系统。

- **目标检测**: YOLOv8n 训练自定义数据集
- **手眼标定**: 4点透视变换 (Homography)，无需深度相机
- **运动控制**: 16字节串口协议，6路舵机独立速度补偿
- **硬件适配**: J1=270° 舵机 (比率0.4246)，J2-J6=180° 舵机 (比率0.6369)

## 硬件

| 组件 | 型号 |
|------|------|
| 机械臂 | WHEELTEC A130 六自由度 (J1-270°版) |
| 主控 | STM32F103C8T6 |
| 摄像头 | USB 720p (固定安装, Eye-to-Hand) |
| 舵机 | J1: 270°, J2-J6: 180° 总线舵机 |

## 目录结构

```
├── README.md
├── requirements.txt              # Python 依赖
├── build_stm32.ps1               # STM32 GCC 编译脚本
├── .gitignore
│
├── lib/
│   ├── __init__.py               # open_camera() 自动检测摄像头
│   └── arm_controller.py         # FK / IK / 串口 ArmController
│
├── step1_camera_calibrate.py     # 相机内参标定 (棋盘格)
├── step2_handeye_calibrate.py    # 手眼标定 (4点Homography)
├── step5_grasp_arm.py            # 视觉抓取主程序 (YOLO + IK)
├── step6_evaluate.py             # 抓取精度评估
│
├── test1_camera.py               # 摄像头测试
├── test2_arm_connection.py       # 机械臂串口测试
├── test4_keyboard_arm.py         # 键盘控制机械臂
│
├── yolo/
│   ├── build_dataset.py          # JSON标注 → YOLO数据集 + 增强
│   └── train.py                  # YOLOv8n 训练脚本
│
└── A130_STM32F103源码J1-270度(2025-8-8)/  # STM32F103 固件源码 (Keil MDK)
    ├── MiniBalance/               # 主程序 (main, control)
    ├── MiniBalance_HARDWARE/      # 硬件驱动 (ADC, OLED, USART...)
    ├── MiniBalance_COER/          # 启动文件 (GCC/Keil)
    ├── SYSTEM/                    # 系统 (delay, sys, usart)
    ├── FWlib/                     # ST标准外设库
    └── USER/                      # MiniBalance.c (LED/主循环)
```

## 快速开始

### 1. 环境安装

```bash
# Python 3.10+
pip install -r requirements.txt

# STM32 编译需要 ARM GCC (用于编译固件)
# 下载: https://developer.arm.com/tools-and-software/open-source-software/developer-tools/gnu-toolchain
```

### 2. 固件烧录

```powershell
# 编译
powershell -ExecutionPolicy Bypass -File build_stm32.ps1

# 烧录 (需要 pyocd: pip install pyocd)
pyocd flash -t stm32f103c8 "A130_STM32F103源码J1-270度(2025-8-8)\OBJ\MiniBalance.hex"
```

### 3. 相机内参标定 (首次使用必须做)

```bash
python step1_camera_calibrate.py
```

- 打印 8×11 棋盘格贴于硬板，在摄像头前变换角度
- 画面出现彩色角点时按**空格**拍照，建议 20-30 张
- 按 **Q** 开始标定，自动保存 `camera_params.npy`

### 4. 手眼标定 (首次使用必须做)

```bash
python step2_handeye_calibrate.py --com COM3
```

- 键盘控制: **W/X** 前后  **A/D** 左右  **Q/E** 升降  **R** 复位
- 移动末端到桌面 4 个不同位置 (覆盖工作区四角)
- 每位置按**空格**拍照 → 鼠标**点击**末端位置
- 自动计算 4 点 Homography，保存 `calib_result.npy`

### 5. YOLO 训练 (可选, 用自定义物体)

```bash
# 1. 用 LabelMe 标注图片 (polygon, 类别名 "er")
# 2. 放入 yolo/dataset/train/pics/
# 3. 构建数据集
python yolo/build_dataset.py

# 4. 训练
cd yolo
python train.py
```

### 6. 视觉抓取

```powershell
# Windows PowerShell (OpenMP 冲突修复)
$env:KMP_DUPLICATE_LIB_OK="TRUE"; python step5_grasp_arm.py --com COM3 --model best.pt
```

| 快捷键 | 功能 |
|--------|------|
| **G** | 自动抓取 (检测→接近→下降→闭合→抬起) |
| **R** | 机械臂复位 |
| **ESC** | 退出 |

## 通信协议

16 字节角度帧，115200 bps, 8N1

```
帧头  J1_H  J1_L  J2_H  J2_L  J3_H  J3_L  J4_H  J4_L  J5_H  J5_L  J6_H  J6_L  XOR   帧尾
0xAA  ─────── ─────── ─────── ─────── ─────── ─────── ─────── ─────── ────   0xBB
```

- 角度单位: 0.001 弧度 (int16)
- J3/J4 Python端预取反 (配合固件端 double-negation)

## 固件关键参数

| 关节 | 舵机类型 | PWM比率 | 发送方向 | 速度补偿 |
|------|----------|---------|----------|----------|
| J1 | 270° | 0.4246 | 反 | Speed × 2/3 |
| J2 | 180° | 0.6369 | 正 | Speed × 1 |
| J3 | 180° | 0.6369 | 反 | Speed × 1 |
| J4 | 180° | 0.6369 | 反 | Speed × 1 |
| J5 | 180° | 0.6369 | 反 | Speed × 1 |
| J6 | 180° | 0.6369 | 正 | Speed × 1 |

## 已修复问题

- **J1底盘转动过快**: 270°舵机与180°舵机PWM比率不同, 固件 `control.c` 中 `Servo_Speed_Check()` 对 J1 独立限速 `Speed × 2/3`
- **GCC编译适配**: Keil MDK → ARM GCC (startup文件, sys.c内联汇编, 中文路径处理)

## License

仅供学习研究使用。
