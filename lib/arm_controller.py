#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
WHEELTEC A130 六自由度机械臂 - Python 串口控制程序
=================================================
版本适配: A130 J1-270度版 (J1=270°舵机, J2/J3/J4/J5/J6=180°舵机)
固件:     A130_STM32F103源码J1-270度(2025-8-8)
通信:     USART1, 115200, 8N1
协议:     16字节角度帧 (0xAA ... 0xBB)

固件舵机分配与方向 (来自 control.c TIM2_IRQHandler):
  Servo1 = SERVO_PWM_VALUE_270(-move_angle[1])   J1: 270°, 反方向
  Servo2 = SERVO_PWM_VALUE_180( move_angle[2])   J2: 180°, 正方向
  Servo3 = SERVO_PWM_VALUE_180(-move_angle[3])   J3: 180°, 反方向
  Servo4 = SERVO_PWM_VALUE_180(-move_angle[4])   J4: 180°, 反方向
  Servo5 = SERVO_PWM_VALUE_180(-move_angle[5])   J5: 180°, 反方向
  Servo6 = SERVO_PWM_VALUE_180( move_angle[6])   J6: 180°, 正方向 (夹爪)

串口接收取反 (来自 usart_x.c USART1_IRQHandler):
  move_angle[3] = -raw * 0.001   (J3 取反, 固件会自动还原)
  move_angle[4] = -raw * 0.001   (J4 取反, 固件会自动还原)
  其余关节不取反

因此 Python 端 build_16byte_frame 中对 J3/J4 提前取反，
使固件接收端 double-negation 抵消，最终 move_angle = IK 计算值。
"""

import struct
import math
import time
from serial import Serial
from serial.tools import list_ports


# ======================== DH 参数 ========================
A2 = 0.105       # 连杆2长度
A3 = 0.0975      # 连杆3长度
A4 = 0.02822     # 连杆4长度
D1 = 0.1085      # 基座高度
D5 = 0.17283     # 腕部长度

PI = math.pi

# ======================== 关节限位 (rad) ========================
# 匹配标准版固件 Servo_angle_check() 中的硬限位
ANGLE_RANGE = [
    [-2.35,  2.35],   # J1:  ±135° (270°舵机)
    [-1.57,  1.57],   # J2:  ±90°  (180°舵机)
    [-2.30,  1.57],   # J3:  -132°~+90° (180°舵机)
    [-1.57,  1.00],   # J4:  -90°~+57° (180°舵机, 机械限位)
    [-1.57,  1.57],   # J5:  ±90°  (180°舵机)
]

GRIPPER_RANGE = [-0.9, 0.9]  # J6 夹爪 (±51.6°)


def fk_kinematics(angle1, angle2, angle3, angle4, angle5):
    """
    正运动学: 关节角 -> 末端位姿 (x, y, z, rx, ry)
    返回: (x, y, z, rx, ry) 或 None(超限时)
    """
    angles = [angle1, angle2, angle3, angle4, angle5]
    for i in range(5):
        if angles[i] < ANGLE_RANGE[i][0] or angles[i] > ANGLE_RANGE[i][1]:
            return None

    s1, c1 = math.sin(angle1), math.cos(angle1)
    s5, c5 = math.sin(angle5), math.cos(angle5)
    s234 = math.sin(angle2 + angle3 + angle4)
    c234 = math.cos(angle2 + angle3 + angle4)
    s23 = math.sin(angle2 + angle3)
    c23 = math.cos(angle2 + angle3)
    s2 = math.sin(angle2)
    c2 = math.cos(angle2)

    T05 = [[0]*4 for _ in range(4)]
    T05[0][0] = s1*s5 - c234*c1*c5
    T05[0][1] = c5*s1 + c234*c1*s5
    T05[0][2] = -s234*c1
    T05[0][3] = -c1 * (A3*s23 + A2*s2 + A4*c234 + D5*s234)

    T05[1][0] = -c1*s5 - c234*c5*s1
    T05[1][1] = c234*s1*s5 - c1*c5
    T05[1][2] = -s234*s1
    T05[1][3] = -s1 * (A3*s23 + A2*s2 + A4*c234 + D5*s234)

    T05[2][0] = -s234*c5
    T05[2][1] = s234*s5
    T05[2][2] = c234
    T05[2][3] = D1 + A3*c23 + A2*c2 + D5*c234 - A4*s234

    px = T05[0][3]
    py = T05[1][3]
    pz = T05[2][3]
    rx = math.atan2(T05[2][1], T05[1][1]) + 3.14
    ry = math.atan2(T05[0][0], T05[0][2])

    return (px, py, pz, rx, ry)


def ik_kinematics(x, y, z, rx, ry):
    """
    逆运动学: 末端位姿 -> 6个关节角
    参数:
        x, y, z: 末端位置 (m)
        rx, ry:  末端姿态 (rad, 滚转/俯仰)
    返回: [j1, j2, j3, j4, j5] 或 None(无解)
    """
    T05 = [[0]*4 for _ in range(4)]

    # 构造目标变换矩阵 T05
    T05[0][0] = math.sin(ry)
    T05[0][1] = 0
    T05[0][2] = math.cos(ry)
    T05[0][3] = x

    T05[1][0] = -math.cos(ry) * math.sin(rx)
    T05[1][1] = -math.cos(rx)
    T05[1][2] = math.sin(rx) * math.sin(ry)
    T05[1][3] = y

    T05[2][0] = math.cos(rx) * math.cos(ry)
    T05[2][1] = -math.sin(rx)
    T05[2][2] = -math.cos(rx) * math.sin(ry)
    T05[2][3] = z

    # 8组候选解
    temp = [[0.0]*5 for _ in range(8)]
    M = [0.0]*8
    N = [0.0]*8
    t234 = [0.0]*8
    num = 0

    # 求解关节角1
    temp[0][0] = math.atan2(T05[1][3], T05[0][3])
    temp[1][0] = temp[0][0]
    temp[2][0] = math.atan2(-T05[1][3], -T05[0][3])
    temp[3][0] = temp[2][0]

    # 求解关节角5
    if abs(T05[2][2] - 1) < 1e-3:
        for i in range(4):
            temp[i][4] = math.atan2(-T05[1][0], -T05[0][0]) - temp[i][0]
    elif abs(T05[2][2] + 1) < 1e-3:
        for i in range(4):
            temp[i][4] = temp[i][0] - math.atan2(T05[1][0], T05[0][0])
    else:
        temp[0][4] = math.atan2(T05[2][1], -T05[2][0])
        temp[2][4] = temp[0][4]
        temp[1][4] = math.atan2(-T05[2][1], T05[2][0])
        temp[3][4] = temp[1][4]

    # 求解 t234 = θ2+θ3+θ4
    for i in range(4):
        if abs(math.sin(temp[i][4])) < 1e-3:
            t234[i] = math.atan2(-T05[2][0]/math.cos(temp[i][4]), T05[2][2])
        else:
            t234[i] = math.atan2(T05[2][1]/math.sin(temp[i][4]), T05[2][2])

    # 求解关节角3
    for i in range(4):
        if abs(math.sin(temp[i][0])) < 1e-3:
            M[i] = (-T05[0][3]/math.cos(temp[i][0])) - A4*math.cos(t234[i]) - D5*math.sin(t234[i])
        else:
            M[i] = (-T05[1][3]/math.sin(temp[i][0])) - A4*math.cos(t234[i]) - D5*math.sin(t234[i])
        N[i] = T05[2][3] - D1 + A4*math.sin(t234[i]) - D5*math.cos(t234[i])
        K = (M[i]*M[i] + N[i]*N[i] - A2*A2 - A3*A3) / (2*A2*A3)
        if abs(K - 1) < 1e-3:
            K = 1
        elif abs(K + 1) < 1e-3:
            K = -1
        if abs(K) > 1:
            temp[i][2] = 100
            num += 1
        else:
            temp[i][2] = math.acos(K)

    for i in range(4, 8):
        M[i] = M[i-4]
        N[i] = N[i-4]
        t234[i] = t234[i-4]
        for j in range(5):
            if j == 2:
                temp[i][j] = -temp[i-4][j]
            else:
                temp[i][j] = temp[i-4][j]

    # 求解关节角2
    for i in range(8):
        P = A2 + A3*math.cos(temp[i][2])
        Q = A3*math.sin(temp[i][2])
        s2 = (P*M[i] - Q*N[i])/(P*P + Q*Q)
        c2 = (Q*M[i] + P*N[i])/(P*P + Q*Q)
        temp[i][1] = math.atan2(s2, c2)

    # 求解关节角4
    for i in range(8):
        temp[i][3] = t234[i] - temp[i][1] - temp[i][2]

    # 筛选最优解（关节限位余量最大优先 → 更稳固远离限位）
    count = []
    for i in range(8):
        if abs(temp[i][2]) != 100:
            count.append(i)

    theta = [[0.0]*5 for _ in range(len(count))]
    best_margin = -float('inf')
    best_idx = -1

    for i, k in enumerate(count):
        valid = True
        for j in range(5):
            theta[i][j] = temp[k][j]
            if theta[i][j] > PI:
                theta[i][j] -= 2*PI
            elif theta[i][j] < -PI:
                theta[i][j] += 2*PI
            theta[i][j] = round(theta[i][j], 4)

        # 检查关节限位 + 计算最小余量
        min_margin = float('inf')
        for j in range(5):
            if theta[i][j] < ANGLE_RANGE[j][0] or theta[i][j] > ANGLE_RANGE[j][1]:
                valid = False
                break
            margin = min(theta[i][j] - ANGLE_RANGE[j][0],
                        ANGLE_RANGE[j][1] - theta[i][j])
            if margin < min_margin:
                min_margin = margin

        if valid and min_margin > best_margin:
            best_margin = min_margin
            best_idx = i

    if best_idx < 0:
        return None

    return theta[best_idx]


# ======================== 串口帧封装 ========================
def build_16byte_frame(joints, follower_mode=False):
    """
    构建16字节控制帧
    
    参数:
        joints: [j1, j2, j3, j4, j5, j6] 单位 rad (IK 解算结果)
        follower_mode: True=跟随模式(慢速柔顺), False=默认模式(快速)
    
    发送逻辑 (配合固件 standard 版本):
      Python 发送前对 J3/J4 取反 (int(-joints[2]*1000), int(-joints[3]*1000))
      → 固件 USART 接收时对 J3/J4 再次取反
      → double-negation 抵消, 最终 move_angle = IK 计算值
      → 固件 PWM 阶段再根据机械方向取反 (J1/J3/J4/J5 反方向)
    
    返回: bytes (16字节)
    """
    if len(joints) < 6:
        raise ValueError("需要6个关节角度")

    # 角度转原始值 (单位 0.001 rad)
    # J3, J4 在接收端会取反，所以发送时提前取反
    raw = [
        int(joints[0] * 1000),      # J1
        int(joints[1] * 1000),      # J2
        int(-joints[2] * 1000),     # J3 取反 (固件端会再次取反还原)
        int(-joints[3] * 1000),     # J4 取反
        int(joints[4] * 1000),      # J5
        int(joints[5] * 1000),      # J6
    ]

    frame = bytearray(16)
    frame[0] = 0xAA  # 帧头

    for i in range(6):
        val = raw[i] & 0xFFFF  # 截断为16位有符号
        frame[1 + i*2] = (val >> 8) & 0xFF    # 高字节
        frame[2 + i*2] = val & 0xFF           # 低字节

    # 模式
    frame[13] = 2 if follower_mode else 0

    # XOR 校验 (字节0~13)
    checksum = 0
    for i in range(14):
        checksum ^= frame[i]
    frame[14] = checksum

    frame[15] = 0xBB  # 帧尾

    return bytes(frame)


# ======================== 机械臂控制类 ========================
class ArmController:
    """A130 机械臂串口控制器"""

    def __init__(self, port=None, baudrate=115200, timeout=0.5):
        """
        初始化并连接机械臂
        参数:
            port: 串口号, 如 'COM3'。None 则自动查找
            baudrate: 波特率, 默认 115200
        """
        if port is None:
            port = self._auto_detect_port()

        if port is None:
            raise RuntimeError(
                "未找到串口设备。请检查:\n"
                "  1. USB转串口线是否已连接\n"
                "  2. 驱动是否安装\n"
                "  3. 或手动指定端口: ArmController(port='COM3')"
            )

        self.ser = Serial(
            port=port,
            baudrate=baudrate,
            bytesize=8,
            parity='N',
            stopbits=1,
            timeout=timeout
        )
        self._last_joints = [0.0] * 6  # 缓存最后发送的关节角
        print(f"[OK] 已连接机械臂: {port} @ {baudrate} bps")

    @staticmethod
    def _auto_detect_port():
        """自动检测串口(Windows: COMx, Linux: /dev/ttyUSBx)"""
        ports = list_ports.comports()
        for p in ports:
            # 常见 USB 转串口芯片
            if any(kw in p.description.lower() for kw in
                   ['ch340', 'cp210', 'ft232', 'usb serial', 'usb-serial']):
                return p.device
        # 回退: 返回第一个可用串口
        if ports:
            return ports[0].device
        return None

    def send_joints(self, j1, j2, j3, j4, j5, j6=0.0, follower=False):
        """
        发送关节角度指令
        参数:
            j1~j6: 各关节目标角度 (rad)
            follower: True=柔顺跟随, False=快速运动
        """
        self._last_joints = [j1, j2, j3, j4, j5, j6]
        frame = build_16byte_frame([j1, j2, j3, j4, j5, j6], follower)
        self.ser.write(frame)
        self.ser.flush()

    def send_joints_deg(self, j1, j2, j3, j4, j5, j6=0.0, follower=False):
        """
        发送关节角度指令 (角度制)
        参数:
            j1~j6: 各关节目标角度 (度)
        """
        self.send_joints(
            *(math.radians(x) for x in (j1, j2, j3, j4, j5, j6)),
            follower=follower
        )

    def move_to(self, x, y, z, rx=0.0, ry=0.0, gripper=None, follower=False):
        """
        笛卡尔空间移动 - 自动解算逆运动学
        参数:
            x, y, z: 目标位置 (m), 机械臂基坐标系
            rx, ry:  目标姿态 (rad)
            gripper: 夹爪角度 (rad), -0.9(闭合) ~ 0.9(张开), None=保持
        返回: 关节角 [j1..j5] 或 None(不可达)
        """
        if gripper is None:
            gripper = self._last_joints[5]
        joints = ik_kinematics(x, y, z, rx, ry)
        if joints is not None:
            self.send_joints(*joints, gripper, follower=follower)
            return joints

        # 回退1: 姿态微调 ry ±6°~±17°, rx ±6°
        for dry in [0.1, -0.1, 0.2, -0.2, 0.3, -0.3]:
            joints = ik_kinematics(x, y, z, rx, ry + dry)
            if joints is not None:
                self.send_joints(*joints, gripper, follower=follower)
                return joints
        for drx in [0.1, -0.1]:
            joints = ik_kinematics(x, y, z, rx + drx, ry)
            if joints is not None:
                self.send_joints(*joints, gripper, follower=follower)
                return joints

        # 回退2: Z自适应 ±0.02~0.05m (XY不变)
        for dz in [0.02, -0.02, 0.04, -0.04]:
            joints = ik_kinematics(x, y, z + dz, rx, ry)
            if joints is not None:
                self.send_joints(*joints, gripper, follower=follower)
                return joints

        # 回退3: Z自适应 + 姿态微调 组合
        for dz in [0.02, -0.02, 0.04, -0.04]:
            for dry in [0.1, -0.1, 0.2, -0.2]:
                joints = ik_kinematics(x, y, z + dz, rx, ry + dry)
                if joints is not None:
                    self.send_joints(*joints, gripper, follower=follower)
                    return joints

        print(f"[ERROR] 逆运动学无解: pos=({x:.3f}, {y:.3f}, {z:.3f})")
        return None

    def gripper_open(self):
        """张开夹爪 (不影响其他关节)"""
        j = self._last_joints
        self.send_joints(j[0], j[1], j[2], j[3], j[4], GRIPPER_RANGE[1])

    def gripper_close(self):
        """闭合夹爪 (不影响其他关节)"""
        j = self._last_joints
        self.send_joints(j[0], j[1], j[2], j[3], j[4], GRIPPER_RANGE[0])

    def reset(self):
        """复位到初始位置 (所有关节归零)"""
        self.send_joints(0, 0, 0, 0, 0, 0)
        print("[RESET] 已复位到零位")

    def get_default_pose(self):
        """获取固件默认位姿 """
        return (0.23, 0.0, 0.3, 0.0, 0.0)

    def close(self):
        """关闭串口连接"""
        if self.ser and self.ser.is_open:
            self.ser.close()
            print("[OK] 串口已关闭")

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


# ======================== 演示 / 交互 ========================
def demo():
    """演示: 机械臂运动到几个预设位置"""
    with ArmController() as arm:
        time.sleep(1)  # 等待初始化

        print("\n=== 演示开始 ===\n")

        # 1. 张开夹爪
        print("[1] 张开夹爪...")
        arm.gripper_open()
        time.sleep(0.5)

        # 2. 移动到前方 (x=0.23, y=0, z=0.3)
        print("[2] 移动到默认位姿 (x=0.23, z=0.3)...")
        arm.move_to(0.23, 0, 0.30)
        time.sleep(2)

        # 3. 移动到右侧
        print("[3] 移动到右侧 (y=-0.1)...")
        arm.move_to(0.23, -0.10, 0.25)
        time.sleep(2)

        # 4. 移动到左侧
        print("[4] 移动到左侧 (y=+0.1)...")
        arm.move_to(0.23, 0.10, 0.25)
        time.sleep(2)

        # 5. 降低高度
        print("[5] 降低高度 (z=0.15)...")
        arm.move_to(0.23, 0, 0.15)
        time.sleep(2)

        # 6. 闭合夹爪
        print("[6] 闭合夹爪...")
        arm.gripper_close()
        time.sleep(0.5)

        # 7. 抬起
        print("[7] 抬起 (z=0.35)...")
        arm.move_to(0.23, 0, 0.35)
        time.sleep(2)

        # 8. 复位
        print("[8] 复位...")
        arm.reset()

        print("\n=== 演示完成 ===")


if __name__ == "__main__":
    demo()
