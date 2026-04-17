# -*- coding: utf-8 -*-
# Max command attempt
MAX_ATTEMPT = 3

# Address
# 保持寄存器
ADDRESS_CONTROL_P_REGISTER = 0x03E8  # 低位：夹持控制寄存器，高位：夹持无参数指令寄存器
ADDRESS_CONTROL_R_REGISTER = 0x03E9  # 低位：旋转控制寄存器，高位：旋转无参数指令寄存器
ADDRESS_POSITION_REGISTER = 0x03EA  # 低位：夹持位置寄存器，高位：夹持速度寄存器
ADDRESS_ROTATE_REGISTER = 0x03EC  # 旋转绝对位置寄存器
ADDRESS_ROTATE_VELOCITY_REGISTER = 0x03ED  # 旋转速度和扭矩寄存器 低位：速度，高位：扭矩
ADDRESS_ROTATE_ACT = 0x03EF  # 旋转运动触发寄存器
# 预设参数寄存器不使用

# 状态寄存器
ADDRESS_POSITION_STATUS_REGISTER = 0x07D0  # （低位：夹持状态寄存器， 高位：夹持故障状态寄存器）
ADDRESS_ROTATE_STATUS_REGISTER = 0x07D1  # （低位：旋转状态寄存器， 高位：旋转故障状态寄存器）
ADDRESS_POSITION_AND_VELOCITY_STATUS_REGISTER = 0x07D2  # （低位：夹持位置状态寄存器， 高位：夹持速度状态寄存器）
ADDRESS_POSITION_POWER_STATUS_REGISTER = 0x07D3  # （低位：无， 高位：夹持力状态寄存器）
ADDRESS_ROTARY_ABSOLUTE_POSITION_STATUS_REGISTER = 0x07D4   # 旋转绝对位置状态寄存器

STATUS_REGISTER_STA_ACTIVATED = 0x18  # 激活完成

CONTROL_REGISTER_ACT_DISABLE = 0x00  # 停止电动夹爪
CONTROL_REGISTER_ACT_ENABLE = 0x01  # 使能电动夹爪

# Position range
POSITION_MAX = 0xFF
POSITION_MIN = 0x00
# Rotary range
ROTARY_MAX = 32767
ROTARY_MIN = -32768

# Velocity range
VELOCITY_MAX = 0xFF
VELOCITY_MIN = 0x00

# Torque range
TORQUE_MAX = 0xFF
TORQUE_MIN = 0x01

CONTROL_REGISTER_GTO_STOP = 0x00  # 停止
CONTROL_REGISTER_GTO_TARGET = 0x08  # 运动到目标位置

STATUS_REGISTER_OBJ_MOVING = 0x20  # 手指位置移动中
STATUS_REGISTER_OBJ_OPEN_CATCHED = 0x40     # 手指在张开达到指定位置时，由于接触到物体已经停止，表示为内撑模式已接触到物体
STATUS_REGISTER_OBJ_CLOSE_CATCHED = 0x60    # 手指在闭合到达指定位置时，由于接触到物体已经停止，表示为外夹模式已接触到物体
STATUS_REGISTER_OBJ_NOCATCH1 = 0x80         # 手指到达指定的位置，但没有检测到对象 (0x1xxx) 协议书上有两个bit都代表抓空
STATUS_REGISTER_OBJ_NOCATCH2 = 0xA0         # 手指到达指定的位置，但没有检测到对象 (0x1x1x) 协议书上有两个bit都代表抓空
STATUS_REGISTER_OBJ_FALL = 0x02             # 工件掉落

STATUS_REGISTER_OBJ_ROTARYING = 0x20  # 旋转中
STATUS_REGISTER_OBJ_ROTARY_PLUS_BLOCKED = 0x40     # 电动夹爪在顺时针方向运动时，由于受到阻力已经停止
STATUS_REGISTER_OBJ_ROTARY_MINUS_BLOCKED = 0x60    # 电动夹爪在逆时针方向运动时，由于受到阻力已经停止
STATUS_REGISTER_OBJ_ARRIVE1 = 0x80         # 电动夹爪旋转到达指定的位置 (0x1xxx) 协议书上有两个bit都代表到位
STATUS_REGISTER_OBJ_ARRIVE2 = 0xA0         # 电动夹爪旋转到达指定的位置 (0x1x1x) 协议书上有两个bit都代表到位


