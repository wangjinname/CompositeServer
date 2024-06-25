# -*- coding: utf-8 -*-
# Max command attempt
MAX_ATTEMPT = 3

# Address
# 保持寄存器
ADDRESS_CONTROL_REGISTER = 0x03E8  # 控制指令寄存器（低位：控制寄存器，高位：无参数控制指令寄存器）
ADDRESS_POSITION_REGISTER = 0x03E9  # 位置寄存器（低位：保留，高位：位置设置寄存器）
ADDRESS_VELOCITY_AND_TORQUE_REGISTER = 0x03EA  # 速度力矩寄存器（低位：速度设置寄存器，高位：力设置寄存器）
# 预设参数寄存器不使用

# 状态寄存器
ADDRESS_STATUS_REGISTER = 0x07D0  # 电动夹爪状态寄存器（低位：电动夹爪状态寄存器，高位：保留）
ADDRESS_ERROR_AND_POSITION_REGISTER = 0x07D1  # 故障错误与位置状态寄存器（低位：故障错误状态寄存器，高位：位置状态寄存器）
ADDRESS_VELOCITY_AND_TORQUE_STATUS_REGISTER = 0x07D2  # 速度与力矩状态寄存器（低位：速度状态寄存器，高位：位置状态寄存器）
ADDRESS_VOLTAGE_AND_TEMPERATURE_STATUS_REGISTER = 0x07D3  # 电压与温度状态寄存器（低位：母线电压寄存器，高位：环境温度寄存器）

# Control register bits
# 控制寄存器说明
# Bit 0
# rACT
# 在控制电动夹爪前必须先使能电动夹爪。
# 0x0:停止电动夹爪，
# 0x1:使能电动夹爪
# 注意：在执行其他任何操作，rACT位保持不变。
# 清除rACT位以重新启动电动夹爪并清除所有故障状态。
CONTROL_REGISTER_ACT_DISABLE = 0x00  # 停止电动夹爪
CONTROL_REGISTER_ACT_ENABLE = 0x01  # 使能电动夹爪

# Bit 1-2
# rMODE
# 设置EPG系列模块化电动夹爪的工作模式
# 0x0:处于参数控制模式，需设置当前命令下的位置，速度，力参数。
# 0x1:处于无输入参数控制模式，定参参考模式参考寄存器 0X03E8高字节
CONTROL_REGISTER_MODE_PARAMS = 0x00  # 参数控制模式
CONTROL_REGISTER_MODE_NON_PARAMS = 0x02  # 无参数控制模式

# Bit 3
# rGTO
# 控制电动夹爪根据设置的参数进行运动。
# 0x0:停止
# 0x1:运动到目标位置
# 注意：当不设置该位时，该设备只执行使能指令，不能动作；
# 当 rMODE=0X0 时，参数由设置0X03E9高字节和0X03EA设置；
# 当 rMODE=0X1 时，参数由0X03E8高字节对应的参数进行设置。设置EPG系列模块化电动夹爪的工作模式
CONTROL_REGISTER_GTO_STOP = 0x00  # 停止
CONTROL_REGISTER_GTO_TARGET = 0x08  # 运动到目标位置

# Bit 4
# rATR
# 该位控制电动夹爪慢慢打开，直到所有的运动轴达到机械极限。当所有的运动完成后，电动夹爪发送一个故障信号。
# 在执行其它动作前，需要清除该故障信号，该动作执行了除了 rACT 外的所有指令，
# 能够帮助判断电动夹爪是否正常。
# 0x0:正常
# 0x1:紧急自动释放
# 注意： 1）该指令需要先设置为0x0，然后设置为 0x1才可执行。
# 2）一般是在机械臂或者设备发生紧急事故后，为了检查电动夹爪是否正常才进行操作，一般情况下，不执行该指令。
CONTROL_REGISTER_ATR_NORMAL = 0x00  # 正常
CONTROL_REGISTER_ATR_EMERGENCY = 0x10  # 紧急自动释放

# Bit 4
# rARD
# rARD:巡检命令移动的方向。rARD位应该设置在rATR位之前或者与之同时，因为在启动自动释放时需设置运动的方向
# 0x0:巡检方向为闭合电动夹爪；
# 0x1:巡检方向为张开电动夹爪
CONTROL_REGISTER_ARD_CLOSE = 0x00  # 巡检方向为闭合电动夹爪
CONTROL_REGISTER_ARD_OPEN = 0x20  # 巡检方向为张开电动夹爪

# Position range
POSITION_MAX = 0xFF
POSITION_MIN = 0x00

# Velocity range
VELOCITY_MAX = 0xFF
VELOCITY_MIN = 0x01

# Torque range
TORQUE_MAX = 0xFF
TORQUE_MIN = 0x01

# Status register bits
# 夹爪状态反馈说明
# Bit 0
# gACT
# gACT :显示电动夹爪的使能状态，与 rACT 对应
# 0x0: 电动夹爪复位中
# 0x1: 电动夹爪处于使能状态
STATUS_REGISTER_ACT_RESETTING = 0x00  # 电动夹爪复位中
STATUS_REGISTER_ACT_ENABLE = 0x01  # 电动夹爪处于使能状态

# Bit 2
# gMODE
# MODE:工作模式
# 0x0:处于参数控制模式
# 0x1:处于无输入参数控制模式
STATUS_REGISTER_MODE_PARAMS = 0x00  # 处于参数控制模式
STATUS_REGISTER_MODE_NON_PARAMS = 0x04  # 处于无输入参数控制模式

# Bit 3
# gGTO
# 电动夹爪动作状态
# 0x0:停止（或在执行激活/巡检）
# 0x1:前往目标位置
STATUS_REGISTER_GTO_STOP = 0x00  # 停止（或在执行激活/巡检）
STATUS_REGISTER_GTO_TARGETING = 0x08  # 前往目标位置

# Bit 4-5
# gSTA
# 返回电动夹爪的当前状态和动作
# 0x0:电动夹爪处于复位或者巡检状态，如果已激活，需要查看故障码
# 0x1:正在激活
# 0x2:未使用，保留
# 0x3:激活完成
STATUS_REGISTER_STA_RESETTING = 0x00  # 电动夹爪处于复位或者巡检状态，如果已激活，需要查看故障码
STATUS_REGISTER_STA_ACTIVATING = 0x10  # 正在激活
STATUS_REGISTER_STA_ACTIVATED = 0x30  # 激活完成

# Bit 6-7
# gOBJ
# 目标检测，是一个内置的功能，提供是否抓到物体的状态显示，当 gGTO=0x0 时，该状态无效。
# 0x0:手指正向指定位置移动。
# 0x1:手指在张开达到指定位置时，由于接触到物体已经停止，表示为内撑模式已接触到物体。
# 0x2:手指在闭合到达指定位置时，由于接触到物体已经停止，表示为外夹模式已接触到物体。
# 0x3:手指已到达指定的位置，但没有检测到对象，或者物体已丢失或未夹住脱落。
# 注意：某些情况可能夹住了但是未能检测到物体，可能是因为被夹持的物体过细，无法有效的侦测到力的变化，因此该情况请忽略该寄存器。
STATUS_REGISTER_OBJ_TARGETING = 0x00  # 手指正向指定位置移动
STATUS_REGISTER_OBJ_OPEN_CATCHED = 0x40  # 手指在张开达到指定位置时，由于接触到物体已经停止，表示为内撑模式已接触到物体。
STATUS_REGISTER_OBJ_CLOSE_CATCHED = 0x80  # 手指在闭合到达指定位置时，由于接触到物体已经停止，表示为外夹模式已接触到物体。
STATUS_REGISTER_OBJ_UNCATCHED = 0xC0  # 手指已到达指定的位置，但没有检测到对象，或者物体已丢失或未夹住脱落。
