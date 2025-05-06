# -*- coding: utf-8 -*-
# Max command attempt
MAX_ATTEMPT = 3

# Address
ADDRESS_INITIALIZE = 0x0100  # 初始化夹爪
ADDRESS_SET_GRIPPER_FORCE = 0x0101  # 力值
ADDRESS_SET_GRIPPER_POSITION = 0x0103  # 位置
ADDRESS_SET_GRIPPER_VELOCITY = 0x0104  # 速度
ADDRESS_GET_GRIPPER_INITIALIZE_STATUS = 0x0200  # 初始化状态反馈
ADDRESS_GET_GRIPPER_STATUS = 0x0201  # 夹持状态反馈
ADDRESS_GET_GRIPPER_POSITION = 0x0202  # 位置反馈
ADDRESS_GET_ERROR_STATUS = 0x0205  # 错误/警告/信息反馈

# Initialize function params
# PGI PGE
ALL_INITIALIZE = 0x01  # 回零位（找单向位置）
REINITIALIZE = 0xA5  # 重新标定

# Set gripper force function params
GRIPPER_FORCE_MIN = 20
GRIPPER_FORCE_MAX = 100

# Set gripper position function params
GRIPPER_POSITION_MIN = 0
GRIPPER_POSITION_MAX = 65535

# Set gripper velocity function params
GRIPPER_VELOCITY_MIN = 1
GRIPPER_VELOCITY_MAX = 100

# Set gripper initialize status function params
GRIPPER_NO_INITIALIZED = 0x00  # 未初始化
GRIPPER_INITIALIZED = 0x01  # 初始化成功
GRIPPER_INITIALIZING = 0x02   # 初始化中

# Get gripper status function params
GRIPING = 0x00  # 运动中
GRIPPER_NO_CATCH = 0x01  # 到达位置
GRIPPER_CATCH = 0x02  # 夹住物体
GRIPPER_FALLING = 0x03  # 物体掉落

# Get error status function params
STATUS_OK = 0x00  # 无任何问题
STATUS_OVER_TEMPERATURE = 0x04  # 过热
STATUS_OVER_LOAD = 0x08  # 过载
STATUS_OVER_VELOCITY = 0x0B  # 过速
