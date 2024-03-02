# -*- coding: utf-8 -*-
# Position range
POSITION_MAX = 0x64
POSITION_MIN = 0x00

# Velocity range
VELOCITY_MAX = 0x64
VELOCITY_MIN = 0x01

# Torque range
TORQUE_MAX = 0x64
TORQUE_MIN = 0x01

# Initialize function params
ALL_INITIALIZE = 0x00  # 夹持闭合-张开回零
OPEN_INITIALIZE = 0x01  # 夹持张开回零
CLOSE_INITIALIZE = 0x02  # 夹持闭合回零

# Initialized Status
STATUS_NOT_INITIALIZED = 0x00  # 抓手未初始化
STATUS_INITIALIZED = 0x01  # 抓手已初始化

# Grip Status
STATUS_TARGETING = 0x00  # 手指正向指定位置移动
STATUS_OPEN_CATCHED = 0x01  # 手指在张开达到指定位置时，由于接触到物体已经停止，表示为内撑模式已接触到物体。
STATUS_CLOSE_CATCHED = 0x02  # 手指在闭合到达指定位置时，由于接触到物体已经停止，表示为外夹模式已接触到物体。
STATUS_UNCATCHED = 0x03  # 手指已到达指定的位置，但没有检测到对象
STATUS_FALLING = 0x04  # 物体已丢失或未夹住脱落
