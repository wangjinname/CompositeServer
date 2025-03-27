# -*- coding: utf-8 -*-
# Max command attempt
MAX_ATTEMPT = 3

# Address
ADDRESS_INITIALIZE = 0x0100  # 初始化夹爪
ADDRESS_SET_GRIPPER_FORCE = 0x0101  # 力值
ADDRESS_SET_GRIPPER_POSITION = 0x0103  # 位置
ADDRESS_SET_GRIPPER_VELOCITY = 0x0104  # 速度
ADDRESS_SET_ROTARY_POSITION_LOW = 0x0105  # 绝对角度低位
ADDRESS_SET_ROTARY_POSITION_HIGH = 0x0106  # 绝对角度高位
ADDRESS_SET_ROTARY_VELOCITY = 0x0107  # 旋转速度
ADDRESS_SET_ROTARY_FORCE = 0x0108  # 旋转力值
ADDRESS_SET_ROTARY_RELATIVE_POSITION = 0x0109  # 相对旋转角度
ADDRESS_GET_GRIPPER_INITIALIZE_STATUS = 0x0200  # 初始化状态反馈
ADDRESS_GET_GRIPPER_STATUS = 0x0201  # 夹持状态反馈
ADDRESS_GET_GRIPPER_POSITION = 0x0202  # 位置反馈
ADDRESS_GET_ERROR_STATUS = 0x0205  # 错误/警告/信息反馈
ADDRESS_GET_ROTARY_POSITION_LOW = 0x0208  # 旋转角度反馈（低位）
ADDRESS_GET_ROTARY_POSITION_HIGH = 0x0209  # 旋转角度反馈（高位）
ADDRESS_GET_ROTARY_INITIALIZE_STATUS = 0x020A  # 旋转初始化状态反馈
ADDRESS_GET_ROTARY_STATUS = 0x020B  # 旋转状态反馈
ADDRESS_ROTARY_STOP = 0x0502  # 旋转停止
ADDRESS_SET_ROTARY_BLOCK_MODE = 0x0505  # 旋转堵转停转配置
ADDRESS_RESET_ROTARY_POSITION = 0x0506  # 复位旋转角度

ADDRESS_SET_GRIPPER_INIT_VELOCITY = 0x1402  # 加持初始化速度
ADDRESS_SET_ROTARY_INIT_VELOCITY = 0x1407  # 旋转初始化速度

# Initialize function params
# PGI PGE
ALL_INITIALIZE = 0x01  # 回零位（找单向位置）
REINITIALIZE = 0xA5  # 重新标定

# RGI135
RGI135_ALL_INITIALIZE = 0x01  # 夹持和旋转回零（找单向位置）
RGI135_GRIPPER_INITIALIZE = 0x02  # 夹持回零位（找单向位置）
RGI135_ROTARY_INITIALIZE = 0x03  # 只旋转回零
RGI135_REINITIALIZE = 0x05  # 重新标定初始化
# RGI100
RGI100_ALL_INITIALIZE = 0x01  # 夹持单向回零(与回零方向设置有关)，旋转回零
RGI100_OPEN_INITIALIZE = 0x02  # 夹持张开回零(回零方向恢复成张开)，旋转回零
RGI100_CLOSE_INITIALIZE = 0x03  # 夹持闭合回零(回零方向恢复成闭合)，旋转回零
RGI100_GRIPPER_REINITIALIZE = 0x04  # 夹持重新标定
RGI100_GRIPPER_OPEN_INITIALIZE = 0x05  # 夹持张开回零
RGI100_GRIPPER_CLOSE_INITIALIZE = 0x06  # 夹持闭合回零
RGI100_ROTARY_COUNTERCLOCKWISE_INITIALIZE = 0x07  # 旋转逆时针回零
RGI100_REINITIALIZE = 0xA5  # 重新标定初始化(先旋转后夹持)

# Set gripper force function params
GRIPPER_FORCE_MIN = 20
GRIPPER_FORCE_MAX = 100

# Set gripper position function params
GRIPPER_POSITION_MIN = 0
GRIPPER_POSITION_MAX = 65535

# Set gripper velocity function params
GRIPPER_VELOCITY_MIN = 1
GRIPPER_VELOCITY_MAX = 100

# Set rotary position function params
ROTARY_POSITION_MIN = -160 * 32768
ROTARY_POSITION_MAX = 160 * 32767

# Set rotary velocity function params
ROTARY_VELOCITY_MIN = 1
ROTARY_VELOCITY_MAX = 100

# Set rotary relative position function params
ROTARY_RELATIVE_POSITION_MIN = -32768
ROTARY_RELATIVE_POSITION_MAX = 32767

# Set rotary force function params
ROTARY_FORCE_MIN = 20
ROTARY_FORCE_MAX = 100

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

# Get rotary initialize status function params
ROTARY_NO_INITIALIZED = 0x00  # 未初始化
ROTARY_INITIALIZED = 0x01  # 初始化成功
ROTARY_INITIALIZING = 0x02  # 正在初始化

# Get rotary status function params
ROTARY_RUNNING = 0x00  # 运动中
ROTARY_MOTION_COMPLETED = 0x01  # 到达位置
ROTARY_BLOCKING = 0x02  # 堵转

# Rotary stop function params
ROTARY_STOP = 0x01  # 夹爪停止

# Set rotary block mode function params
ROTARY_BLOCK_CONTINUED = 0x00  # 旋转堵转不停转
ROTARY_BLOCK_STOPPED = 0x01  # 旋转堵转停转

# Reset rotary position function params
ROTARY_RESET_POSITION = 0x01  # 复位旋转角度为±360°以内
ROTARY_RESET_POSITION_AND_INITIALIZE = 0xA5  # 实际旋转到初始化位置（0°），并复位旋转角度为0°
