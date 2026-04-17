# -*- coding: utf-8 -*-
# region Biosen
# Comm
BASE_START = "{"
BASE_STOP = "}"
TERMINATOR = "#!HxSEP!#"

# 消息类型
MT_GATEWAY_HEART_BEAT = -1
MT_HEART_BEAT = 0
MT_TASK = 1
MT_QUERY = 2
MT_TROUBLESHOOT = 3
MT_ACK = 4
MT_FINISH = 5

# 方法状态
MS_SCHEDULED = 0
MS_IN_PROGRESS = 1
MS_COMPLETED = 2
MS_FAILED = 3
MS_CANCELED = 4

# 错误处理指令
TS_NO_PROCESSING = 0
TS_IGNORE = 1
TS_RETRY = 2
TS_IGNORE_OR_RETRY = 3
TS_ABORT = 4
TS_IGNORE_OR_ABORT = 5
TS_RETRY_OR_ABORT = 6
TS_IGNORE_OR_RETRY_OR_ABORT = 7

# 设备状态
# FIXME 与标准协议有描述上的不同，该部分应避免，需要考虑状态管理重构
EQUIP_STATUS_FROZEN = 0
EQUIP_STATUS_READY = 1
EQUIP_STATUS_BUSY = 2
EQUIP_STATUS_TEACHING_READY = 3
EQUIP_STATUS_TEACHING_BUSY = 4

EQUIP_STATUS_ERROR = -1
# EQUIP_STATUS_PAUSED = 3
# EQUIP_STATUS_ERROR = 4
# EQUIP_STATUS_CRITICAL = 5

# 实际连接状态
ACTUAL_DEVICE_STATUS_NULL = 0           # 未获取到设备的真实状态，设备不支持/驱动版本太低
ACTUAL_DEVICE_STATUS_CONNECT = 1        # 真实设备与驱动连接成功
ACTUAL_DEVICE_STATUS_DISCONNECT = 2     # 真实设备与驱动连接失败
ACTUAL_DEVICE_STATUS_READY = 3          # 真实设备处于准备/空闲状态(暂无逻辑)
ACTUAL_DEVICE_STATUS_BUSY = 4           # 真实设备处于忙碌状态(运行中)(暂无逻辑)
ACTUAL_DEVICE_STATUS_PAUSED = 5         # 真实设备处于动作暂停状态(暂无逻辑)
ACTUAL_DEVICE_STATUS_ERROR = 6          # 真实设备处于错误状态(暂无逻辑)
ACTUAL_DEVICE_STATUS_WARNING = 7        # 真实设备运行有风险，需要Init

# Post数据类型
DATA_TYPE_STATUS = 10  # 推送设备的状态数据

# endregion

# region 通用定义
# 分割符
DELIMITER = "-"
COMMA = ","

# 设备工作模式
OFFLINE = 0
ONLINE = 1

# 初始化状态
NO_INITIALIZED = 0
INITIALIZING = 1
INITIALIZED = 2

# 时间格式定义
TIME_FORMAT = '%Y-%m-%d %H:%M:%S.%f'

# 消息等级定义
DEBUG = 'DEBUG'         # 调试
INFO = 'INFO'           # 普通消息
WARNING = 'WARNING'     # 警告
ERROR = 'ERROR'         # 错误
CRITICAL = 'CRITICAL'   # 严重错误
# endregion

