# -*- coding: utf-8 -*-
# 设备ID，在非RS-485串口模式下，固定值为0x00
DEVICE_ID = "00"

# 帧信息定义
SEND_FRAME_HEAD = "5700"
RECV_FRAME_HEAD = "3100"
FRAME_TAIL = "5041"

# 命令模式码
SET = 0x00
READ = 0x10

# 命令码
SCAN = "030403"
GET_SCAN = "030403"
GET_RESULT = "050B00"



