# -*- coding: utf-8 -*-
# TODO 动态加载支持的抓手模组
class SpecialModule:
    INBORN = "inborn"

    Modules = [INBORN]


class SupportedModule:
    DH485 = "dh485"
    DHRGI485 = "dhrgi485"
    JodellEPG485 = "jodellepg485"
    RobotIO = "robotio"

    Modules = [DH485, DHRGI485, JodellEPG485, RobotIO]


# 夹持状态
STATUS_GRIPING = 0x00  # 运动中
STATUS_GRIP_NO_CATCH = 0x01  # 到达位置
STATUS_GRIP_CATCH = 0x02  # 夹住物体
STATUS_GRIP_FALL = 0x03  # 物体掉落

# 旋转状态
STATUS_RATATING = 0x00  # 旋转运动中
STATUS_RATATED = 0x01  # 旋转到达位置
STATUS_ROTARY_BLOCKING = 0x02  # 旋转堵转
