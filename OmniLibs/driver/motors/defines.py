# -*- coding: utf-8 -*-
# Constants used for communication type
CAN = "CAN"
MODBUS = "Modbus"
CANTECHNOSOFT = "CAN-Technosoft"

# Constants used for motor type (Supported motor version)
TECHNOSOFT = "Technosoft"
LEADSHINECL2C485 = "LeadShineCL2C485"
LEADSHINEL6P485 = "LeadShineL6P485"
LEADSHINELD2RS485 = "LeadShineLD2RS485"
LEADSHINELD2CAN7010 = "LeadShineLD2CAN7010"
ZEROERR = "ZeroErr"
ZEROERRCUSTOM = "ZeroErrCustom"
DMBOTS = "DMBots"
JMCIESS = "JMCIESS"
DREMPOWER = "DrEmpower"
MOONSMDXPLUSCAN = "MOONSMDXPlusCAN"
JMCIHSS57 = "JMCIHSS57"
NIMOTIONSTMCAN = "NiMotionSTMCAN"
NIMOTIONPMMCAN = "NiMotionPMMCAN"
NIMOTIONPSMCAN = "NiMotionPSMCAN"
LEADSHINECL2J485 = "LeadShineCL2J485"

COMMUNICATION_MAPS = {TECHNOSOFT: CANTECHNOSOFT,
                      LEADSHINECL2C485: MODBUS, LEADSHINECL2J485: MODBUS,
                      LEADSHINEL6P485: MODBUS, LEADSHINELD2RS485: MODBUS,
                      LEADSHINELD2CAN7010: CAN, ZEROERR: CAN, ZEROERRCUSTOM: CAN,
                      DMBOTS: CAN, JMCIESS: CAN, DREMPOWER: CAN, MOONSMDXPLUSCAN: CAN, JMCIHSS57: CAN,
                      NIMOTIONSTMCAN: CAN, NIMOTIONPMMCAN: CAN, NIMOTIONPSMCAN: CAN}

# Constants used for working mode
OFFLINE = 0
ONLINE = 1

# Callback type defined
RD_POSITION = 0
RD_CURRENT = 1
RD_VELOCITY = 2

RI_FAULT_STATUS = 10
RI_BUFFER_STATUS = 11
RI_EVENT_STATUS = 12
RI_IO_SIGNAL = 13

# Max read attempt
MAX_ATTEMPT = 3

# Constants used for motion status
ST_NONE = 0  # None status 无状态

ST_RUN_MOVE = 1  # In motion 运动中
ST_RUN_PVT = 2  # In PVT motion PVT运动中

ST_PAUSE = 1  # Pause 暂停
ST_STOP = 2  # Stop 停止
ST_CEASE = 3  # Cease 空闲
ST_HALT = 4  # Halt 急停

ST_BIT0 = 1
ST_BIT1 = 2
ST_BIT2 = 4
ST_BIT3 = 8
ST_BIT4 = 16
ST_BIT5 = 32
ST_BIT6 = 64
ST_BIT7 = 128
ST_BIT8 = 256
ST_BIT9 = 512

# Constants used for motion type
MOTION_PP = 0  # Profile Position mode 轮廓位置模式
MOTION_PV = 1  # Profile Velocity mode 轮廓速度模式
MOTION_PT = 2  # Profile Torque mode 轮廓扭矩模式
MOTION_HOMING = 3  # Homing mode 回零模式
MOTION_IP = 4  # Interpolated Position mode 位置插补模式
MOTION_CSP = 5  # Cyclic Synchronous Position mode 周期同步位置模式
MOTION_CSV = 6  # Cyclic Synchronous Velocity mode 周期同步速度模式
MOTION_CST = 7  # Cyclic Synchronous Torque mode 周期同步扭矩模式

# Constants used for motion event
MOTION_NONE = 0
MOTION_FAULT = 1
MOTION_TIMEOUT = 2
MOTION_LOST_TIMING = 3

# Constants used for position type
MOTION_ABSOLUTE = 0
MOTION_RELATIVE = 1

# Constants used to Encoder type
ABSOLUTE = 'ABSOLUTE'
RELATIVE = 'RELATIVE'

# Constants used to Loop control mode
CLOSE = 'CLOSE'
OPEN = 'OPEN'

# Constants used for PVT motion
MAX_PVT_COUNT = 127

PVT_BUFFER_SIZE_DEFAULT = 15

PVT_BUFFER_RANOUT = 2048
PVT_BUFFER_DISCARDED = 4096
PVT_BUFFER_FULL = 8192
PVT_BUFFER_LOW = 16384
PVT_BUFFER_EMPTY = 32768

PVT_DURATION = 0.01
