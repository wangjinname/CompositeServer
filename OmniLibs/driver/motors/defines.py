# Constants used for communication type
CAN = "CAN"
MODBUS = "Modbus"
CANTECHNOSOFT = "CAN-Technosoft"

# Constants used for motor type (Supported motor version)
TECHNOSOFT = "Technosoft"
LEADSHINECL2C485 = "LeadShineCL2C485"
LEADSHINEL6P485 = "LeadShineL6P485"
LEADSHINELD2CAN7010 = "LeadShineLD2CAN7010"
ZEROERR = "ZeroErr"
ZEROERRCUSTOM = "ZeroErrCustom"

COMMUNICATION_MAPS = {TECHNOSOFT: CANTECHNOSOFT,
                      LEADSHINECL2C485: MODBUS, LEADSHINEL6P485: MODBUS,
                      LEADSHINELD2CAN7010: CAN, ZEROERR: CAN, ZEROERRCUSTOM: CAN}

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

# Constants used to Encoder type
ABSOLUTE = 'ABSOLUTE'
RELATIVE = 'RELATIVE'

# Constants used to Loop control mode
CLOSE = 'CLOSE'
OPEN = 'OPEN'
