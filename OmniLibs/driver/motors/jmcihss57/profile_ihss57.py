# -*- coding: utf-8 -*-
#
#  ~~~~~~~~~~~~
#
#  JMC IHSS57 Driver CAN-Open API base on PCAN-Open DS402
#  Inspired by the canopen BaseNode402
#
#  ~~~~~~~~~~~~
#
#  ------------------------------------------------------------------
#  Author : Nate Huang
#  Last change: 2024-03-27
#
#  Language: Python 3.x
#  ------------------------------------------------------------------
#
import time

from SitePackages import RemoteNode
from SitePackages import SdoCommunicationError

from OmniLibs import logger


# Report by Homing Method(0x6098)
class HomingMethod(object):
    HomingMethod_00 = 0x00  # 不运动，以当前位置为机械原点
    HomingMethod_01 = 0x01  # 向左运动，碰到CW限位时停止运动
    HomingMethod_02 = 0x02  # 向右运动，碰到CCW限位时停止运动
    HomingMethod_03 = 0x03  # 向左运动，碰到CW限位后，向右运行，碰到机械原点SW限位时停止运动
    HomingMethod_04 = 0x04  # 向右运动，碰到CCW限位后，向左运行，碰到机械原点SW限位时停止运动
    HomingMethod_05 = 0x05  # 向左运动，碰到CW限位后，向右运行，移出CW限位后，再向左运行，碰到CW限位后停止运动
    HomingMethod_06 = 0x06  # 向右运动，碰到CCW限位后，向左运行，移出CCW限位后，再向右运行，碰到CCW限位后停止运动
    # 高速向左运行,若未遇到机械原点SW限位则继续向左运行,如遇CW限位开关,则转换速度方向，
    # 向右高速运行,遇到机械原点SW限位开关后快速降低,出限位开关后再低速向左运行,碰到SW限位，停止运动
    HomingMethod_07 = 0x07
    # 高速向右运行, 若未遇到机械原点SW限位则继续向右运行, 如遇CCW限位开关, 则转换速度方向，
    # 向左高速运行, 遇到机械原点SW限位开关后快速降低, 出限位开关后再低速向右运动, 碰到SW限位，停止运动
    HomingMethod_08 = 0x08
    # 高速向左遇到CW限位开关后快速降低,然后向右低速移动,出限位开关后再低速向左运行,碰到CW限位停止运动(注:此模式可以设置正负回零偏移)。
    HomingMethod_09 = 0x09
    # 高速向右遇到限位开关后快速降低,然后向左低速移动,出限位开关后再低速向右运动,碰到CCW限位停止运动(注:此模式可以设置正负回零偏移)。
    HomingMethod_10 = 0x0A
    # 高速向左运行,若未遇到机械原点SW限位则继续向左运行,如遇CW限位开关,则转换速度方向，
    # 向右高速运行,遇到机械原点SW限位开关后快速降低,出限位开关后再低速向左运行,碰到SW限位停止运动(注:此模式可以设置正负回零偏移)。
    HomingMethod_11 = 0x0B
    # 高速向右运行,若未遇到机械原点SW限位则继续向右运行,如遇CCW限位开关,则转换速度方向，
    # 向左高速运行,遇到机械原点SW限位开关后快速降伯低,出限位开关后再低速向右运动,碰到SW限位停止运动(注:此模式可以设置正负回零偏移)。
    HomingMethod_12 = 0x0C


# Report by Quick stop(0x605A)
class OptionQuickStop(object):
    # Braking with slow down ramp (deceleration ramp depending on operating mode)
    # and subsequent state change to Switch on disabled
    BRAKING_SLOW_AND_TURN_DISABLE = 0x01
    # Braking with quick stop ramp (6085h)
    # and subsequent state change to Switch on disabled
    BRAKING_FAST_AND_TURN_DISABLE = 0x02


# Report by Halt(0x605D)
class OptionHalt(object):
    # Halt with slow down ramp (deceleration ramp depending on operating mode)
    HALT_SLOW = 0x01
    # Halt with quick stop ramp
    HALT_FAST = 0x02
    # Halt immediately
    HALT_IMMEDIATELY = 0x03


# Report by Error Register(0x1001)
class ErrorRegister(object):
    ER_GENERIC_ERROR = 0x01  # 一般性错误（Generic error）
    ER_CURRENT = 0x02  # 电流错误 （Current）
    ER_VOLTAGE = 0x04  # 电压错误（Voltage）
    ER_TEMPERATURE = 0x08  # 温度错误（Temperature）
    ER_COMMUNICATION_ERROR = 0x10  # 通讯错误（数据溢出、 错误） Communication error (overrun, error state)
    ER_DEVICE_PROFILE_SPECIFIC = 0x20  # 配置文件错误（Device profile specific）


# Report by EMCY Object from CAN-Open network
class AbortCodes(object):
    AC_NO_ABORT = 0x00000000  # 通讯成功（Communication successful）
    AC_TOGGLE_ERROR = 0x05030000  # 触发位没有切换（Toggle bit not alternated）
    AC_SDO_TIMEOUT = 0x05040000  # SDO 协议超时（SDO protocol timed out）
    AC_COMMAND_UNKNOWN = 0x05040001  # 非法或未知的客户端 / 服务器命令字（Command specifier unknown）
    AC_CRC_ERROR = 0x05040004  # CRC 校验失败（CRC check failed）
    AC_ACCESS_ERROR = 0x06010000  # 对象不支持访问（Unsupported access to an object）
    AC_WRITE_ONLY_ERROR = 0x06010001  # 试图读只写对象（Read command to a write only object）
    AC_READ_ONLY_ERROR = 0x06010002  # 试图写只读对象（Write command to a read only object）
    AC_SUBINDEX_CAN_NOT_BE_WRITTEN = 0x06010003  # 子索引不能写入（Subindex can not be written）
    AC_SDO_NOT_SUPPORTED = 0x06010004  # 不支持 SDO 访问（SDO complete access not supported）
    AC_OBJECT_NOT_EXIST = 0x06020000  # 对象字典中对象不存在（Last read or write command had wrong object index or subindex）
    AC_PDO_MAPPING_ERROR = 0x06040041  # 对象不能映射到 PDO（Object is not mappable to the PDO）
    AC_PDO_LENGTH_ERROR = 0x06040042  # PDO 长度错误（PDO length error）
    AC_GENERAL_PARAM_ERROR = 0x06040043  # 一般性参数错误（General parameter error）
    AC_GENERAL_INTERNAL_ERROR = 0x06040047  # 一般性设备内部不兼容（General internal in compatibility in device）
    AC_HARDWARE_ERROR = 0x06060000  # 硬件错误导致对象访问失败（Access failed due to hardware error）
    AC_SERVICE_PARAM_ERROR = 0x06070010  # 服务参数长度不匹配（length of service parameter do not match）
    AC_SERVICE_PARAM_TOO_SHORT = 0x06070013  # 服务参数长度太短（length of service parameter too low）
    AC_SUBINDEX_ERROR = 0x0609011  # 子索引不存在（Last read or write command had wrong object subindex）
    AC_VALUE_RANGE_ERROR = 0x06090030  # 超出参数数值的值范围（Value range of parameter exceeded）
    AC_GENERAL_ERROR = 0x08000000  # 一般性错误（General error）
    AC_TRANSFEROR_STORE_ERROR = 0x08000020  # 数据不能发送或保存到应用（Data can not be transferred or stored）
    # 当前设备状态导致数据不能发送或保存到应用
    # （Data can not be transferred or stored to application because of present device state）
    AC_WRONG_DEVICE_STATE_ERROR = 0x08000022
    AC_PASSWORD_ERROR = 0x0F00FFBE  # 密码错误（Password is incorrect）
    AC_ILLEGAL_COMMAND_ERROR = 0x0F00FFBF  # 非法（不存在） 的指令代码（Command code is illegal(does not exist)）
    AC_WRONG_NMT_STATE_ERROR = 0x0F00FFC0  # 设备处于错误的 NMT 状态（Device is in wrong NMT state）


# Report by Errorcode Register(0x603F)
class DeviceError(object):
    DE_READY_TO_SWITCH_ON = 0x0000  # 伺服准备好（Ready to switch on）
    DE_GENERAL_ERROR = 0x0001  # 常规错误
    DE_CURRENT_ERROR = 0x0002  # 电流错误
    DE_VOLTAGE_ERROR = 0x0004  # 电压错误
    DE_TEMPERATURE_ERROR = 0x0008  # 温度报警
    DE_COMMUNICATION_ERROR = 0x0010  # 通信错误
    DE_PHASE_ERROR = 0x0020  # 电机缺相
    DE_CONTROL_ERROR = 0x0040  # 位置超差


# /********************************************************************************************************************/
# /***************************************      JMC IHSS57 Object Dictionary      *************************************/
# /********************************************************************************************************************/
class ODJMCIHSS57(object):
    # Communication Profile Area
    OD_DEVICE_TYPE = (0x1000, 0x00)  # 设备类型（Device type）
    OD_ERROR_REGISTER = (0x1001, 0x00)  # 错误寄存器（Error register）
    OD_PREDEFINED_ERROR_FIELD = (0x1003, 0x00)  # 预定义错误字段（Pre-Defined error field）
    OD_COBID_SYNC_MESSAGE = (0x1005, 0x00)  # 同步报文 COB-ID（COB-ID SYNC message）
    OD_COMMUNICATION_CYCLE_PERIOD = (0x1006, 0x00)  # 同步循环周期（Communication cycle period）
    OD_SYNCHRONOUS_WINDOW_LENGTH = (0x1007, 0x00)  # 同步窗口长度（Synchronous window length）
    OD_MANUFACTURE = (0x1008, 0x00)  # 制造商设备名称（Manufacturer device name）
    OD_MANUFACTURE_HARDWARE_VERSION = (0x1009, 0x00)  # 制造商硬件版本（Manufacturer hardware version）
    OD_MANUFACTURE_SOFTWARE_VERSION = (0x100A, 0x00)  # 制造商软件版本（Manufacturer software version）
    OD_NODEID = (0x100B, 0x00)  # 节点 ID 设置（Node ID）
    OD_GUARD_TIME = (0x100C, 0x00)  # 节点保护时间（Guard time）
    OD_LIFE_TIME_FACTOR = (0x100D, 0x00)  # 寿命因子（Life time factor）
    OD_SAVE_PARAMETERS = (0x1010, 0x01)  # 保存参数（Save parameters）
    OD_COBID_EMCY = (0x1014, 0x00)  # 紧急状态对象 COB-ID（COB-ID EMCY）
    OD_CONSUMER_HEARTBEAT_TIME_NUMBER_OF_SUBINDEXES = (0x1016, 0x00)  # 消费者心跳时间（Consumer heartbeat time）
    OD_CONSUMER_HEARTBEAT_TIME1 = (0x1016, 0x01)  # 消费者心跳时间 1（Consumer heartbeat time 1）
    OD_CONSUMER_HEARTBEAT_TIME2 = (0x1016, 0x02)  # 消费者心跳时间 2（Consumer heartbeat time 2）
    OD_CONSUMER_HEARTBEAT_TIME3 = (0x1016, 0x03)  # 消费者心跳时间 3（Consumer heartbeat time 3）
    OD_PRODUCER_HEARTBEAT_TIME = (0x1017, 0x00)  # 生产者心跳时间（Producer heartbeat time）
    OD_IDENTITY_OBJECT_VENDOR_ID = (0x1018, 0x01)  # 设备对象描述（Identity object）-厂商 ID（Vendor ID）
    OD_IDENTITY_OBJECT_PRODUCT_CODE = (0x1018, 0x02)  # 设备对象描述（Identity object）-产品代码（Product code）
    OD_IDENTITY_OBJECT_REVISION = (0x1018, 0x03)  # 设备对象描述（Identity object）-修订号（Revision）
    OD_IDENTITY_OBJECT_SERIAL_NUMBER = (0x1018, 0x04)  # 设备对象描述（Identity object）-序列号（Serial number）

    # Standardised Device Profile Area
    OD_ERROR_CODE = (0x603F, 0x00)  # 错误代码（Error code）
    OD_CONTROL_WORD = (0x6040, 0x00)  # 控制字（Control word）
    OD_STATUS_WORD = (0x6041, 0x00)  # 状态字（Status word）
    OD_QUICK_STOP_OPTION_CODE = (0x605A, 0x00)  # 急停代码（Quick stop option code）
    OD_HALT_OPTION_CODE = (0x605D, 0x00)  # 停止选项代码（Halt option code）
    OD_MODES_OF_OPERATION = (0x6060, 0x00)  # 运行模式（Modes of operation）
    OD_MODES_OF_OPERATION_DISPLAY = (0x6061, 0x00)  # 运行模式显示（Modes of operation display）
    OD_ACTUAL_POSITION_VALUE = (0x6064, 0x00)  # 实际位置（Actual position value）
    OD_ACTUAL_VELOCITY = (0x606C, 0x00)  # 速度实际值（Actual velocity）
    OD_TARGET_TORQUE = (0x6071, 0x00)  # 目标扭矩（Target torque）
    OD_TORQUE_ACTUAL_VALUE = (0x6077, 0x00)  # 实际扭矩（Torque actual value）
    OD_TORQUE_SLOPE = (0x6087, 0x00)  # 扭矩斜坡（Torque slope）
    OD_TARGET_POSITION = (0x607A, 0x00)  # 目标位置（Target position）
    OD_HOME_OFFSET = (0x607C, 0x00)  # 原点补偿值（Home offset）
    OD_PROFILE_VELOCITY = (0x6081, 0x00)  # 轮廓速度（Profile velocity）
    OD_PROFILE_ACCELERATION = (0x6083, 0x00)  # 轮廓加速度（Profile acceleration）
    OD_PROFILE_DECELERATION = (0x6084, 0x00)  # 轮廓减速度（Profile deceleration）
    OD_QUICK_STOP_DECELERATION = (0x6085, 0x00)  # 急停减速度（Quick stop deceleration）
    OD_HOMING_METHOD = (0x6098, 0x00)  # 回零方式（Homing method）
    OD_HOMING_MECHANICAL_ORIGIN_VELOCITY = (0x6099, 0x01)  # 回机械原点的速度（Homing mechanical origin velocity）
    OD_HOMING_VELOCITY = (0x6099, 0x02)  # 回零速度（Homing velocity）
    OD_HOMING_ACCELERATION = (0x609A, 0x00)  # 回零加速度（Homing acceleration）


# /********************************************************************************************************************/
# /*********************************************      JMC IHSS57 State      *******************************************/
# /********************************************************************************************************************/
class StateJMCIHSS57(object):
    # JMC IHSS57 Driver Controlword (0x6040) commands
    # Bit 0     | Switch on               | 1-valid, 0-invalid
    # Bit 1     | Enable voltage          | 1-valid, 0-invalid
    # Bit 2     | Quick stop              | 1-valid, 0-invalid
    # Bit 3     | Enable operation        | 1-valid, 0-invalid
    # Bit 4~6   | Operation mode specific | Related to each servo operation mode
    # Bit 7     | Fault reset             | Valid rising edge
    # Bit 8     | Halt                    | 0 -> 1 - Halt, 1 -> 0 - Keep running
    # Bit 9     | Operation mode specific | Related to each servo operation mode
    # Bit 10    | No define               | No defined
    # Bit 11~15 | No define               | No defined

    # Servo operation mode
    # Operation mode | Bit4          | Bit5                   | Bit6              | Bit8      | Bit9       | Bit11~Bit15
    # PP             | new set-point | change set immediately | absolute/relative | halt      | continuous | reserved
    # PV             | reserverd     | reserverd              | reserverd         | reserverd | reserved   | reserved
    # PT             | reserverd     | reserverd              | reserverd         | reserverd | reserved   | reserved
    # HM             | homing start  |
    # IP             |                                      not support
    # CSP            |                                      not support
    # CSV            |                                      not support
    # CST            |                                      not support
    CW_OPERATION_ENABLED = 0x000F  # Valid Bit0~3
    CW_SHUTDOWN = 0x0003  # Valid Bit1 and Bit2, Default 7, JMC IHSS57 Specific
    CW_SWITCH_ON = 0x0003  # Valid Bit0~2
    CW_QUICK_STOP = 0x0002  # Valid Bit1
    CW_DISABLE_VOLTAGE = 0x0001  # Invalid all
    CW_SWITCH_ON_DISABLED = 0x0080  # Valid Bit7
    CW_HALT = 0x0100  # Valid Bit8

    # JMC IHSS57 Specific
    # Profile Position Mode
    CW_PP_NEW_SET_POINT = 0x0010  # New set-point in PP operation mode
    CW_PP_CHANGE_SET_IMMEDIATELY = 0x0020  # Change set immediately in PP operation mode
    CW_PP_RELATIVE = 0x0040  # Relative mode in PP operation mode, default Absolute mode
    CW_PP_CONTINUOUS = 0x0200  # Continuous motion in PP operation mode
    # Homing Mode
    CW_HOMING_START = 0x0010  # Motion is stopped, driver decelerates

    CW_CODE_COMMANDS = {
        CW_SWITCH_ON_DISABLED: 'SWITCH ON DISABLED',
        CW_DISABLE_VOLTAGE: 'DISABLE VOLTAGE',
        CW_SHUTDOWN: 'READY TO SWITCH ON',
        CW_SWITCH_ON: 'SWITCHED ON',
        CW_OPERATION_ENABLED: 'OPERATION ENABLED',
        CW_QUICK_STOP: 'QUICK STOP ACTIVE',
    }

    CW_COMMANDS_CODE = {
        'SWITCH ON DISABLED': CW_SWITCH_ON_DISABLED,
        'DISABLE VOLTAGE': CW_DISABLE_VOLTAGE,
        'READY TO SWITCH ON': CW_SHUTDOWN,
        'SWITCHED ON': CW_SWITCH_ON,
        'OPERATION ENABLED': CW_OPERATION_ENABLED,
        'QUICK STOP ACTIVE': CW_QUICK_STOP,
    }

    # JMC IHSS57 Driver Statusword (0x6041) information (Bit7~15 reserverd)
    # Bit 0     | Ready to switch on
    # Bit 1     | Switched on
    # Bit 2     | Operation enabled
    # Bit 3     | Fault
    # Bit 4     | Voltage enabled
    # Bit 5     | Quick stop
    # Bit 6     | Switch on disabled
    #
    # Operation Mode         | Bit6 | Bit5 | Bit4 | Bit3 | Bit2 | Bit1 | Bit0 | Description
    # Not ready to switch on | 0    | 0    | x    | 0    | 0    | 0    | 0    | 驱动功能已禁用
    # Switch on disabled     | 0    | 1    | x    | 0    | 0    | 0    | 0    | 初始化完成、驱动器参数可以修改、驱动功能已禁用
    # Ready to switch on     | 0    | 1    | x    | 0    | 0    | 0    | 1    | 驱动器参数可以修改、驱动功能已禁用
    # Switched on            | 0    | 1    | x    | 0    | 0    | 1    | 1    | 驱动功能已禁用、驱动器等待打开伺服使能
    # Operation enabled      | 0    | 1    | x    | 0    | 1    | 1    | 1    | 未检测到故障、启用驱动功能、电机使能
    # Quick stop active      | 0    | 0    | x    | 0    | 1    | 1    | 1    | 执行快速停机功能、启用驱动功能、电机使能
    # Fault reaction active  | 0    | 0    | x    | 1    | 1    | 1    | 1    | 驱动器出现故障、执行快速停机功能
    # Fault                  | 0    | 0    | x    | 1    | 0    | 0    | 0    | 驱动器出现故障、驱动器参数可以修改、驱动功能已禁用
    #
    # Bit 4: Bit 4=1 表示母线电压正常. 如果电压欠压或电压过高, 不能从 Switched on 转换到 Operation enabled.
    # Bit 7: 如果状态字的 Bit 7 (警告) 为 1. 则表示存在警告事件.
    # 警告不是错误或故障 (例如,超出温度限制,动作停止) . 状态的 PDS FSA 不会改变. 警告的原因会在错误对象 (0x603F) 中给出.
    # Bit 8: 如果状态字的 Bit 8 (暂停) 为 1. 则电机暂停运行.
    # Bit 9: 电机运行标志，0-电机未运行，1-电机运行
    # Bit 10: 到达目标:
    # 1) 当状态字 Bit 10 置为 1 时, 表示电机到达预设值.
    # 2) 在运行模式修改时, Bit 10 置为 1.
    # Bit 11: Bit 11 为SW机械原点限位标志.
    # Bit 12: Bit 12 用于监控当前运行模式.
    # 1) 位置模式: 0-不可设置新位置，1-可设置新位置
    # 2) 速度模式: 0-速度不为0，1-速度等于0
    # 3) 回零模式: 0-回零未完成，1-回零完成
    # 4) 转矩模式: 0-未达到转矩，1-达到转矩
    # Bit 13: Bit 13 仅当需要再进一步处理之前的错误时, 才变为 1.
    # 1) 位置模式: 0-正常运行，1-位置超差
    # 2) 速度模式: 0-未达到最大加速度，1-达到最大加速度
    # 3) 回零模式: 0-回零无错误，1-回零错误
    # Bit 14: Bit 14 为CW顺时针方向限位标志.
    # Bit 15: Bit 15 为CCW逆时针方向限位标志.

    # Statusword 0x6041 bitmask and values in the list in the dictionary value
    SW_MASK = {
        'NOT READY TO SWITCH ON': (0x004F, 0x0000),
        'SWITCH ON DISABLED': (0x004F, 0x0040),
        'READY TO SWITCH ON': (0x006F, 0x0021),
        'SWITCHED ON': (0x006F, 0x0023),
        'OPERATION ENABLED': (0x006F, 0x0027),
        'FAULT': (0x004F, 0x0008),
        'FAULT REACTION ACTIVE': (0x004F, 0x000F),
        'QUICK STOP ACTIVE': (0x006F, 0x0007),

        # JMC IHSS57 Specific
        'WARNING': (0x0080, 0x0080),  # Check error from 0x1001
        'HALT': (0x0100, 0x0100),
        'MOTION COMPLETED': (0x0400, 0x0400),
        'MOTION RUNNING': (0x0200, 0x0200),
        # 'SW Trigger': (0x0800, 0x0800),
        # 'CW Trigger': (0x4000, 0x4000),
        # 'CCW Trigger': (0x8000, 0x8000),

        # Profile Position Mode
        # New target position accepted
        'TARGET VALUE ACKNOWLEDGE': (0x1000, 0x1000),
        # Control error
        'CONTROL ERROR': (0x2000, 0x2000),

        # Profile Velocity Mode
        # Velocity is zero
        'ZERO VELOCITY': (0x1000, 0x1000),
        # Reach max acceleration
        'MAX ACCELERATION': (0x2000, 0x2000),

        # Homing Mode
        # Homing completed
        'HOMING COMPLETED': (0x1000, 0x1000),
        # Homing error
        'HOMING ERROR': (0x2000, 0x2000),
    }

    # Transition path to reach and state without a direct transition
    NEXTSTATE2ANY = {
        ('SWITCH ON DISABLED',): 'READY TO SWITCH ON',
        ('READY TO SWITCH ON',): 'SWITCHED ON',
        ('SWITCHED ON',): 'OPERATION ENABLED',
    }

    # Not trasitionable table from The JMC IHSS57 Device State Machine
    NOT_TRANSITIONTABLE_TABLE = ['START', 'NOT READY TO SWITCH ON',
                                 'FAULT REACTION ACTIVE', 'FAULT']

    # Conditional tansition table from The JMC IHSS57 Device State Machine
    CONDITIONAL_TRANSITIONTABLE = {'QUICK STOP ACTIVE': 'OPERATION ENABLED'}

    # Automatic tansition table from the JMC IHSS57 Device State Machine
    AUTOMATIC_TRANSITIONTABLE = [('NOT READY TO SWITCH ON', 'START'),
                                 ('SWITCH ON DISABLED', 'NOT READY TO SWITCH ON'),
                                 ('FAULT', 'QUICK STOP ACTIVE'),
                                 ('READY TO SWITCH ON', 'SWITCHED ON'),
                                 ('SWITCHED ON', 'READY TO SWITCH ON'),
                                 ('READY TO SWITCH ON', 'SWITCH ON DISABLED')]
                                 # ('SWITCHED ON', 'QUICK STOP ACTIVE')]

    # Tansition table from the JMC IHSS57 Device State Machine
    TRANSITIONTABLE = {
        # disable_voltage ---------------------------------------------------------------------
        ('READY TO SWITCH ON', 'SWITCH ON DISABLED'): CW_DISABLE_VOLTAGE,  # transition 7
        ('OPERATION ENABLED', 'SWITCH ON DISABLED'): CW_DISABLE_VOLTAGE,  # transition 9
        ('SWITCHED ON', 'SWITCH ON DISABLED'): CW_DISABLE_VOLTAGE,  # transition 10
        ('QUICK STOP ACTIVE', 'SWITCH ON DISABLED'): CW_DISABLE_VOLTAGE,  # transition 12
        # automatic ---------------------------------------------------------------------------
        ('START', 'NOT READY TO SWITCH ON'): None,  # transition 0
        ('NOT READY TO SWITCH ON', 'SWITCH ON DISABLED'): None,  # transition 1
        ('FAULT REACTION ACTIVE', 'FAULT'): None,  # transition 14
        # shutdown ----------------------------------------------------------------------------
        ('SWITCH ON DISABLED', 'READY TO SWITCH ON'): CW_SHUTDOWN,  # transition 2
        ('SWITCHED ON', 'READY TO SWITCH ON'): CW_SHUTDOWN,  # transition 6
        ('OPERATION ENABLED', 'READY TO SWITCH ON'): CW_SHUTDOWN,  # transition 8
        # switch_on ---------------------------------------------------------------------------
        ('READY TO SWITCH ON', 'SWITCHED ON'): CW_SWITCH_ON,  # transition 3
        ('OPERATION ENABLED', 'SWITCHED ON'): CW_SWITCH_ON,  # transition 5
        # enable_operation --------------------------------------------------------------------
        ('SWITCHED ON', 'OPERATION ENABLED'): CW_OPERATION_ENABLED,  # transition 4
        # Quick Stopping, keep driver enable in transition 13
        ('QUICK STOP ACTIVE', 'FAULT REACTION ACTIVE'): CW_OPERATION_ENABLED,  # transition 13
        ('QUICK STOP ACTIVE', 'OPERATION ENABLED'): CW_OPERATION_ENABLED,  # transition 16
        ('READY TO SWITCH ON', 'OPERATION ENABLED'): CW_OPERATION_ENABLED,  # transition 17 special for JMC JHSS57
        # quickstop ---------------------------------------------------------------------------
        ('OPERATION ENABLED', 'QUICK STOP ACTIVE'): CW_QUICK_STOP,  # transition 11
        # fault -------------------------------------------------------------------------------
        ('FAULT', 'SWITCH ON DISABLED'): CW_SWITCH_ON_DISABLED,  # transition 15
    }

    @staticmethod
    def next_state_indirect(target):
        """
            Return the next state needed to reach any state indirectly.

            The chosen path always points toward the OPERATION ENABLED state, except when
            coming from QUICK STOP ACTIVE.  In that case, it will cycle through SWITCH ON
            DISABLED first, as there would have been a direct transition if the opposite was
            desired.

            :param target: Target state.

            :return: Next target to change.
        """
        for cond, next_state in StateJMCIHSS57.NEXTSTATE2ANY.items():
            if target in cond:
                return next_state


# /********************************************************************************************************************/
# /*********************************************      Operation Mode      *********************************************/
# /********************************************************************************************************************/
class OperationMode(object):
    NO_MODE = 0  # 无运动模式
    PROFILED_POSITION = 1  # 轮廓位置模式
    VELOCITY = 2  # 速度模式
    PROFILED_VELOCITY = 3  # 轮廓速度模式
    PROFILED_TORQUE = 4  # 轮廓扭矩模式
    HOMING = 6  # 回零模式
    # INTERPOLATED_POSITION = 7  # Not supported
    # CYCLIC_SYNCHRONOUS_POSITION = 8  # Not supported
    # CYCLIC_SYNCHRONOUS_VELOCITY = 9  # Not supported
    # CYCLIC_SYNCHRONOUS_TORQUE = 10  # Not supported

    # OPEN_LOOP_SCALAR_MODE = -1  # Not supported
    # OPEN_LOOP_VECTOR_MODE = -2  # Not supported

    CODE2NAME = {
        NO_MODE: 'NO MODE',
        PROFILED_POSITION: 'PROFILED POSITION',
        VELOCITY: 'VELOCITY',
        PROFILED_VELOCITY: 'PROFILED VELOCITY',
        PROFILED_TORQUE: 'PROFILED TORQUE',
        HOMING: 'HOMING',
        # INTERPOLATED_POSITION: 'INTERPOLATED POSITION',
        # CYCLIC_SYNCHRONOUS_POSITION: 'CYCLIC SYNCHRONOUS POSITION',
        # CYCLIC_SYNCHRONOUS_VELOCITY: 'CYCLIC SYNCHRONOUS VELOCITY',
        # CYCLIC_SYNCHRONOUS_TORQUE: 'CYCLIC SYNCHRONOUS TORQUE',
    }

    NAME2CODE = {
        'NO MODE': NO_MODE,
        'PROFILED POSITION': PROFILED_POSITION,
        'VELOCITY': VELOCITY,
        'PROFILED VELOCITY': PROFILED_VELOCITY,
        'PROFILED TORQUE': PROFILED_TORQUE,
        'HOMING': HOMING,
        # 'INTERPOLATED POSITION':        INTERPOLATED_POSITION,
        # 'CYCLIC SYNCHRONOUS POSITION': CYCLIC_SYNCHRONOUS_POSITION,
        # 'CYCLIC SYNCHRONOUS VELOCITY': CYCLIC_SYNCHRONOUS_VELOCITY,
        # 'CYCLIC SYNCHRONOUS TORQUE': CYCLIC_SYNCHRONOUS_TORQUE,
    }

    SUPPORTED = {
        'NO MODE': 0x0000,
        'PROFILED POSITION': 0x0001,
        'VELOCITY': 0x0002,
        'PROFILED VELOCITY': 0x0004,
        'PROFILED TORQUE': 0x0008,
        'HOMING': 0x0020,
        # 'INTERPOLATED POSITION':        0x0040,
        # 'CYCLIC SYNCHRONOUS POSITION': 0x0080,
        # 'CYCLIC SYNCHRONOUS VELOCITY': 0x0100,
        # 'CYCLIC SYNCHRONOUS TORQUE': 0x0200,
    }


# /********************************************************************************************************************/
# /******************************************      JMC IHSS57 Base Node      ******************************************/
# /********************************************************************************************************************/
class BaseNodeJMCIHSS57(RemoteNode):
    """
        A CANopen JMC IHSS57 profile slave node.

        :param node_id: Node ID (set to None or 0 if specified by object dictionary)
        :param object_dictionary: Object dictionary as an ODJMCIHSS57.
    """
    TIMEOUT_RESET_FAULT = 1.4  # seconds
    TIMEOUT_SWITCH_OP_MODE = 1.5  # seconds
    TIMEOUT_SWITCH_STATE_SINGLE = 2.4  # seconds
    TIMEOUT_CHECK_TPDO = 1.2  # seconds
    TIMEOUT_HOMING_DEFAULT = 30  # seconds

    def __init__(self, node_id, object_dictionary):
        super(BaseNodeJMCIHSS57, self).__init__(node_id, object_dictionary)
        self.__tpdo_values = {}  # { index: value from last received TPDO }
        self.__tpdo_pointers = {}  # { index: pdo.Map instance }
        self.__rpdo_pointers = {}  # { index: pdo.Map instance }
        self.__op_mode_support = None  # Supported operation mode, Get from 0x6052 (Supported drive modes)

    @property
    def tpdo_value(self):
        return self.__tpdo_values

    @property
    def op_mode(self):
        """
            The node's Operation Mode stored in the object 0x6061.

            Uses SDO or PDO to access the current value.  The modes are passed as one of the
            following strings:

            - 'NO MODE'
            - 'PROFILED POSITION'
            - 'VELOCITY'
            - 'PROFILED VELOCITY'
            - 'PROFILED TORQUE'
            - 'HOMING'
            - 'INTERPOLATED POSITION' (Not supported)
            - 'CYCLIC SYNCHRONOUS POSITION' (Not supported)
            - 'CYCLIC SYNCHRONOUS VELOCITY' (Not supported)
            - 'CYCLIC SYNCHRONOUS TORQUE' (Not supported)
            - 'OPEN LOOP SCALAR MODE' (Not supported)
            - 'OPEN LOOP VECTOR MODE' (Not supported)

            :raises TypeError: When setting a mode not advertised as supported by the node.
            :raises RuntimeError: If the switch is not confirmed within the configured timeout.
        """
        (index, subindex) = ODJMCIHSS57.OD_MODES_OF_OPERATION_DISPLAY
        try:
            pdo = self.__tpdo_pointers[index].pdo_parent
            if pdo.is_periodic:
                timestamp = pdo.wait_for_reception(timeout=self.TIMEOUT_CHECK_TPDO)
                if timestamp is None:
                    raise RuntimeError("Timeout getting node {0}'s mode of operation.".format(
                        self.id))
            code = self.__tpdo_values[index]
        except KeyError:
            # logger.warning('The object 0x6061 is not a configured TPDO, fallback to SDO')
            code = self.sdo[index].raw
        return OperationMode.CODE2NAME[code]

    @op_mode.setter
    def op_mode(self, mode):
        """
            The node's Operation Mode set in the object 0x6060.

            Uses SDO or PDO to access the current value.  The modes are passed as one of the
            following strings:

            - 'NO MODE'
            - 'PROFILED POSITION'
            - 'VELOCITY'
            - 'PROFILED VELOCITY'
            - 'PROFILED TORQUE'
            - 'HOMING'
            - 'INTERPOLATED POSITION' (Not supported)
            - 'CYCLIC SYNCHRONOUS POSITION' (Not supported)
            - 'CYCLIC SYNCHRONOUS VELOCITY' (Not supported)
            - 'CYCLIC SYNCHRONOUS TORQUE' (Not supported)
            - 'OPEN LOOP SCALAR MODE' (Not supported)
            - 'OPEN LOOP VECTOR MODE' (Not supported)
        """
        try:
            (index, subindex) = ODJMCIHSS57.OD_MODES_OF_OPERATION
            if mode not in OperationMode.SUPPORTED:
                raise TypeError(
                    'Operation mode {m} not suppported on node {n}.'.format(n=self.id, m=mode))
            timeout = time.monotonic() + self.TIMEOUT_SWITCH_OP_MODE
            while self.op_mode != mode:
                # Update operation mode in RPDO if possible, fall back to SDO
                if index in self.__rpdo_pointers:
                    self.__rpdo_pointers[index].raw = OperationMode.NAME2CODE[mode]
                    pdo = self.__rpdo_pointers[index].pdo_parent
                    if not pdo.is_periodic:
                        pdo.transmit()
                else:
                    self.sdo[index].raw = OperationMode.NAME2CODE[mode]
                # Check timed out
                if time.monotonic() > timeout:
                    raise RuntimeError(
                        "Timeout setting node {0}'s new mode of operation to {1}.".format(
                            self.id, mode))
                time.sleep(0.01)
            logger.info('Set node {n} operation mode to {m}.'.format(n=self.id, m=mode))
        except SdoCommunicationError as e:
            logger.warning('[SDO communication error] Cause: {0}'.format(str(e)))
            raise e
        except (RuntimeError, ValueError) as e:
            logger.warning('{0}'.format(str(e)))
            raise e

    # ///////////////////////////////////////////////////////////
    # Main property declarations
    # ///////////////////////////////////////////////////////////
    @property
    def statusword(self):
        """
            Return the last read value of the Statusword (0x6041) from the device.

            If the object 0x6041 is not configured in any TPDO it will fall back to the SDO
            mechanism and try to get the value.
        """
        (index, subindex) = ODJMCIHSS57.OD_STATUS_WORD
        try:
            return self.__tpdo_values[index]
        except KeyError:
            # logger.debug('The object 0x6041 is not a configured TPDO, fallback to SDO')
            return self.sdo[index].raw

    def check_statusword(self, timeout=None):
        """
            Report an up-to-date reading of the Statusword (0x6041) from the device.

            If the TPDO with the Statusword is configured as periodic, this method blocks
            until one was received.  Otherwise, it uses the SDO fallback of the ``statusword``
            property.

            :param timeout: Maximum time in seconds to wait for TPDO reception.
            :raises RuntimeError: Occurs when the given timeout expires without a TPDO.

            :return: Updated value of the ``statusword`` property.
        """
        (index, subindex) = ODJMCIHSS57.OD_STATUS_WORD
        if index in self.__tpdo_pointers:
            pdo = self.__tpdo_pointers[index].pdo_parent
            if pdo.is_periodic:
                timestamp = pdo.wait_for_reception(timeout or self.TIMEOUT_CHECK_TPDO)
                if timestamp is None:
                    raise RuntimeError('Timeout waiting for updated statusword')
            else:
                return self.sdo[index].raw
        return self.statusword

    @property
    def controlword(self):
        """
            Receive a state change command using PDO or SDO.

            :raises RuntimeError: Read access to the controlword is not intended.
        """
        raise RuntimeError('The Controlword is write-only.')

    @controlword.setter
    def controlword(self, value):
        """
            Send a state change command using PDO or SDO.
        """
        (index, subindex) = ODJMCIHSS57.OD_CONTROL_WORD
        if index in self.__rpdo_pointers:
            self.__rpdo_pointers[index].raw = value
            pdo = self.__rpdo_pointers[index].pdo_parent
            if not pdo.is_periodic:
                pdo.transmit()
        else:
            self.sdo[index].raw = value

    @property
    def state(self):
        """
            Manipulate current state of the JMC IHSS57 State Machine on the node.

            Uses the last received Statusword value for read access, and manipulates the
            :attr:`controlword` for changing states.  The states are passed as one of the
            following strings:

            - 'NOT READY TO SWITCH ON' (cannot be switched to deliberately)
            - 'SWITCH ON DISABLED'
            - 'READY TO SWITCH ON'
            - 'SWITCHED ON'
            - 'OPERATION ENABLED'
            - 'FAULT' (cannot be switched to deliberately)
            - 'FAULT REACTION ACTIVE' (cannot be switched to deliberately)
            - 'QUICK STOP ACTIVE'

            :raises RuntimeError: If the switch is not confirmed within the configured timeout.
            :raises ValueError: Trying to execute a illegal transition in the state machine.
        """
        for state, mask_val_pair in StateJMCIHSS57.SW_MASK.items():
            bitmask, bits = mask_val_pair
            if self.statusword & bitmask == bits:
                return state
        raise RuntimeError('Unknown machine status.')

    @state.setter
    def state(self, target_state):
        """
            Manipulate current state of the JMC IHSS57 State Machine on the node.
            The states are passed as one of the
            following strings:

            - 'NOT READY TO SWITCH ON' (cannot be switched to deliberately)
            - 'SWITCH ON DISABLED'
            - 'READY TO SWITCH ON'
            - 'SWITCHED ON'
            - 'OPERATION ENABLED'
            - 'FAULT' (cannot be switched to deliberately)
            - 'FAULT REACTION ACTIVE' (cannot be switched to deliberately)
            - 'QUICK STOP ACTIVE'
        """
        # Check Transitionable
        current_state = self.state
        if target_state in StateJMCIHSS57.NOT_TRANSITIONTABLE_TABLE:
            raise ValueError(
                'Target state %s cannot be entered programmatically' % target_state)
        if target_state in StateJMCIHSS57.CONDITIONAL_TRANSITIONTABLE:
            if current_state != StateJMCIHSS57.CONDITIONAL_TRANSITIONTABLE[target_state]:
                raise ValueError(
                    'Target state %s cannot be entered programmatically '
                    'when current state is not %s' % (target_state, current_state))
        # State switch
        timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
        while True:
            if self.state == target_state \
                    or (self.state, target_state) in StateJMCIHSS57.AUTOMATIC_TRANSITIONTABLE:
                break
            next_state = self._next_state(target_state)
            if next_state is not None:
                if self._change_state(next_state):
                    timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
                    continue
            if time.monotonic() > timeout:
                raise RuntimeError('Timeout when trying to change state')
            self.check_statusword()

    def _next_state(self, target_state):
        """
            Next state of the JMC IHSS57 State Machine on the node base target state and current state.

            :param target_state: Target state

            :return: Next state
        """
        from_state = self.state
        if (from_state, target_state) in StateJMCIHSS57.TRANSITIONTABLE:
            return target_state
        else:
            return StateJMCIHSS57.next_state_indirect(from_state)

    def _change_state(self, target_state):
        """
            Change current to target state of the JMC IHSS57 State Machine on the node

            :param target_state: Target state

            :return: True or Falce
        """
        try:
            self.controlword = StateJMCIHSS57.TRANSITIONTABLE[(self.state, target_state)]
        except KeyError:
            raise ValueError(
                'Illegal state transition from {f} to {t}'.format(f=self.state, t=target_state))
        timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
        while True:
            if self.state == target_state \
                    or (self.state, target_state) in StateJMCIHSS57.AUTOMATIC_TRANSITIONTABLE:
                break
            if time.monotonic() > timeout:
                return False
            self.check_statusword()
        return True

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def setup_state_machine(self, read_pdos=False):
        """
            Configure the state machine by searching for a TPDO that has the StatusWord mapped.

            :param read_pdos: Upload current PDO configuration from node.

            :raises ValueError:
                If the the node can't find a Statusword configured in any of the TPDOs.

            :return:
        """
        self.__setup_pdos(read_pdos)
        # check controlword_configured
        (index, subindex) = ODJMCIHSS57.OD_CONTROL_WORD
        if index not in self.__rpdo_pointers:  # Controlword
            logger.warning(
                "Controlword not configured in node {0}'s PDOs. Using SDOs can cause slow performance.".format(
                    self.id))
        # check statusword configured
        (index, subindex) = ODJMCIHSS57.OD_STATUS_WORD
        if index not in self.__tpdo_values:  # Statusword
            logger.warning(
                "Statusword not configured in node {0}'s PDOs. Using SDOs can cause slow performance.".format(
                    self.id))
        # check op mode configured
        (index, subindex) = ODJMCIHSS57.OD_MODES_OF_OPERATION
        if index not in self.__rpdo_pointers:  # Operation Mode
            logger.warning(
                "Operation Mode not configured in node {0}'s PDOs. "
                "Using SDOs can cause slow performance.".format(self.id))
        (index, subindex) = ODJMCIHSS57.OD_MODES_OF_OPERATION_DISPLAY
        if index not in self.__tpdo_values:  # Operation Mode Display
            logger.warning(
                "Operation Mode Display not configured in node {0}'s PDOs. "
                "Using SDOs can cause slow performance.".format(self.id))

    def reset_from_fault(self):
        """
            Reset node from fault and set it to Operation Enable state.

            :return:
        """
        if self.state == 'FAULT' or self.state == "FAULT REACTION ACTIVE":
            # Resets the Fault Reset bit (rising edge 0 -> 1)
            self.controlword = StateJMCIHSS57.CW_SWITCH_ON_DISABLED
            # FIXME! The rising edge happens with the transitions toward OPERATION
            # ENABLED below, but until then the loop will always reach the timeout!
            timeout = time.monotonic() + self.TIMEOUT_RESET_FAULT
            while self.is_faulted():
                if time.monotonic() > timeout:
                    break
                self.check_statusword()
            self.state = 'SWITCH ON DISABLED'

    def is_faulted(self):
        """
            Current state is FAULT or not

            :return: True or False
        """
        bitmask, bits = StateJMCIHSS57.SW_MASK['FAULT']
        fault = self.statusword & bitmask == bits
        if fault:
            return fault

        bitmask, bits = StateJMCIHSS57.SW_MASK['FAULT REACTION ACTIVE']
        fault = self.statusword & bitmask == bits
        if fault:
            return fault

    def __setup_pdos(self, upload=True):
        """
            Find the relevant PDO configuration to handle the state machine.

            :param upload:
                Retrieve up-to-date configuration via SDO.  If False, the node's mappings must
                already be configured in the object, matching the drive's settings.
            :raises AssertionError:
                When the node's NMT state disallows SDOs for reading the PDO configuration.

            :return:
        """
        if upload:
            assert self.nmt.state in 'PRE-OPERATIONAL', 'OPERATIONAL'
            self.pdo.read()  # TPDO and RPDO configurations
        else:
            self.pdo.subscribe()  # Get notified on reception, usually a side-effect of read()
        # Initialized TPDO Pointers
        for tpdo in self.tpdo.values():
            if tpdo.enabled:
                tpdo.add_callback(self.__on_TPDOs_update_callback)
                for obj in tpdo:
                    # logger.debug('Configured TPDO: {0}'.format(obj.index))
                    if obj.index not in self.__tpdo_values:
                        self.__tpdo_values[obj.index] = 0
                        self.__tpdo_pointers[obj.index] = obj
        # Initialized RPDO Pointers
        # If RPDOs have overlapping indecies, rpdo_pointers will point to
        # the first RPDO that has that index configured.
        for rpdo in self.rpdo.values():
            if rpdo.enabled:
                for obj in rpdo:
                    # logger.debug('Configured RPDO: {0}'.format(obj.index))
                    if obj.index not in self.__rpdo_pointers:
                        self.__rpdo_pointers[obj.index] = obj

    def __on_TPDOs_update_callback(self, mapobject):
        """
            Cache updated values from a TPDO received from this node.

            :param mapobject: The received PDO message.

            :return:
        """
        for obj in mapobject:
            # print("Index %s receive data: %s" % (obj.index, obj.raw))
            self.__tpdo_values[obj.index] = obj.raw
