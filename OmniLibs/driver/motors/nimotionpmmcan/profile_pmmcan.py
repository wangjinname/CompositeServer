# -*- coding: utf-8 -*-
#  profile_pmmcan.py
#
#  ~~~~~~~~~~~~
#
#  NiMotion PMM CAN Driver CAN-Open API base on PCAN-Open DS402
#  Inspired by the canopen BaseNode402
#
#  ~~~~~~~~~~~~
#
#  ------------------------------------------------------------------
#  Author : Nate Huang
#  Last change: 2024-11-26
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
    # 机械原点：负限位开关
    # 负限位开关为无效时，以反向高速开始回零，遇到负限位开关为有效时（沿变化），减速，
    # 反向，正向低速运行，遇到负限位开关无效时（沿变化）停止。
    # 负限位开关为有效时，直接正向低速开始回零，遇到负限位开关为无效时（沿变化）停止。
    HomingMethod_17 = 0x11
    # 机械原点：正限位开关
    # 正限位开关为无效时，以正向高速开始回零，遇到正限位开关为有效时（沿变化），减速，
    # 反向，反向低速运行，遇到正限位开关无效时（沿变化）停止。
    # 正限位开关为有效时，直接反向低速开始回零，遇到正限位开关为无效时（沿变化）停止。
    HomingMethod_18 = 0x12
    # 原点开关为无效时，以正向高速开始回零，遇到原点开关为有效时（沿变化），减速，反
    # 向，反向低速运行，遇到原点开关无效时（沿变化）停止；原点开关为有效时，直接反向
    # 低速开始回零，遇到原点开关为无效时（沿变化）停止。
    HomingMethod_19 = 0x13
    # 原点开关为无效时，直接正向低速开始回零，遇到原点开关为有效时（沿变化）停止；原
    # 点开关为有效时，以反向高速开始回零，遇到原点开关为无效时（沿变化），减速，反向，
    # 正向低速运行，遇到原点开关有效时（沿变化）停止。
    HomingMethod_20 = 0x14
    # 原点开关为无效时，以反向高速开始回零，遇到原点开关为有效时（沿变化），减速，反
    # 向，正向低速运行，遇到原点开关无效时（沿变化）停止；原点开关为有效时，直接正向
    # 低速开始回零，遇到原点开关为无效时（沿变化）停止。
    HomingMethod_21 = 0x15
    # 原点开关为无效时，直接反向低速开始回零，遇到原点开关为有效时（沿变化）停止；原
    # 点开关为有效时，以正向高速开始回零，遇到原点开关为无效时（沿变化），减速，反向，
    # 反向低速运行，遇到原点开关有效时（沿变化）停止。
    HomingMethod_22 = 0x16
    # a.原点开关为无效时，未遇到正限位开关时，以正向高速开始回零，遇到原点开关为有效时（沿
    # 变化），减速，反向，反向低速运行，遇到原点开关无效时（沿变化）停止；
    # b.原点开关为无效时，以正向高速开始回零，遇到正限位开关，反向，反向高速运行，遇到原
    # 点开关有效时（沿变化），减速，继续反向低速运行，遇到原点开关无效时（沿变化）停止；
    # c.原点开关为有效时，直接反向低速开始回零，遇到原点开关为无效时（沿变化）停止。
    HomingMethod_23 = 0x17
    # a.原点开关为无效时，未遇到正限位开关时，以正向高速开始回零，遇到原点开关为有效时（沿
    # 变化），减速，反向，反向低速运行，遇到原点开关无效时（沿变化），反向，正向低速运
    # 行，遇到原点开关有效时（沿变化）停止；
    # b.原点开关为无效时，以正向高速开始回零，遇到正限位开关，反向，反向高速运行，遇到原
    # 点开关有效时（沿变化），减速，反向低速运行，遇到原点开关无效时（沿变化），反向，
    # 正向低速运行，遇到原点开关有效时（沿变化）停止；
    # c.原点开关为有效时，直接反向低速开始回零，遇到原点开关为无效时（沿变化），反向，正
    # 向低速运行，遇到原点开关为有效时（沿变化）停止。
    HomingMethod_24 = 0x18
    # a.原点开关为无效时，未遇到正限位开关时，以正向高速开始回零，遇到原点开关为有效时（沿
    # 变化），减速，正向低速运行，遇到原点开关无效时（沿变化），反向，反向低速运行，遇
    # 到原点开关有效时（沿变化）停止；
    # b.原点开关为无效时，以正向高速开始回零，遇到正限位开关，反向，反向高速运行，遇到原
    # 点开关有效时（沿变化），减速，正向低速运行，遇到原点开关无效时（沿变化），反向，
    # 反向低速运行，遇到原点开关有效时（沿变化）停止；
    # c.原点开关为有效时，直接正向低速开始回零，遇到原点开关为无效时（沿变化），反向，反
    # 向低速运行，遇到原点开关为有效时（沿变化）停止。
    HomingMethod_25 = 0x19
    # a.原点开关为无效时，未遇到正限位开关时，以正向高速开始回零，遇到原点开关为有效时（沿
    # 变化），减速，正向低速运行，遇到原点开关无效时（沿变化）停止；
    # b.原点开关为无效时，以正向高速开始回零，遇到正限位开关，反向，反向高速运行，遇到原
    # 点开关有效时（沿变化），减速，正向低速运行，遇到原点开关无效时（沿变化）停止；
    # c.原点开关为有效时，直接正向低速开始回零，遇到原点开关为无效时（沿变化）停止。
    HomingMethod_26 = 0x1A
    # a.原点开关为无效时，未遇到负限位开关时，以反向高速开始回零，遇到原点开关为有效时（沿
    # 变化），减速，反向，正向低速运行，遇到原点开关无效时（沿变化）停止；
    # b.原点开关为无效时，以反向高速开始回零，遇到负限位开关，反向，正向高速运行，遇到原
    # 点开关有效时（沿变化），减速，继续正向低速运行，遇到原点开关无效时（沿变化）停止；
    # c.原点开关为有效时，直接正向低速开始回零，遇到原点开关为无效时（沿变化）停止。
    HomingMethod_27 = 0x1B
    # a.原点开关为无效时，未遇到负限位开关时，以反向高速开始回零，遇到原点开关为有效时（沿
    # 变化），减速，反向，正向低速运行，遇到原点开关无效时（沿变化），反向，反向低速运
    # 行，遇到原点开关有效时（沿变化）停止；
    # b.原点开关为无效时，以反向高速开始回零，遇到正限位开关，反向，正向高速运行，遇到原
    # 点开关有效时（沿变化），减速，正向低速运行，遇到原点开关无效时（沿变化），反向，
    # 反向低速运行，遇到原点开关有效时（沿变化）停止；
    # c.原点开关为有效时，直接正向低速开始回零，遇到原点开关为无效时（沿变化），反向，反
    # 向低速运行，遇到原点开关为有效时（沿变化）停止。
    HomingMethod_28 = 0x1C
    # a.原点开关为无效时，未遇到负限位开关时，以反向高速开始回零，遇到原点开关为有效时（沿
    # 变化），减速，反向低速运行，遇到原点开关无效时（沿变化），反向，正向低速运行，遇
    # 到原点开关有效时（沿变化）停止；
    # b.原点开关为无效时，以反向高速开始回零，遇到负限位开关，反向，正向高速运行，遇到原
    # 点开关有效时（沿变化），减速，反向低速运行，遇到原点开关无效时（沿变化），反向，
    # 正向低速运行，遇到原点开关有效时（沿变化）停止；
    # c.原点开关为有效时，直接反向低速开始回零，遇到原点开关为无效时（沿变化），反向，正
    # 向低速运行，遇到原点开关为有效时（沿变化）停止。
    HomingMethod_29 = 0x1D
    # a.原点开关为无效时，未遇到负限位开关时，以反向高速开始回零，遇到原点开关为有效时（沿
    # 变化），减速，反向低速运行，遇到原点开关无效时（沿变化）停止；
    # b.原点开关为无效时，以反向高速开始回零，遇到负限位开关，反向，正向高速运行，遇到原
    # 点开关有效时（沿变化），减速，反向低速运行，遇到原点开关无效时（沿变化）停止；
    # c.原点开关为有效时，直接反向低速开始回零，遇到原点开关为无效时（沿变化）停止。
    HomingMethod_30 = 0x1E
    # 堵转原点回归方式目前只支持闭环控制模式。堵转原点回归方式和前面利用开关找寻原点
    # 方式类似，所不同之处在于利用堵转检测转矩值代替了限位开关
    # 按 6099h:02h 速度正向运行
    HomingMethod_37 = 0x25
    # 堵转原点回归方式目前只支持闭环控制模式。堵转原点回归方式和前面利用开关找寻原点
    # 方式类似，所不同之处在于利用堵转检测转矩值代替了限位开关
    # 按 6099h:02h 速度反向运行
    HomingMethod_38 = 0x26


# Report by Fault Reaction(0x605E)
class OptionFaultReaction(object):
    # 当 605Eh= -1 时，停机方式和故障码中的反应码有关
    SPECIFIC_ABOUT_REACTION_CODE = -0x01
    # 自由停机，保持自由运行状态。
    SWITCH_OFF_AND_TURN_FREE = 0x00
    # 以6084h设定的减速度斜坡慢速停机
    # Braking with decelaration ramp (6084h)
    BRAKING_AND_TURN_DISABLE = 0x01
    # 以6085h设定的减速度斜坡快速停机
    # Braking with quick stop ramp (6085h)
    BRAKING_FAST_AND_TURN_DISABLE = 0x02


# Report by Quick stop(0x605A)
class OptionQuickStop(object):
    # Switch off driver without deceleration ramp;
    # drive function blocked – motor can turn freely
    SWITCH_OFF_AND_TURN_FREE = 0x00
    # Braking with slow down ramp (deceleration ramp depending on operating mode)
    # and subsequent state change to Switch on disabled
    BRAKING_SLOW_AND_TURN_DISABLE = 0x01
    # Braking with quick stop ramp (6085h)
    # and subsequent state change to Switch on disabled
    BRAKING_FAST_AND_TURN_DISABLE = 0x02
    # # Braking with slow down ramp (deceleration ramp depending on operating mode)
    # # and subsequent state change to Quick stop active;
    # # control does not switch off and the motor remains energized.
    # # You can switch back to the Operation enabled state.
    # BRAKING_SLOW_AND_ENERGIZED = 0x05
    # # Braking with quick stop ramp (6085h)
    # # and subsequent state change to Quick Stop Active;
    # # control does not switch off and the motor remains energized.
    # # You can switch back to the Operation enabled state
    # BRAKING_FAST_AND_ENERGIZED = 0x06


# Report by Halt(0x605D)
class OptionHalt(object):
    # Reserve
    SPECIFIC_ABOUT_REACTION_CODE = 0x00
    # 以6084h设定的减速度斜坡慢速停机，停机完成后保持抱机状态。
    BRAKING_SLOW_AND_ENERGIZED = 0x01
    # 以6085h设定的减速度斜坡快速停机，停机完成后保持抱机状态。
    BRAKING_FAST_AND_ENERGIZED = 0x02


# Report by Disable operation(0x605C)
class OptionDisableOperation(object):
    # Reserve
    SWITCH_OFF_AND_TURN_FREE = 0x00
    # 以6084h设定的减速度斜坡停机，停机完成后保持自由运行状态。
    BRAKING_SLOW_AND_ENERGIZED = 0x01


# Report by Shutdown(0x605B)
class OptionShutdown(object):
    # Reserve
    SWITCH_OFF_AND_TURN_FREE = 0x00
    # 以6084h设定的减速度斜坡停机，停机完成后保持自由运行状态
    BRAKING_SLOW_AND_TURN_DISABLE = 0x01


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
    AC_INVALID_BLOCK_SIZE = 0x05040002  # 无效的块大小（Invalid block size）
    AC_INVALID_SERIAL = 0x05040003  # 无效的序号（Invalid serial）
    AC_CRC_ERROR = 0x05040004  # CRC 校验失败（CRC check failed）
    AC_OUT_OF_MEMORY = 0x05040005  # 内存溢出（Out of memory）
    AC_ACCESS_ERROR = 0x06010000  # 对象不支持访问（Unsupported access to an object）
    AC_WRITE_ONLY_ERROR = 0x06010001  # 试图读只写对象（Read command to a write only object）
    AC_READ_ONLY_ERROR = 0x06010002  # 试图写只读对象（Write command to a read only object）
    # AC_SUBINDEX_CAN_NOT_BE_WRITTEN = 0x06010003  # 子索引不能写入（Subindex can not be written）
    # AC_SDO_NOT_SUPPORTED = 0x06010004  # 不支持 SDO 访问（SDO complete access not supported）
    AC_OBJECT_NOT_EXIST = 0x06020000  # 对象字典中对象不存在（Last read or write command had wrong object index or subindex）
    AC_PDO_MAPPING_ERROR = 0x06040041  # 对象不能映射到 PDO（Object is not mappable to the PDO）
    AC_PDO_LENGTH_ERROR = 0x06040042  # PDO 长度错误（PDO length error）
    AC_GENERAL_PARAM_ERROR = 0x06040043  # 一般性参数错误（General parameter error）
    AC_GENERAL_INTERNAL_ERROR = 0x06040047  # 一般性设备内部不兼容（General internal in compatibility in device）
    AC_HARDWARE_ERROR = 0x06060000  # 硬件错误导致对象访问失败（Access failed due to hardware error）
    AC_SERVICE_PARAM_ERROR = 0x06070010  # 服务参数长度不匹配（Length of service parameter do not match）
    AC_SERVICE_PARAM_TOO_LONG = 0x06070012  # 服务参数长度太长（Length of service parameter too long）
    AC_SERVICE_PARAM_TOO_SHORT = 0x06070013  # 服务参数长度太短（Length of service parameter too low）
    AC_SUBINDEX_ERROR = 0x0609011  # 子索引不存在（Last read or write command had wrong object subindex）
    AC_VALUE_RANGE_ERROR = 0x06090030  # 超出参数数值的值范围（Value range of parameter exceeded）
    AC_VALUE_PARAMETER_TOO_BIG = 0x06090031  # 写入参数数值太大（Value range of parameter too big）
    AC_VALUE_PARAMETER_TOO_SMALL = 0x06090032  # 写入参数值太小（Value range of parameter too small）
    AC_LIMIT_MISTAKE = 0x06090036  # 最大值小于最小值（Limit mistake）
    AC_GENERAL_ERROR = 0x08000000  # 一般性错误（General error）
    AC_TRANSFEROR_STORE_ERROR = 0x08000020  # 数据不能发送或保存到应用（Data can not be transferred or stored）
    # 由于本地控制导致数据不能传送或保存到应用
    AC_WRONG_DEVICE_STATE_ERROR = 0x08000021
    # 由于设备当前状态导致数据不能传送或保存到应用
    AC_WRONG_LOCAL_DEVICE_STATE_ERROR = 0x08000022
    # 对象字典动态产生错误或对象字典不存在
    AC_OBJECT_DICTIONARY_GENERNATE_ERROR = 0x08000023
    # AC_PASSWORD_ERROR = 0x0F00FFBE  # 密码错误（Password is incorrect）
    # AC_ILLEGAL_COMMAND_ERROR = 0x0F00FFBF  # 非法（不存在） 的指令代码（Command code is illegal(does not exist)）
    # AC_WRONG_NMT_STATE_ERROR = 0x0F00FFC0  # 设备处于错误的 NMT 状态（Device is in wrong NMT state）


# Report by Errorcode Register(0x603F)
class DeviceError(object):
    DE_READY_TO_SWITCH_ON = 0x0000  # 伺服准备好（Ready to switch on）
    DE_OVER_CURRENT = 0x2300  # 电机电流过流(Motor current is over current)
    # DE_OVER_POWER = 0x2310  # 限功率报警(Over power)
    DE_OVER_LOAD = 0x2311  # 电机过载(Over load)
    DE_MOTOR_BLOCKED = 0x2312  # 电机堵转(Blocked motor rotation)
    DE_OVER_VOLTAGE = 0x3210  # 电源过电压(Over voltage)
    DE_UNDER_VOLTAGE = 0x3220  # 电源欠电压(Under voltage)
    DE_OUTPUT_PHASE = 0x3285  # 输出相故障(Output phase error)
    DE_OVER_TEMPERATURE = 0x4210  # 温度过高报警(Over temperature)
    DE_UNDER_TEMPERATURE = 0x4220  # 温度过低报警(Under temperature)
    DE_DRIVER_ERROR = 0x5080  # 驱动器故障(Driver error)
    DE_FLASH_OPERATION_ERROR = 0x5540  # Flash 操作故障(Flash operation error)
    DE_FLASH_INITIALIZATION_ERROR = 0x5541  # Flash 初始化故障(Flash initialization error)
    DE_FLASH_CRC_ERROR = 0x5542  # Flash 校验错误警告(Flash CRC error)
    DE_FLASH_INVALID_PARAM_ERROR = 0x5543  # Flash 用户区无参数(Flash invalid param error)
    DE_POSITION_POWER_LOST = 0x5544  # 掉电位置存储异常(Position power lost)
    DE_DATA_POWER_LOST = 0x5545  # 掉电保存数据未存储(Data power lost)
    DE_HARDWARE_INITIALIZATION_ERROR = 0x6000  # 硬件初始化故障(Hardware initialization error)
    DE_PARAM_SETTING_ERROR = 0x6320  # 参数设置错误(Param setting error)
    DE_REGISTER_ERROR = 0x6321  # 注册故障(Register error)
    DE_ENCODER_BATTERY_LOW_VOLTAGE = 0x7301  # 编码器电池低压故障(Encoder battery low voltage error)
    DE_ENCODER_BATTERY_UNDER_VOLTAGE = 0x7302  # 编码器电池欠压报警(Encoder battery under voltage error)
    DE_ENCODER_BATTERY_COUNT = 0x7304  # 编码器多圈计数错误 (Encoder battery count error)
    DE_Z_PULSE_ERROR = 0x7305  # Z 脉冲故障(Z pulse error)
    DE_ENCODER_ERROR = 0x7306  # 编码器故障(Encoder error)
    DE_ENCODER_WARNING = 0x7307  # 编码器警告(Encoder warning)
    DE_ENCODER_INNER_WARNING = 0x7309  # 编码器内部故障(Encoder inner error)
    # DE_ENCODER_CALIBRATE_FAILED = 0x7308  # 编码器校正失败(Encoder calibrate failed)
    DE_OVER_VELOCITY = 0x7310  # 超速(Over velocity)
    DE_COMMUNICATION_ERROR = 0x7501  # 通信故障(Communication error)
    # DE_TORQUE_PROTECTION = 0x8311  # 力矩保护(Torque protection)
    DE_HOMING_TIMEOUT = 0x8610  # 原点回归超时(Homing timed out)
    DE_MOTION_CONTROL_ERROR = 0x8611  # 位置超差(Motion control error)
    DE_SOFTWARE_POSITION_LIMIT = 0x8613  # 软件限位错误(Software position limit)
    DE_HARDWARE_POSITION_LIMIT = 0x8614  # 限位开关错误(Hardware position limit)
    DE_SYNC_ERROR = 0x8700  # 同步故障(Sync error)
    DE_TRAJECTORY_CALC_ERROR = 0x8615  # 曲线规划计算错误(Trajectory calc error)
    DE_TARGET_POSITION_ERROR = 0x8616  # 目标位置溢出(Target position error)
    DE_TRAJECTORY_PARAM_TOO_SMALL = 0x8617  # 曲线规划参数过小(Trajectory param too small)
    DE_MOTOR_PARAM_ERROR = 0xFF01  # 电机参数识别故障(Motor param error)
    DE_PARAM_SAVE_ERROR = 0xFF02  # 参数保存故障(Param save error)

    FATAL_ERROR = [DE_OVER_VOLTAGE,
                   DE_DRIVER_ERROR,
                   DE_FLASH_OPERATION_ERROR,
                   DE_FLASH_INITIALIZATION_ERROR,
                   DE_FLASH_CRC_ERROR,
                   DE_FLASH_INVALID_PARAM_ERROR,
                   DE_HARDWARE_INITIALIZATION_ERROR,
                   DE_REGISTER_ERROR,
                   DE_Z_PULSE_ERROR,
                   DE_ENCODER_ERROR,
                   DE_ENCODER_WARNING,
                   DE_SYNC_ERROR,
                   DE_MOTOR_PARAM_ERROR,
                   DE_PARAM_SAVE_ERROR]


# /********************************************************************************************************************/
# /***********************************      NiMotion PMM CAN Object Dictionary      ***********************************/
# /********************************************************************************************************************/
class ODNiMotion(object):
    # Communication Profile Area
    OD_DEVICE_TYPE = (0x1000, 0x00)  # 设备类型（Device type）
    OD_ERROR_REGISTER = (0x1001, 0x00)  # 错误寄存器（Error register）
    OD_PREDEFINED_ERROR_FIELD = (0x1003, 0x00)  # 预定义错误字段（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD1 = (0x1003, 0x01)  # 预定义错误字段1（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD2 = (0x1003, 0x02)  # 预定义错误字段2（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD3 = (0x1003, 0x03)  # 预定义错误字段3（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD4 = (0x1003, 0x04)  # 预定义错误字段4（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD5 = (0x1003, 0x05)  # 预定义错误字段5（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD6 = (0x1003, 0x06)  # 预定义错误字段6（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD7 = (0x1003, 0x07)  # 预定义错误字段7（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD8 = (0x1003, 0x08)  # 预定义错误字段8（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD9 = (0x1003, 0x09)  # 预定义错误字段9（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD10 = (0x1003, 0x0A)  # 预定义错误字段10（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD11 = (0x1003, 0x0B)  # 预定义错误字段11（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD12 = (0x1003, 0x0C)  # 预定义错误字段12（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD13 = (0x1003, 0x0D)  # 预定义错误字段13（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD14 = (0x1003, 0x0E)  # 预定义错误字段14（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD15 = (0x1003, 0x0F)  # 预定义错误字段15（Pre-Defined error field）
    OD_PREDEFINED_ERROR_FIELD16 = (0x1003, 0x10)  # 预定义错误字段16（Pre-Defined error field）
    # OD_COBID_SYNC_MESSAGE = (0x1005, 0x00)  # 同步报文 COB-ID（COB-ID SYNC message）
    # OD_COMMUNICATION_CYCLE_PERIOD = (0x1006, 0x00)  # 同步循环周期（Communication cycle period）
    # OD_SYNCHRONOUS_WINDOW_LENGTH = (0x1007, 0x00)  # 同步窗口长度（Synchronous window length）
    OD_MANUFACTURE = (0x1008, 0x00)  # 制造商设备名称（Manufacturer device name）
    OD_MANUFACTURE_HARDWARE_VERSION = (0x1009, 0x00)  # 制造商硬件版本（Manufacturer hardware version）
    OD_MANUFACTURE_SOFTWARE_VERSION = (0x100A, 0x00)  # 制造商软件版本（Manufacturer software version）
    # OD_NODEID = (0x100B, 0x00)  # 节点 ID 设置（Node ID）
    # OD_GUARD_TIME = (0x100C, 0x00)  # 节点保护时间（Guard time）
    # OD_LIFE_TIME_FACTOR = (0x100D, 0x00)  # 寿命因子（Life time factor）
    OD_SAVE_PARAMETERS = (0x1010, 0x01)  # 保存当前所有参数（Save parameters）
    OD_SAVE_FACTORY_PARAMETERS = (0x1010, 0x0B)  # 保存出厂所有参数（Save factory parameters）
    OD_RESUME_PARAMETERS = (0x1011, 0x01)  # 恢复默认参数（Resume parameters）
    OD_RESUME_PARAMETERS_1000 = (0x1011, 0x02)  # 读取 1000 用户参数 （Resume 1000 parameters）
    OD_RESUME_PARAMETERS_6000 = (0x1011, 0x03)  # 读取 6000 用户参数（Resume 6000 parameters）
    OD_RESUME_FACTORY_PARAMETERS = (0x1011, 0x0B)  # 读取出厂参数（Resume factory parameters）
    # OD_COBID_EMCY = (0x1014, 0x00)  # 紧急状态对象 COB-ID（COB-ID EMCY）
    # OD_CONSUMER_HEARTBEAT_TIME_NUMBER_OF_SUBINDEXES = (0x1016, 0x00)  # 消费者心跳时间（Consumer heartbeat time）
    # OD_CONSUMER_HEARTBEAT_TIME1 = (0x1016, 0x01)  # 消费者心跳时间 1（Consumer heartbeat time 1）
    # OD_CONSUMER_HEARTBEAT_TIME2 = (0x1016, 0x02)  # 消费者心跳时间 2（Consumer heartbeat time 2）
    # OD_CONSUMER_HEARTBEAT_TIME3 = (0x1016, 0x03)  # 消费者心跳时间 3（Consumer heartbeat time 3）
    OD_PRODUCER_HEARTBEAT_TIME = (0x1017, 0x00)  # 生产者心跳时间（Producer heartbeat time）
    OD_IDENTITY_OBJECT_VENDOR_ID = (0x1018, 0x01)  # 设备对象描述（Identity object）-厂商 ID（Vendor ID）
    OD_IDENTITY_OBJECT_PRODUCT_CODE = (0x1018, 0x02)  # 设备对象描述（Identity object）-产品代码（Product code）
    OD_IDENTITY_OBJECT_REVISION = (0x1018, 0x03)  # 设备对象描述（Identity object）-修订号（Revision）
    OD_IDENTITY_OBJECT_SERIAL_NUMBER = (0x1018, 0x04)  # 设备对象描述（Identity object）-序列号（Serial number）

    # Manufacturer Specific Profile Area
    OD_MOTOR_PARAMS_ENCODER_BUS_TYPE = (0x2000, 0x06)  # 总线编码器类型
    OD_MOTOR_PARAMS_RATED_VOLTAGE = (0x2000, 0x07)  # 额定电压
    OD_MOTOR_PARAMS_RATED_POWER = (0x2000, 0x08)  # 额定功率
    OD_MOTOR_PARAMS_RATED_CURRENT = (0x2000, 0x09)  # 额定电流
    OD_MOTOR_PARAMS_MAX_CURRENT = (0x2000, 0x0A)  # 最大电流
    OD_MOTOR_PARAMS_MAX_CONTINUOUS_CURRENT = (0x2000, 0x0B)  # 最大电流持续时间
    OD_MOTOR_PARAMS_RATED_TORQUE = (0x2000, 0x0C)  # 额定转矩
    OD_MOTOR_PARAMS_MAX_TORQUE = (0x2000, 0x0D)  # 最大转矩
    OD_MOTOR_PARAMS_RATED_VELOCITY = (0x2000, 0x0E)  # 额定转速
    OD_MOTOR_PARAMS_MAX_VELOCITY = (0x2000, 0x0F)  # 最大转速
    OD_MOTOR_PARAMS_INERTIA = (0x2000, 0x10)  # 转动惯量 Jm
    OD_MOTOR_PARAMS_POLE_PAIRS = (0x2000, 0x11)  # 永磁同步电机极对数
    OD_MOTOR_PARAMS_STATOR_RESISTANCE = (0x2000, 0x12)  # 定子电阻
    OD_MOTOR_PARAMS_STATOR_INDUCTANCE_LQ = (0x2000, 0x13)  # 定子电感 Lq
    OD_MOTOR_PARAMS_STATOR_INDUCTANCE_LD = (0x2000, 0x14)  # 定子电感 Ld
    OD_MOTOR_PARAMS_TORQUE_COEFFICIENT = (0x2000, 0x16)  # 转矩系数 Kt
    OD_MOTOR_PARAMS_ENCODER_DIGITS = (0x2000, 0x19)  # 编码器绝对位数
    OD_MOTOR_PARAMS_ENCODER_POLE_PAIRS = (0x2000, 0x1A)  # 编码器极数
    OD_MOTOR_PARAMS_POSITION_ENCODER = (0x2000, 0x1C)  # 位置传感器选择
    OD_MOTOR_PARAMS_ELECTRICAL_ANGLES = (0x2000, 0x1D)  # Z 信号对应电角度
    OD_MOTOR_PARAMS_RISING_EDGE_U = (0x2000, 0x1E)  # U 相上升沿对应对角度
    OD_DRIVER_PARAMS_VOLTAGE_LEVEL = (0x2001, 0x04)  # 电压等级
    OD_DRIVER_PARAMS_RATED_CURRENT = (0x2001, 0x07)  # 额定输出电流
    OD_DRIVER_PARAMS_MAX_CURRENT = (0x2001, 0x08)  # 最大输出电流
    OD_DRIVER_PARAMS_OVER_VOLTAGE = (0x2001, 0x0E)  # 直流母线过压保护点
    OD_DRIVER_PARAMS_BLEED_VOLTAGE = (0x2001, 0x0F)  # 直流母线电压泄放点
    OD_DRIVER_PARAMS_UNDER_VOLTAGE = (0x2001, 0x10)  # 直流母线电压欠压点
    OD_DRIVER_PARAMS_OVER_CURRENT = (0x2001, 0x11)  # 驱动器过流保护点
    OD_DRIVER_PARAMS_SAMPLE_FILTER = (0x2001, 0x18)  # 电流采样滤波器参数
    OD_DRIVER_PARAMS_CUT_OFF = (0x2001, 0x1C)  # 电流环截至频率
    OD_DRIVER_PARAMS_OEPN_LOOP_CURRENT = (0x2001, 0x1D)  # 开环运行电流
    OD_BASE_CONTROL_MODE = (0x2002, 0x01)  # 控制模式选择
    OD_BASE_CONTROL_PWM = (0x2002, 0x04)  # 输出脉冲的占空比
    OD_BASE_CONTROL_BRAKE_TIME = (0x2002, 0x0A)  # 抱闸输出关闭至电机不通电延时
    OD_BASE_CONTROL_SUPPRESSION_RESISTANCE = (0x2002, 0x13)  # 内外部抑制电阻选择
    OD_BASE_CONTROL_FIRMWARE = (0x2002, 0x1C)  # 固件编码
    OD_BASE_CONTROL_IAP = (0x2002, 0x1E)  # IAP 软件版本
    OD_BASE_CONTROL_HARDWARE = (0x2002, 0x1F)  # 硬件版本
    OD_INPUT_DI1_FUNCTION = (0x2003, 0x03)  # DI1 端子功能选择
    OD_INPUT_DI1_LOGIC = (0x2003, 0x04)  # DI1 端子逻辑选择
    OD_INPUT_DI2_FUNCTION = (0x2003, 0x05)  # DI2 端子功能选择
    OD_INPUT_DI2_LOGIC = (0x2003, 0x06)  # DI2 端子逻辑选择
    OD_INPUT_DI3_FUNCTION = (0x2003, 0x07)  # DI3 端子功能选择
    OD_INPUT_DI3_LOGIC = (0x2003, 0x08)  # DI3 端子逻辑选择
    OD_INPUT_DI4_FUNCTION = (0x2003, 0x09)  # DI4 端子功能选择
    OD_INPUT_DI4_LOGIC = (0x2003, 0x0A)  # DI4 端子逻辑选择
    OD_INPUT_DI5_FUNCTION = (0x2003, 0x0B)  # DI5 端子功能选择
    OD_INPUT_DI5_LOGIC = (0x2003, 0x0C)  # DI5 端子逻辑选择
    OD_INPUT_DI6_FUNCTION = (0x2003, 0x0D)  # DI6 端子功能选择
    OD_INPUT_DI6_LOGIC = (0x2003, 0x0E)  # DI6 端子逻辑选择
    OD_INPUT_DI7_FUNCTION = (0x2003, 0x0F)  # DI7 端子功能选择
    OD_INPUT_DI7_LOGIC = (0x2003, 0x10)  # DI7 端子逻辑选择
    OD_INPUT_DI8_FUNCTION = (0x2003, 0x11)  # DI8 端子功能选择
    OD_INPUT_DI8_LOGIC = (0x2003, 0x12)  # DI8 端子逻辑选择
    OD_INPUT_DI9_FUNCTION = (0x2003, 0x13)  # DI9 端子功能选择
    OD_INPUT_DI9_LOGIC = (0x2003, 0x14)  # DI9 端子逻辑选择
    OD_INPUT_POWER_ENABLE = (0x2003, 0x15)  # 上电有效功能分配
    OD_INPUT_POWER_ENABLE1 = (0x2003, 0x16)  # 上电有效功能分配
    OD_INPUT_AI1_OFFSET = (0x2003, 0x17)  # AI1 偏置
    OD_INPUT_AI1_FILTER = (0x2003, 0x18)  # AI1 输入滤波时间常数
    OD_INPUT_AI1_DEAD_ZONE = (0x2003, 0x19)  # AI1 死区
    OD_INPUT_AI1_RATIO = (0x2003, 0x1A)  # AI1 倍率
    OD_INPUT_AI2_OFFSET = (0x2003, 0x1B)  # AI2 偏置
    OD_INPUT_AI2_FILTER = (0x2003, 0x1C)  # AI2 输入滤波时间常数
    OD_INPUT_AI2_DEAD_ZONE = (0x2003, 0x1D)  # AI2 死区
    OD_INPUT_AI2_RATIO = (0x2003, 0x1E)  # AI2 倍率
    OD_INPUT_VELOCITY_FOR_10V = (0x2003, 0x1F)  # 模拟量 10V 对应速度值
    OD_INPUT_VELOCITY_FOR_10V1 = (0x2003, 0x20)  # 模拟量 10V 对应速度值
    OD_OUTPUT_DO1_FUNCTION = (0x2004, 0x01)  # DO1 端子功能选择
    OD_OUTPUT_DO1_LOGIC = (0x2004, 0x02)  # DO1 端子逻辑选择
    OD_OUTPUT_DO2_FUNCTION = (0x2004, 0x03)  # DO2 端子功能选择
    OD_OUTPUT_DO2_LOGIC = (0x2004, 0x04)  # DO2 端子逻辑选择
    OD_OUTPUT_DO3_FUNCTION = (0x2004, 0x05)  # DO3 端子功能选择
    OD_OUTPUT_DO3_LOGIC = (0x2004, 0x06)  # DO3 端子逻辑选择
    OD_OUTPUT_DO4_FUNCTION = (0x2004, 0x07)  # DO4 端子功能选择
    OD_OUTPUT_DO4_LOGIC = (0x2004, 0x08)  # DO4 端子逻辑选择
    OD_OUTPUT_DO5_FUNCTION = (0x2004, 0x09)  # DO5 端子功能选择
    OD_OUTPUT_DO5_LOGIC = (0x2004, 0x0A)  # DO5 端子逻辑选择
    OD_POSITION_COMMAND_SOURCE = (0x2005, 0x01)  # 位置指令来源 0-脉冲，1-步进量
    OD_POSITION_STEP = (0x2005, 0x05)  # 步进量
    OD_POSITION_RECOVER_MODE = (0x2005, 0x18)  # 位置恢复方式
    OD_POSITION_HOMING_TIME_LIMIT = (0x2005, 0x1C)  # 原点回归时间限制
    OD_POSITION_BLOCK = (0x2005, 0x1D)  # 阻挡位置-最大正向转动位置
    OD_POSITION_AI1_DEADBAND_JUDGMENT_TIME_WINDOW = (0x2005, 0x2A)  # AI1 死区判断时间窗口（AI1 deadband judgment time window）
    OD_POSITION_ANALOG_10V_TO_POSITION_VALUE = (0x2005, 0x2C)  # 模拟量 10V 对位置值（Analog 10V to position value）
    OD_VELOCITY_A_SOURCE = (0x2006, 0x01)  # 主速度指令 A 来源
    OD_VELOCITY_B_SOURCE = (0x2006, 0x02)  # 辅助速度指令 B 来源
    OD_VELOCITY_SOURCE_OPTION = (0x2006, 0x03)  # 速度指令选择
    OD_VELOCITY_KEYBOARD_VALUE = (0x2006, 0x04)  # 速度指令键盘设定值
    OD_VELOCITY_VALID_VALUE = (0x2006, 0x06)  # 生效的速度设定值
    OD_VELOCITY_ACC_SLOPE_TIME = (0x2006, 0x07)  # 速度指令加速斜坡时间常数
    OD_VELOCITY_DEC_SLOPE_TIME = (0x2006, 0x08)  # 速度指令减速斜坡时间常数
    OD_VELOCITY_MAX_THRESHOLD = (0x2006, 0x09)  # 最大转速阈值
    OD_VELOCITY_POSITIVE_THRESHOLD = (0x2006, 0x0A)  # 正向速度阈值
    OD_VELOCITY_NEGATIVE_THRESHOLD = (0x2006, 0x0B)  # 反向速度阈值
    OD_VELOCITY_FEEDBACK_UNIT = (0x2006, 0x12)  # 选择 606Ch 速度反馈的单位
    OD_VELOCITY_MAX_TEMPERATURE = (0x2006, 0x21)  # 温度报警的上限阈值
    OD_TORQUE_A_SOURCE = (0x2007, 0x01)  # 主转矩指令 A 来源
    OD_TORQUE_B_SOURCE = (0x2007, 0x02)  # 辅助转矩指令 B 来源
    OD_TORQUE_SOURCE_OPTION = (0x2007, 0x03)  # 转矩指令选择
    OD_TORQUE_KEYBOARD_VALUE = (0x2007, 0x04)  # 转矩指令键盘设定值
    OD_TORQUE_VALID_VALUE = (0x2007, 0x05)  # 生效的转矩指令设定值
    OD_TORQUE_FILTER_TIME = (0x2007, 0x06)  # 转矩指令滤波时间常数
    OD_TORQUE_POSITIVE_LIMIT = (0x2007, 0x0A)  # 正内部转矩限制
    OD_TORQUE_NEGATIVE_LIMIT = (0x2007, 0x0B)  # 反内部转矩限制
    OD_TORQUE_POSITIVE_VELOCITY_LIMIT = (0x2007, 0x10)  # 转矩控制正向速度限制值
    OD_TORQUE_NEGATIVE_VELOCITY_LIMIT = (0x2007, 0x11)  # 转矩控制反向速度限制值
    OD_TORQUE_HOMING = (0x2007, 0x13)  # 堵转找寻原点时的检测转矩
    OD_TORQUE_HOMING_TIME = (0x2007, 0x15)  # 堵转找寻原点时的检测时间
    OD_GAIN_VELOCITY_LOOP = (0x2008, 0x01)  # 速度环增益
    OD_GAIN_VELOCITY_LOOP_INTEGRATION_TIME = (0x2008, 0x02)  # 速度环积分时间常数
    OD_GAIN_POSITION_LOOP = (0x2008, 0x03)  # 位置环增益
    OD_GAIN_SECOND_VELOCITY_LOOP = (0x2008, 0x04)  # 第二速度环增益
    OD_GAIN_SECOND_VELOCITY_LOOP_INTEGRATION_TIME = (0x2008, 0x05)  # 第二速度环积分时间常数
    OD_GAIN_SECOND_POSITION_LOOP = (0x2008, 0x06)  # 第二位置环增益
    OD_GAIN_SECOND_MODE_SETTING = (0x2008, 0x08)  # 第二增益模式设置
    OD_GAIN_TOGGLE_CONDITION_SELECTION = (0x2008, 0x09)  # 增益切换条件选择
    OD_GAIN_TOGGLE_DELAY_TIME = (0x2008, 0x0A)  # 增益切换延迟时间
    OD_GAIN_TOGGLE_LEVEL = (0x2008, 0x0B)  # 增益切换等级
    OD_GAIN_TOGGLE_TIME_LAG = (0x2008, 0x0C)  # 增益切换时滞
    OD_GAIN_FEEDFORWARD_FILTER_TIME = (0x2008, 0x0F)  # 速度前馈滤波时间常数
    OD_GAIN_VELOCITY_FEEDFORWARD = (0x2008, 0x10)  # 速度前馈增益
    OD_GAIN_TORQUE_FEEDFORWARD_TIME = (0x2008, 0x11)  # 转矩前馈滤波时间常数
    OD_GAIN_TORQUE_FEEDFORWARD = (0x2008, 0x12)  # 转矩前馈增益
    OD_GAIN_CUTOFF_FREQUENCY = (0x2008, 0x14)  # 速度反馈低通滤波截止频率
    OD_GAIN_LOW_FREQUENCY_MODE_SELECTION = (0x2009, 0x05)  # 低频振动抑制模式选择
    OD_GAIN_OFFLINE_INERTIA_AUTO_TUN_MODE = (0x2009, 0x06)  # OfflInertiaAutoTunMode
    OD_GAIN_NOTCH_FREQUENCY1 = (0x2009, 0x0D)  # 第 1 组陷波器频率
    OD_GAIN_NOTCH_WIDTH1 = (0x2009, 0x0E)  # 第 1 组陷波器陷波宽度
    OD_GAIN_NOTCH_DEPTH1 = (0x2009, 0x0F)  # 第 1 组陷波器深度
    OD_GAIN_NOTCH_FREQUENCY2 = (0x2009, 0x10)  # 第 2 组陷波器频率
    OD_GAIN_NOTCH_WIDTH2 = (0x2009, 0x11)  # 第 2 组陷波器陷波宽度
    OD_GAIN_NOTCH_DEPTH2 = (0x2009, 0x12)  # 第 2 组陷波器深度
    OD_GAIN_NOTCH_FREQUENCY3 = (0x2009, 0x13)  # 第 3 组陷波器频率
    OD_GAIN_NOTCH_WIDTH3 = (0x2009, 0x14)  # 第 3 组陷波器陷波宽度
    OD_GAIN_NOTCH_DEPTH3 = (0x2009, 0x15)  # 第 3 组陷波器深度
    OD_GAIN_NOTCH_FREQUENCY4 = (0x2009, 0x16)  # 第 4 组陷波器频率
    OD_GAIN_NOTCH_WIDTH4 = (0x2009, 0x17)  # 第 4 组陷波器陷波宽度
    OD_GAIN_NOTCH_DEPTH4 = (0x2009, 0x18)  # 第 4 组陷波器深度
    OD_PROTECTION_OVER_VELOCITY = (0x200A, 0x06)  # 超速故障阈值
    OD_MONITOR_DRIVER_STATE = (0x200B, 0x01)  # 电机驱动器内部状态
    OD_MONITOR_ACTURAL_VELOCITY = (0x200B, 0x02)  # 实际电机转速
    OD_MONITOR_TORQUE = (0x200B, 0x04)  # 内部转矩指令
    OD_MONITOR_DI_SIGNAL = (0x200B, 0x05)  # 输入信号(DI 信号)监视
    OD_MONITOR_DO_SIGNAL = (0x200B, 0x06)  # 输出信号(DO 信号)监视
    OD_MONITOR_PWM_FREQUENCY = (0x200B, 0x0A)  # 输入 PWM 频率
    OD_MONITOR_ENABLE_TIME = (0x200B, 0x0F)  # 总上电时间
    OD_MONITOR_AI1_SAMPLE_VOLTAGE = (0x200B, 0x10)  # AI1 采样电压值
    OD_MONITOR_AI2_SAMPLE_VOLTAGE = (0x200B, 0x11)  # AI2 采样电压值
    OD_MONITOR_A_PHASE_CURRENT = (0x200B, 0x12)  # A 相电流有效值
    OD_MONITOR_B_PHASE_CURRENT = (0x200B, 0x13)  # B 相电流有效值
    OD_MONITOR_C_PHASE_CURRENT = (0x200B, 0x14)  # C 相电流有效值
    OD_MONITOR_BUS_VOLTAGE = (0x200B, 0x15)  # 母线电压值
    OD_MONITOR_TEMPERATURE = (0x200B, 0x16)  # 模块温度值
    OD_MONITOR_ACTURAL_MOTOR_VELOCITY = (0x200B, 0x2D)  # 实际电机转速
    OD_COMMUNICATION_MODE_OPTION = (0x200C, 0x01)  # 通信方式选择
    OD_COMMUNICATION_AXIS_ID = (0x200C, 0x02)  # 驱动器轴地址
    OD_COMMUNICATION_BAUDRATE = (0x200C, 0x03)  # 串口波特率设置
    OD_ERROR_MOTOR_OVER_LOAD = (0x200E, 0x01)  # 电机过载
    OD_ERROR_MOTOR_BLOCKED = (0x200E, 0x02)  # 电机堵转
    OD_ERROR_OVER_VOLTAGE = (0x200E, 0x03)  # 电源过压
    OD_ERROR_UNDER_VOLTAGE = (0x200E, 0x04)  # 电源欠压
    OD_ERROR_OVER_TEMPERATURE = (0x200E, 0x05)  # 温度过高
    OD_ERROR_UNDER_TEMPERATURE = (0x200E, 0x06)  # 温度过低
    OD_ERROR_PARAM_SETTING = (0x200E, 0x07)  # 参数设置错误
    OD_ERROR_OVER_VELOCITY = (0x200E, 0x08)  # 电机超速
    OD_ERROR_COMMUNICATION = (0x200E, 0x09)  # 通信故障
    OD_ERROR_HOMING_TIMEOUT = (0x200E, 0x0A)  # 原点回归超时错误
    OD_ERROR_CONTROL_ERROR = (0x200E, 0x0B)  # 位置超差错误
    OD_ERROR_SOFTWARE_LIMIT = (0x200E, 0x0C)  # 软件超限故障
    OD_ERROR_HARDWARE_LIMIT = (0x200E, 0x0D)  # 超限开关故障
    OD_ERROR_PHASE = (0x200E, 0x0E)  # 输出相故障
    OD_ERROR_TRAJECTORY_CALC = (0x200E, 0x0F)  # 曲线规划计算错误
    OD_ERROR_TARGET_POSITION = (0x200E, 0x10)  # 目标位置溢出
    OD_ERROR_TRAJECTORY_PARAM_TOO_SMALL = (0x200E, 0x11)  # 曲线规划参数过小
    OD_MULTI_POSITION_MODE = (0x2011, 0x01)  # 多段位置运行方式
    OD_MULTI_POSITION_END_SEGMENT_NUMBER = (0x2011, 0x02)  # 位置指令终点段数
    OD_MULTI_POSITION_LOOP_COUNT = (0x2011, 0x04)  # 多段位置循环次数
    OD_MULTI_POSITION_TYPE = (0x2011, 0x05)  # 位置指令类型选择
    OD_MULTI_POSITION_START = (0x2011, 0x06)  # 多段位置循环起点段
    OD_MULTI_POSITION_SEGMENT1 = (0x2011, 0x07)  # 第 1 段移动位移
    OD_MULTI_POSITION_SEGMENT1_VELOCITY = (0x2011, 0x08)  # 第 1 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT1_ACCELERATION = (0x2011, 0x09)  # 第 1 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT1_WAIT_TIME = (0x2011, 0x0A)  # 第 1 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT2 = (0x2011, 0x0B)  # 第 2 段移动位移
    OD_MULTI_POSITION_SEGMENT2_VELOCITY = (0x2011, 0x0C)  # 第 2 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT2_ACCELERATION = (0x2011, 0x0D)  # 第 2 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT2_WAIT_TIME = (0x2011, 0x0E)  # 第 2 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT3 = (0x2011, 0x0F)  # 第 3 段移动位移
    OD_MULTI_POSITION_SEGMENT3_VELOCITY = (0x2011, 0x10)  # 第 3 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT3_ACCELERATION = (0x2011, 0x11)  # 第 3 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT3_WAIT_TIME = (0x2011, 0x12)  # 第 3 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT4 = (0x2011, 0x13)  # 第 4 段移动位移
    OD_MULTI_POSITION_SEGMENT4_VELOCITY = (0x2011, 0x14)  # 第 4 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT4_ACCELERATION = (0x2011, 0x15)  # 第 4 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT4_WAIT_TIME = (0x2011, 0x16)  # 第 4 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT5 = (0x2011, 0x17)  # 第 5 段移动位移
    OD_MULTI_POSITION_SEGMENT5_VELOCITY = (0x2011, 0x18)  # 第 5 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT5_ACCELERATION = (0x2011, 0x19)  # 第 5 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT5_WAIT_TIME = (0x2011, 0x1A)  # 第 5 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT6 = (0x2011, 0x1B)  # 第 6 段移动位移
    OD_MULTI_POSITION_SEGMENT6_VELOCITY = (0x2011, 0x1C)  # 第 6 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT6_ACCELERATION = (0x2011, 0x1D)  # 第 6 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT6_WAIT_TIME = (0x2011, 0x1E)  # 第 6 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT7 = (0x2011, 0x1F)  # 第 7 段移动位移
    OD_MULTI_POSITION_SEGMENT7_VELOCITY = (0x2011, 0x20)  # 第 7 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT7_ACCELERATION = (0x2011, 0x21)  # 第 7 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT7_WAIT_TIME = (0x2011, 0x22)  # 第 7 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT8 = (0x2011, 0x23)  # 第 8 段移动位移
    OD_MULTI_POSITION_SEGMENT8_VELOCITY = (0x2011, 0x24)  # 第 8 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT8_ACCELERATION = (0x2011, 0x25)  # 第 8 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT8_WAIT_TIME = (0x2011, 0x26)  # 第 8 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT9 = (0x2011, 0x27)  # 第 9 段移动位移
    OD_MULTI_POSITION_SEGMENT9_VELOCITY = (0x2011, 0x28)  # 第 9 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT9_ACCELERATION = (0x2011, 0x29)  # 第 9 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT9_WAIT_TIME = (0x2011, 0x2A)  # 第 9 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT10 = (0x2011, 0x2B)  # 第 10 段移动位移
    OD_MULTI_POSITION_SEGMENT10_VELOCITY = (0x2011, 0x2C)  # 第 10 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT10_ACCELERATION = (0x2011, 0x2D)  # 第 10 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT10_WAIT_TIME = (0x2011, 0x2E)  # 第 10 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT11 = (0x2011, 0x2F)  # 第 11 段移动位移
    OD_MULTI_POSITION_SEGMENT11_VELOCITY = (0x2011, 0x30)  # 第 11 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT11_ACCELERATION = (0x2011, 0x31)  # 第 11 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT11_WAIT_TIME = (0x2011, 0x32)  # 第 11 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT12 = (0x2011, 0x33)  # 第 12 段移动位移
    OD_MULTI_POSITION_SEGMENT12_VELOCITY = (0x2011, 0x34)  # 第 12 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT12_ACCELERATION = (0x2011, 0x35)  # 第 12 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT12_WAIT_TIME = (0x2011, 0x36)  # 第 12 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT13 = (0x2011, 0x37)  # 第 13 段移动位移
    OD_MULTI_POSITION_SEGMENT13_VELOCITY = (0x2011, 0x38)  # 第 13 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT13_ACCELERATION = (0x2011, 0x39)  # 第 13 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT13_WAIT_TIME = (0x2011, 0x3A)  # 第 13 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT14 = (0x2011, 0x3B)  # 第 14 段移动位移
    OD_MULTI_POSITION_SEGMENT14_VELOCITY = (0x2011, 0x3C)  # 第 14 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT14_ACCELERATION = (0x2011, 0x3D)  # 第 14 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT14_WAIT_TIME = (0x2011, 0x3E)  # 第 14 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT15 = (0x2011, 0x3F)  # 第 15 段移动位移
    OD_MULTI_POSITION_SEGMENT15_VELOCITY = (0x2011, 0x40)  # 第 15 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT15_ACCELERATION = (0x2011, 0x41)  # 第 15 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT15_WAIT_TIME = (0x2011, 0x42)  # 第 15 段位移完成后等待时间
    OD_MULTI_POSITION_SEGMENT16 = (0x2011, 0x43)  # 第 16 段移动位移
    OD_MULTI_POSITION_SEGMENT16_VELOCITY = (0x2011, 0x44)  # 第 16 段位移最大运行速度
    OD_MULTI_POSITION_SEGMENT16_ACCELERATION = (0x2011, 0x45)  # 第 16 段位移加减速时间
    OD_MULTI_POSITION_SEGMENT16_WAIT_TIME = (0x2011, 0x46)  # 第 16 段位移完成后等待时间
    OD_MULTI_VELOCITY_MODE = (0x2012, 0x01)  # 多段速度指令运行方式
    OD_MULTI_VELOCITY_END_SEGMENT_NUMBER = (0x2012, 0x02)  # 速度指令终点段数选择
    OD_MULTI_VELOCITY_LOOP_COUNT = (0x2012, 0x03)  # 多段速度循环次数
    OD_MULTI_VELOCITY_SEGMENT1 = (0x2012, 0x0C)  # 第 1 段速度指令
    OD_MULTI_VELOCITY_SEGMENT1_TIME = (0x2012, 0x0D)  # 第 1 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT1_ACCELERATION = (0x2012, 0x0E)  # 第 1 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT2 = (0x2012, 0x0F)  # 第 2 段速度指令
    OD_MULTI_VELOCITY_SEGMENT2_TIME = (0x2012, 0x10)  # 第 2 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT2_ACCELERATION = (0x2012, 0x11)  # 第 2 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT3 = (0x2012, 0x12)  # 第 3 段速度指令
    OD_MULTI_VELOCITY_SEGMENT3_TIME = (0x2012, 0x13)  # 第 3 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT3_ACCELERATION = (0x2012, 0x14)  # 第 3 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT4 = (0x2012, 0x15)  # 第 4 段速度指令
    OD_MULTI_VELOCITY_SEGMENT4_TIME = (0x2012, 0x16)  # 第 4 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT4_ACCELERATION = (0x2012, 0x17)  # 第 4 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT5 = (0x2012, 0x18)  # 第 5 段速度指令
    OD_MULTI_VELOCITY_SEGMENT5_TIME = (0x2012, 0x19)  # 第 5 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT5_ACCELERATION = (0x2012, 0x1A)  # 第 5 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT6 = (0x2012, 0x1B)  # 第 6 段速度指令
    OD_MULTI_VELOCITY_SEGMENT6_TIME = (0x2012, 0x1C)  # 第 6 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT6_ACCELERATION = (0x2012, 0x1D)  # 第 6 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT7 = (0x2012, 0x1E)  # 第 7 段速度指令
    OD_MULTI_VELOCITY_SEGMENT7_TIME = (0x2012, 0x1F)  # 第 7 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT7_ACCELERATION = (0x2012, 0x20)  # 第 7 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT8 = (0x2012, 0x21)  # 第 8 段速度指令
    OD_MULTI_VELOCITY_SEGMENT8_TIME = (0x2012, 0x22)  # 第 8 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT8_ACCELERATION = (0x2012, 0x23)  # 第 8 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT9 = (0x2012, 0x24)  # 第 9 段速度指令
    OD_MULTI_VELOCITY_SEGMENT9_TIME = (0x2012, 0x25)  # 第 9 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT9_ACCELERATION = (0x2012, 0x26)  # 第 9 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT10 = (0x2012, 0x27)  # 第 10 段速度指令
    OD_MULTI_VELOCITY_SEGMENT10_TIME = (0x2012, 0x28)  # 第 10 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT10_ACCELERATION = (0x2012, 0x29)  # 第 10 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT11 = (0x2012, 0x2A)  # 第 11 段速度指令
    OD_MULTI_VELOCITY_SEGMENT11_TIME = (0x2012, 0x2B)  # 第 11 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT11_ACCELERATION = (0x2012, 0x2C)  # 第 11 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT12 = (0x2012, 0x2D)  # 第 12 段速度指令
    OD_MULTI_VELOCITY_SEGMENT12_TIME = (0x2012, 0x2E)  # 第 12 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT12_ACCELERATION = (0x2012, 0x2F)  # 第 12 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT13 = (0x2012, 0x30)  # 第 13 段速度指令
    OD_MULTI_VELOCITY_SEGMENT13_TIME = (0x2012, 0x31)  # 第 13 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT13_ACCELERATION = (0x2012, 0x32)  # 第 13 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT14 = (0x2012, 0x33)  # 第 14 段速度指令
    OD_MULTI_VELOCITY_SEGMENT14_TIME = (0x2012, 0x34)  # 第 14 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT14_ACCELERATION = (0x2012, 0x35)  # 第 14 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT15 = (0x2012, 0x36)  # 第 15 段速度指令
    OD_MULTI_VELOCITY_SEGMENT15_TIME = (0x2012, 0x37)  # 第 15 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT15_ACCELERATION = (0x2012, 0x38)  # 第 15 段加减速时间
    OD_MULTI_VELOCITY_SEGMENT16 = (0x2012, 0x39)  # 第 16 段速度指令
    OD_MULTI_VELOCITY_SEGMENT16_TIME = (0x2012, 0x3A)  # 第 16 段指令运行时间
    OD_MULTI_VELOCITY_SEGMENT16_ACCELERATION = (0x2012, 0x3B)  # 第 16 段加减速时间
    OD_SIMULATOR_IO_VDI1_FUNCTION_OPTION = (0x2017, 0x01)  # VDI1 端子功能选择
    OD_SIMULATOR_IO_VDI1_LOGIC_OPTION = (0x2017, 0x02)  # VDI1 端子逻辑选择
    OD_SIMULATOR_IO_VDI2_FUNCTION_OPTION = (0x2017, 0x03)  # VDI2 端子功能选择
    OD_SIMULATOR_IO_VDI2_LOGIC_OPTION = (0x2017, 0x04)  # VDI2 端子逻辑选择
    OD_SIMULATOR_IO_VDI3_FUNCTION_OPTION = (0x2017, 0x05)  # VDI3 端子功能选择
    OD_SIMULATOR_IO_VDI3_LOGIC_OPTION = (0x2017, 0x06)  # VDI3 端子逻辑选择
    OD_SIMULATOR_IO_VDI4_FUNCTION_OPTION = (0x2017, 0x07)  # VDI4 端子功能选择
    OD_SIMULATOR_IO_VDI4_LOGIC_OPTION = (0x2017, 0x08)  # VDI4 端子逻辑选择
    OD_SIMULATOR_IO_VDI5_FUNCTION_OPTION = (0x2017, 0x09)  # VDI5 端子功能选择
    OD_SIMULATOR_IO_VDI5_LOGIC_OPTION = (0x2017, 0x0A)  # VDI5 端子逻辑选择
    OD_SIMULATOR_IO_VDI6_FUNCTION_OPTION = (0x2017, 0x0B)  # VDI6 端子功能选择
    OD_SIMULATOR_IO_VDI6_LOGIC_OPTION = (0x2017, 0x0C)  # VDI6 端子逻辑选择
    OD_SIMULATOR_IO_VDI7_FUNCTION_OPTION = (0x2017, 0x0D)  # VDI7 端子功能选择
    OD_SIMULATOR_IO_VDI7_LOGIC_OPTION = (0x2017, 0x0E)  # VDI7 端子逻辑选择
    OD_SIMULATOR_IO_VDI8_FUNCTION_OPTION = (0x2017, 0x0F)  # VDI8 端子功能选择
    OD_SIMULATOR_IO_VDI8_LOGIC_OPTION = (0x2017, 0x10)  # VDI8 端子逻辑选择
    OD_SIMULATOR_IO_VDI9_FUNCTION_OPTION = (0x2017, 0x11)  # VDI9 端子功能选择
    OD_SIMULATOR_IO_VDI9_LOGIC_OPTION = (0x2017, 0x12)  # VDI9 端子逻辑选择
    OD_SIMULATOR_IO_VDI10_FUNCTION_OPTION = (0x2017, 0x13)  # VDI10 端子功能选择
    OD_SIMULATOR_IO_VDI10_LOGIC_OPTION = (0x2017, 0x14)  # VDI10 端子逻辑选择
    OD_SIMULATOR_IO_VDI11_FUNCTION_OPTION = (0x2017, 0x15)  # VDI11 端子功能选择
    OD_SIMULATOR_IO_VDI11_LOGIC_OPTION = (0x2017, 0x16)  # VDI11 端子逻辑选择
    OD_SIMULATOR_IO_VDI12_FUNCTION_OPTION = (0x2017, 0x17)  # VDI12 端子功能选择
    OD_SIMULATOR_IO_VDI12_LOGIC_OPTION = (0x2017, 0x18)  # VDI12 端子逻辑选择
    OD_SIMULATOR_IO_VDI13_FUNCTION_OPTION = (0x2017, 0x19)  # VDI13 端子功能选择
    OD_SIMULATOR_IO_VDI13_LOGIC_OPTION = (0x2017, 0x1A)  # VDI13 端子逻辑选择
    OD_SIMULATOR_IO_VDI14_FUNCTION_OPTION = (0x2017, 0x1B)  # VDI14 端子功能选择
    OD_SIMULATOR_IO_VDI14_LOGIC_OPTION = (0x2017, 0x1C)  # VDI14 端子逻辑选择
    OD_SIMULATOR_IO_VDI15_FUNCTION_OPTION = (0x2017, 0x1D)  # VDI15 端子功能选择
    OD_SIMULATOR_IO_VDI15_LOGIC_OPTION = (0x2017, 0x1E)  # VDI15 端子逻辑选择
    OD_SIMULATOR_IO_VDI16_FUNCTION_OPTION = (0x2017, 0x1F)  # VDI16 端子功能选择
    OD_SIMULATOR_IO_VDI16_LOGIC_OPTION = (0x2017, 0x20)  # VDI16 端子逻辑选择
    OD_VDI = (0x2031, 0x01)  # 通信给定 VDI 虚拟电平
    OD_DO = (0x2031, 0x02)  # 通信给定 DO 输出状态

    # Standardised Device Profile Area
    OD_ERROR_CODE = (0x603F, 0x00)  # 错误代码（Error code）
    OD_CONTROL_WORD = (0x6040, 0x00)  # 控制字（Control word）
    OD_STATUS_WORD = (0x6041, 0x00)  # 状态字（Status word）
    OD_VM_TARGET_VELOCITY = (0x6042, 0x00)  # VM 模式的目标速度（Target velocity for VM mode）
    OD_VM_VALID_TARGET_VELOCITY = (0x6043, 0x00)  # VM 模式生效的目标速度（Invalid target velocity for VM mode）
    OD_VM_ACTUAL_VELOCITY = (0x6044, 0x00)  # VM 模式下实际速度（Actual velocity for VM mode）
    OD_VM_MIN_VELOCITY = (0x6046, 0x01)  # VM 模式的速度最小值（Min velocity for VM mode）
    OD_VM_MAX_VELOCITY = (0x6046, 0x02)  # VM 模式的速度最大值（Max velocity for VM mode）
    OD_VM_ACCELERATION_DELRA_SPEED = (0x6048, 0x01)  # VM 模式的加速度 delta speed（Acceleration delta speed for VM mode）
    OD_VM_ACCELERATION_DELRA_TIME = (0x6048, 0x02)  # VM 模式的加速度 delta time（Acceleration delta time for VM mode）
    OD_VM_DECELERATION_DELRA_SPEED = (0x6049, 0x01)  # VM 模式的减速度 delta speed（Deceleration delta speed for VM mode）
    OD_VM_DECELERATION_DELRA_TIME = (0x6049, 0x02)  # VM 模式的减速度 delta time（Deceleration delta time for VM mode）
    # VM 模式的急停速度 delta speed（Emergency deceleration delta speed for VM mode）
    OD_VM_EMERGENCY_DECELERATION_DELRA_SPEED = (0x6049, 0x01)
    # VM 模式的急停速度 delta time（Emergency deceleration delta time for VM mode）
    OD_VM_EMERGENCY_DECELERATION_DELRA_TIME = (0x6049, 0x02)
    # VM 模式的缩放系数（Scale ratio for VM mode）
    # 子索引 1 包含用于计算速度的分子(乘数)，子索引 2 包含分母(除数)。
    # 速度单位：rpm*子索引 1 /子索引 2 ，比如子索引 1 设置 2，子索引 2 设置 1，则速度单位：2rpm。
    # 如果子索引 1 和 2 任意一个为 0，速度单位为 rpm。
    OD_VM_SCALE_INDEX1 = (0x604C, 0x01)
    OD_VM_SCALE_INDEX2 = (0x604C, 0x02)
    OD_QUICK_STOP_OPTION_CODE = (0x605A, 0x00)  # 快速停机方式选择（Quick stop option code）
    OD_SHUTDOWN_OPTION_CODE = (0x605B, 0x00)  # 关机代码（Shutdown option code）
    OD_DISABLE_OPERATION_OPTION_CODE = (0x605C, 0x00)  # 禁用操作选项代码（Disable operation option code）
    OD_HALT_OPTION_CODE = (0x605D, 0x00)  # 停止选项代码（Halt option code）
    OD_FAULT_REACTION_OPTION_CODE = (0x605E, 0x00)  # 故障反应选项代码（Fault reaction option code）
    OD_MODES_OF_OPERATION = (0x6060, 0x00)  # 运行模式（Modes of operation）
    OD_MODES_OF_OPERATION_DISPLAY = (0x6061, 0x00)  # 运行模式显示（Modes of operation display）
    OD_POSITION_DEMAND_VALUE = (0x6062, 0x00)  # 用户位置指令（Position demand value）
    OD_ACTUAL_POSITION_INTERNAL_UNITS = (0x6063, 0x00)  # 实际位置（内部单位）（Actual position internal units）
    # 位置反馈 6064h× 齿轮比 (6091h) = 位置反馈 6063h
    OD_ACTUAL_POSITION_VALUE = (0x6064, 0x00)  # 实际位置（Actual position value）
    OD_POSITION_FOLLOWING_ERROR_WINDOW = (0x6065, 0x00)  # 位置跟随误差窗口（Position following error window）
    OD_POSITION_FOLLOWING_ERROR_TIMEOUT = (0x6066, 0x00)  # 位置跟随误差超时（Position following error timeout）
    OD_POSITION_WINDOW = (0x6067, 0x00)  # 位置窗口（Position window）
    OD_POSITION_WINDOW_TIME = (0x6068, 0x00)  # 位置窗口时间（Position window time）
    OD_VELOCITY_SENSOR_ACTUAL_VALUE = (0x6069, 0x00)  # 速度传感器实际值（Velocity sensor actual value）
    OD_VELOCITY_DEMAND_VALUE = (0x606B, 0x00)  # 速度指令值（Velocity demand value）
    OD_ACTUAL_VELOCITY = (0x606C, 0x00)  # 速度实际值（Actual velocity）
    OD_VELOCITY_WINDOW = (0x606D, 0x00)  # 速度窗口（Velocity window）
    OD_VELOCITY_WINDOW_TIME = (0x606E, 0x00)  # 速度窗口时间（Velocity window time）
    OD_VELOCITY_THRESHOLD = (0x606F, 0x00)  # 速度阈值（Velocity threshold）
    OD_VELOCITY_THRESHOLD_TIME = (0x6070, 0x00)  # 速度阈值时间（Velocity threshold time）
    OD_TARGET_TORQUE = (0x6071, 0x00)  # 目标扭矩（Target torque）
    OD_MAX_TORQUE = (0x6072, 0x00)  # 最大扭矩（Max torque）
    OD_MAX_CURRENT = (0x6073, 0x00)  # 最大电流（Max current）
    OD_TORQUE_DEMAND_VALUE = (0x6074, 0x00)  # 扭矩需求值（Torque demand value）
    OD_MOTOR_RATED_CURRENT = (0x6075, 0x00)  # 电机额定电流（Motor rated current）
    OD_MOTOR_RATED_TORQUE = (0x6076, 0x00)  # 电机额定扭矩（Motor rated torque）
    OD_TORQUE_ACTUAL_VALUE = (0x6077, 0x00)  # 实际扭矩（Torque actual value）
    OD_MOTOR_ACTUAL_CURRENT = (0x6078, 0x00)  # 电机实际电流（Motor actual current）
    # OD_DC_LINK_CIRCUIT_VOLTAGE = (0x6079, 0x00)  # 直流链路电压（DC link circuit voltage）
    OD_TARGET_POSITION = (0x607A, 0x00)  # 目标位置（Target position）
    # # 位置范围限制（Position range limit）-最小位置范围限制（Min position range limit）
    # OD_POSITION_RANGE_LIMIT_MIN = (0x607B, 0x01)
    # # 位置范围限制（Position range limit）-最大位置范围限制（Max position range limit）
    # OD_POSITION_RANGE_LIMIT_MAX = (0x607B, 0x02)
    OD_HOME_OFFSET = (0x607C, 0x00)  # 原点补偿值（Home offset）
    # 软件位置限制（Software position limit）-最小软件位置限制（Min software position limit）
    OD_SOFTWARE_POSITION_LIMIT_MIN = (0x607D, 0x01)
    # 软件位置限制（Software position limit）-最大软件位置限制（Max software position limit）
    OD_SOFTWARE_POSITION_LIMIT_MAX = (0x607D, 0x02)
    OD_POLARITY = (0x607E, 0x00)  # 极性（速度和位置） Polarity (velocity & position)
    OD_MAX_PROFILE_VELOCITY = (0x607F, 0x00)  # 最大轮廓速度（Max profile velocity）
    OD_MAX_MOTOR_SPEED = (0x6080, 0x00)  # 最大电机速度（Max motor speed）
    OD_PROFILE_VELOCITY = (0x6081, 0x00)  # 轮廓速度（Profile velocity）
    OD_END_VELOCITY = (0x6082, 0x00)  # 结束速度（End velocity）
    OD_PROFILE_ACCELERATION = (0x6083, 0x00)  # 轮廓加速度（Profile acceleration）
    OD_PROFILE_DECELERATION = (0x6084, 0x00)  # 轮廓减速度（Profile deceleration）
    OD_QUICK_STOP_DECELERATION = (0x6085, 0x00)  # 急停减速度（Quick stop deceleration）
    OD_MOTION_PROFILE_TYPE = (0x6086, 0x00)  # 运动轮廓类型 0~线性，3~S 曲线（Motion profile type）
    OD_TORQUE_SLOPE = (0x6087, 0x00)  # 扭矩斜坡（Torque slope）
    OD_TORQUE_SLOPE_TYPE = (0x6088, 0x00)  # 转矩斜坡类型 0~斜坡，2~无斜坡（Torque slope type）
    OD_ENCODER_INCREMENTS = (0x608F, 0x01)  # 编码器增量（Encoder increments）
    OD_MOTOR_COUNTS = (0x608F, 0x02)  # 电机转数（Motor counts）
    OD_RATIO1 = (0x6091, 0x01)  # 传动比1（Ratio1）
    OD_RATIO2 = (0x6091, 0x02)  # 传动比2（Ratio2）
    # OD_POSITION_FACTOR = (0x6093, 0x00)  # 位置因子（Position factor）
    # OD_VELOCITY_ENCODER_FACTOR = (0x6094, 0x00)  # 速度编码器系数（Velocity encoder factor）
    # OD_VELOCITY_FACTOR1 = (0x6095, 0x00)  # 速度系数 1（Velocity factor 1）
    # OD_ACCELERATION_FACTOR = (0x6097, 0x00)  # 加速度因子（Acceleration factor）
    OD_HOMING_METHOD = (0x6098, 0x00)  # 回零方式（Homing method）
    OD_HOMING_HIGH_VELOCITY = (0x6099, 0x01)  # 回零速度高速（Homing high velocity）
    OD_HOMING_LOW_VELOCITY = (0x6099, 0x02)  # 回零速度低速（Homing low velocity）
    OD_HOMING_ACCELERATION = (0x609A, 0x00)  # 回零加速度（Homing acceleration）
    OD_PROFILE_JERK_ACCELERATION_COUNT = (0x60A3, 0x00)  # 轮廓加加速度使用数目（Count for profile jerk acceleration）
    OD_PROFILE_JERK_ACCELERATION = (0x60A4, 0x01)  # 轮廓加加速度使用数目（Count for profile jerk acceleration）
    OD_PROFILE_JERK_DECELERATION = (0x60A4, 0x02)  # 轮廓减加速度使用数目（Count for profile jerk deceleration）
    OD_POSITION_OFFSET = (0x60B0, 0x00)  # 位置偏移值（Position offset）
    OD_VELOCITY_OFFSET = (0x60B1, 0x00)  # 速度偏移值（Velocity offset）
    OD_TORQUE_OFFSET = (0x60B2, 0x00)  # 扭矩偏移值（Torque offset）
    # OD_INTERPOLATED_POSITION_MODE = (0x60C0, 0x00)  # 插补子模式（interpolated position mode）
    OD_INTERPOLATED_DATA_RECORD = (0x60C1, 0x00)  # 插补数据记录（interpolated data record）
    OD_INTERPOLATED_TIME_PERIOD = (0X60C2, 0x00)  # 插补周期（interpolated time period）
    OD_MAX_ACCELERATION = (0x60C5, 0x00)  # 最大加速度（Max acceleration）
    OD_MAX_DECELERATION = (0x60C6, 0x00)  # 最大减速度（Max deceleration）
    # OD_POSITIVE_TORQUE_LIMIT_VALUE = (0x60E0, 0x00)  # 正扭矩限制（Positive torque limit value）
    # OD_NEGATIVE_TORQUE_LIMIT_VALUE = (0x60E1, 0x00)  # 正扭矩限制（Negative torque limit value）
    OD_POSITION_OPTION_CODE = (0x60F2, 0x00)  # 位置选项代码（Position option code）
    OD_FOLLOWING_ERROR_ACTUAL_VALUE = (0x60F4, 0x00)  # 跟随误差实际值（Following error actual value）
    OD_REGULATOR_OUTPUT = (0x60FA, 0x00)  # 调节器输出（Regulator output）
    OD_MOTOR_POSITION_DEMAND_VALUE = (0x60FC, 0x00)  # 电机位置指令（Position demand value）
    # OD_DIGITAL_INPUTS = (0x60FD, 0x00)  # 数字输入（Digital inputs）
    # OD_DIGITAL_OUTPUTS = (0x60FE, 0x00)  # 数字输出（Digital outputs）
    OD_TARGET_VELOCITY = (0x60FF, 0x00)  # 目标速度（Target velocity）
    OD_SUPPORTED_DRIVE_MODES = (0x6502, 0x00)  # 支持伺服运行模式（Supported drive modes）


# /********************************************************************************************************************/
# /*****************************************      NiMotion PMM CAN State      *****************************************/
# /********************************************************************************************************************/
class StateNiMotion(object):
    # NiMotion PMM CAN Driver Controlword (0x6040) commands
    # Bit 0     | Switch on               | 1-valid, 0-invalid
    # Bit 1     | Enable voltage          | 1-valid, 0-invalid
    # Bit 2     | Quick stop              | 1-valid, 0-invalid
    # Bit 3     | Enable operation        | 1-valid, 0-invalid
    # Bit 4~6   | Operation mode specific | Related to each servo operation mode
    # Bit 7     | Fault reset             | Valid rising edge
    # Bit 8     | Halt                    | No defined
    # Bit 9     | Operation mode specific | Related to each servo operation mode
    # Bit 10    | No define               | No defined
    # Bit 11~15 | Operation mode specific | Related to each servo operation mode

    # Servo operation mode
    # Operation mode | Bit4          | Bit5                   | Bit6              | Bit8      | Bit9     | Bit11~Bit15
    # PP             | new set-point | change set immediately | absolute/relative | halt      | reserved | reserved
    # PV             | reserverd     | reserverd              | reserverd         | halt      | reserved | reserved
    # PT             | reserverd     | reserverd              | reserverd         | halt      | reserved | reserved
    # HM             | start homing  | reserverd              | reserverd         | halt      | reserved | reserved
    # IP             | new set-point | reserverd              | reserverd         | halt      | reserved | reserved
    # CSP            | reserverd     | reserverd              | reserverd         | reserverd | reserved | reserved
    # CSV            | reserverd     | reserverd              | reserverd         | reserverd | reserved | reserved
    # CST            | reserverd     | reserverd              | reserverd         | reserverd | reserved | reserved

    CW_OPERATION_ENABLED = 0x000F  # Valid Bit0~3
    CW_SHUTDOWN = 0x0006  # Valid Bit1 and Bit2
    CW_SWITCH_ON = 0x0007  # Valid Bit0~2
    CW_QUICK_STOP = 0x0002  # Valid Bit1
    CW_DISABLE_VOLTAGE = 0x0000  # Invalid all
    CW_SWITCH_ON_DISABLED = 0x0080  # Valid Bit7
    CW_HALT = 0x0100                     # Valid Bit8

    # NiMotion PMM CAN Specific
    # Profile Position Mode
    CW_PP_NEW_SET_POINT = 0x0010  # New set-point in PP operation mode
    CW_PP_CHANGE_SET_IMMEDIATELY = 0x0020  # Change set immediately in PP operation mode
    CW_PP_RELATIVE = 0x0040  # Relative mode in PP operation mode, default Absolute mode, Relative mode not support
    # Homing Mode
    CW_HOMING_START = 0x0010  # Motion is stopped, driver decelerates
    # Interpolated Position Mode
    CW_IP_NEW_SET_POINT = 0x0010  # New set-point in IP operation mode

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

    # NiMotion PMM CAN Driver Statusword (0x6041) information (Bit7~15 reserverd)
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
    # Bit 9: 如果设置了 Bit 9, 设备执行现场总线命令. 如果 Bit 9 被重置, 则设备将通过不同的接口进行控制.
    # 在这种情况下, 仍然可以通过现场总线读取或写入参数.
    # Bit 10: 到达目标:
    # 1) 当状态字 Bit 10 置为 1 时, 表示电机到达预设值.
    # 2) 在运行模式修改时, Bit 10 置为 1.
    # Bit 12: Bit 12 用于监控当前运行模式.
    # Bit 13: Bit 13 仅当需要再进一步处理之前的错误时, 才变为 1.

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

        # NiMotion PMM CAN Specific
        'WARNING': (0x0080, 0x0080),  # Check error from 0x603F
        'MOTION COMPLETED': (0x0400, 0x0400),

        # Profile Position Mode, Profile Velocity Mode and Profile Velocity Mode
        # In Profile Position Mode
        # Max motor speed 0x6080 limits velocity demand value 0x606B and Profile velocity 0x6081
        # Software position limit 0x607D limits position demand value 0x6062.
        #
        # In Profile Velocity Mode
        # Max motor speed 0x6080 limits target velocity 0x60FF and velocity offset 0x60B1
        #
        # In Profile Torque Mode
        # Max torque 0x6072 limits torque demand 0x6074, target torque 0x6071 and torque offset 0x60B2
        'INTERNAL LIMIT ACTIVE': (0x0800, 0x0800),

        # Profile Position Mode
        # New target position accepted
        'TARGET VALUE ACKNOWLEDGE': (0x1000, 0x1000),

        # Profile Velocity Mode
        # New target velocity accepted
        'TARGET VELOCITY IGNORED': (0x1000, 0x1000),
    }

    # Transition path to reach and state without a direct transition
    NEXTSTATE2ANY = {
        ('SWITCH ON DISABLED',): 'READY TO SWITCH ON',
        ('READY TO SWITCH ON',): 'SWITCHED ON',
        ('SWITCHED ON',): 'OPERATION ENABLED',
    }

    # Not trasitionable table from The NiMotion PMM CAN Device State Machine
    NOT_TRANSITIONTABLE_TABLE = ['START', 'NOT READY TO SWITCH ON',
                                 'FAULT REACTION ACTIVE', 'FAULT']

    # Conditional tansition table from The NiMotion PMM CAN Device State Machine
    CONDITIONAL_TRANSITIONTABLE = {'QUICK STOP ACTIVE': 'OPERATION ENABLED'}

    # Automatic tansition table from the NiMotion PMM CAN Device State Machine
    AUTOMATIC_TRANSITIONTABLE = [('NOT READY TO SWITCH ON', 'START'),
                                 ('SWITCH ON DISABLED', 'NOT READY TO SWITCH ON'),
                                 ('FAULT', 'QUICK STOP ACTIVE'),
                                 ('SWITCH ON DISABLED', 'QUICK STOP ACTIVE')]

    # Tansition table from the NiMotion PMM CAN Device State Machine
    TRANSITIONTABLE = {
        # disable_voltage ---------------------------------------------------------------------
        ('READY TO SWITCH ON', 'SWITCH ON DISABLED'): CW_DISABLE_VOLTAGE,  # transition 7
        ('OPERATION ENABLED', 'SWITCH ON DISABLED'): CW_DISABLE_VOLTAGE,  # transition 9
        ('SWITCHED ON', 'SWITCH ON DISABLED'): CW_DISABLE_VOLTAGE,  # transition 10
        # automatic ---------------------------------------------------------------------------
        ('START', 'NOT READY TO SWITCH ON'): None,  # transition 0
        ('NOT READY TO SWITCH ON', 'SWITCH ON DISABLED'): None,  # transition 1
        ('QUICK STOP ACTIVE', 'SWITCH ON DISABLED'): None,  # transition 12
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
        # ('QUICK STOP ACTIVE', 'OPERATION ENABLED'):       CW_OPERATION_ENABLED,  # transition 16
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
        for cond, next_state in StateNiMotion.NEXTSTATE2ANY.items():
            if target in cond:
                return next_state


# /********************************************************************************************************************/
# /*********************************************      Operation Mode      *********************************************/
# /********************************************************************************************************************/
class OperationMode(object):
    NO_MODE = 0  # 无运动模式
    PROFILED_POSITION = 1  # 轮廓位置模式
    # VELOCITY = 2  # Not supported
    PROFILED_VELOCITY = 3  # 轮廓速度模式
    PROFILED_TORQUE = 4  # 轮廓扭矩模式
    HOMING = 6  # 回零模式
    INTERPOLATED_POSITION = 7  # 插补模式
    CYCLIC_SYNCHRONOUS_POSITION = 8  # 周期同步位置模式
    CYCLIC_SYNCHRONOUS_VELOCITY = 9  # 周期同步速度模式
    CYCLIC_SYNCHRONOUS_TORQUE = 10  # 周期同步扭矩模式

    OPEN_LOOP_SCALAR_MODE = -1  # Not supported
    OPEN_LOOP_VECTOR_MODE = -2  # Not supported

    CODE2NAME = {
        NO_MODE: 'NO MODE',
        PROFILED_POSITION: 'PROFILED POSITION',
        # VELOCITY: 'VELOCITY',
        PROFILED_VELOCITY: 'PROFILED VELOCITY',
        PROFILED_TORQUE: 'PROFILED TORQUE',
        HOMING: 'HOMING',
        INTERPOLATED_POSITION: 'INTERPOLATED POSITION',
        CYCLIC_SYNCHRONOUS_POSITION: 'CYCLIC SYNCHRONOUS POSITION',
        CYCLIC_SYNCHRONOUS_VELOCITY: 'CYCLIC SYNCHRONOUS VELOCITY',
        CYCLIC_SYNCHRONOUS_TORQUE: 'CYCLIC SYNCHRONOUS TORQUE',
    }

    NAME2CODE = {
        'NO MODE': NO_MODE,
        'PROFILED POSITION': PROFILED_POSITION,
        # 'VELOCITY':                     VELOCITY,
        'PROFILED VELOCITY': PROFILED_VELOCITY,
        'PROFILED TORQUE': PROFILED_TORQUE,
        'HOMING': HOMING,
        'INTERPOLATED POSITION': INTERPOLATED_POSITION,
        'CYCLIC SYNCHRONOUS POSITION': CYCLIC_SYNCHRONOUS_POSITION,
        'CYCLIC SYNCHRONOUS VELOCITY': CYCLIC_SYNCHRONOUS_VELOCITY,
        'CYCLIC SYNCHRONOUS TORQUE': CYCLIC_SYNCHRONOUS_TORQUE,
    }

    SUPPORTED = {
        'NO MODE': 0x0000,
        'PROFILED POSITION': 0x0001,
        # 'VELOCITY':                     0x0002,
        'PROFILED VELOCITY': 0x0004,
        'PROFILED TORQUE': 0x0008,
        'HOMING': 0x0020,
        'INTERPOLATED POSITION': 0x0040,
        'CYCLIC SYNCHRONOUS POSITION': 0x0080,
        'CYCLIC SYNCHRONOUS VELOCITY': 0x0100,
        'CYCLIC SYNCHRONOUS TORQUE': 0x0200,
    }


# /********************************************************************************************************************/
# /**************************************      NiMotion PMM CAN Base Node      ****************************************/
# /********************************************************************************************************************/
class BaseNodeNiMotion(RemoteNode):
    """
        A CANopen NiMotion PMM CAN profile slave node.

        :param node_id: Node ID (set to None or 0 if specified by object dictionary)
        :param object_dictionary: Object dictionary as an ODNiMotion.
    """
    TIMEOUT_RESET_FAULT = 1.4  # seconds
    TIMEOUT_SWITCH_OP_MODE = 1.5  # seconds
    TIMEOUT_SWITCH_STATE_SINGLE = 1.4  # seconds
    TIMEOUT_CHECK_TPDO = 1.2  # seconds
    TIMEOUT_HOMING_DEFAULT = 30  # seconds

    def __init__(self, node_id, object_dictionary):
        super(BaseNodeNiMotion, self).__init__(node_id, object_dictionary)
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
            - 'VELOCITY' (Not supported)
            - 'PROFILED VELOCITY'
            - 'PROFILED TORQUE'
            - 'HOMING'
            - 'INTERPOLATED POSITION'
            - 'CYCLIC SYNCHRONOUS POSITION'
            - 'CYCLIC SYNCHRONOUS VELOCITY'
            - 'CYCLIC SYNCHRONOUS TORQUE'
            - 'OPEN LOOP SCALAR MODE' (Not supported)
            - 'OPEN LOOP VECTOR MODE' (Not supported)

            :raises TypeError: When setting a mode not advertised as supported by the node.
            :raises RuntimeError: If the switch is not confirmed within the configured timeout.
        """
        (index, subindex) = ODNiMotion.OD_MODES_OF_OPERATION_DISPLAY
        try:
            # pdo = self.__tpdo_pointers[index].pdo_parent
            # if pdo.is_periodic:
            #     timestamp = pdo.wait_for_reception(timeout=self.TIMEOUT_CHECK_TPDO)
            #     if timestamp is None:
            #         raise RuntimeError("Timeout getting node {0}'s mode of operation.".format(
            #             self.id))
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
            - 'VELOCITY' (Not supported)
            - 'PROFILED VELOCITY'
            - 'PROFILED TORQUE'
            - 'HOMING'
            - 'INTERPOLATED POSITION'
            - 'CYCLIC SYNCHRONOUS POSITION'
            - 'CYCLIC SYNCHRONOUS VELOCITY'
            - 'CYCLIC SYNCHRONOUS TORQUE'
            - 'OPEN LOOP SCALAR MODE' (Not supported)
            - 'OPEN LOOP VECTOR MODE' (Not supported)
        """
        try:
            (index, subindex) = ODNiMotion.OD_MODES_OF_OPERATION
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
        (index, subindex) = ODNiMotion.OD_STATUS_WORD
        try:
            # print("Status Word: %s" % self.__tpdo_values[index])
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
        (index, subindex) = ODNiMotion.OD_STATUS_WORD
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
        (index, subindex) = ODNiMotion.OD_CONTROL_WORD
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
            Manipulate current state of the NiMotion PMM CAN State Machine on the node.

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
        for state, mask_val_pair in StateNiMotion.SW_MASK.items():
            bitmask, bits = mask_val_pair
            if self.statusword & bitmask == bits:
                return state
        raise RuntimeError('Unknown machine status.')

    @state.setter
    def state(self, target_state):
        """
            Manipulate current state of the NiMotion PMM CAN State Machine on the node.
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
        if target_state in StateNiMotion.NOT_TRANSITIONTABLE_TABLE:
            raise ValueError(
                'Target state %s cannot be entered programmatically' % target_state)
        if target_state in StateNiMotion.CONDITIONAL_TRANSITIONTABLE:
            if current_state != StateNiMotion.CONDITIONAL_TRANSITIONTABLE[target_state]:
                raise ValueError(
                    'Target state %s cannot be entered programmatically '
                    'when current state is not %s' % (target_state, current_state))
        # State switch
        timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
        while True:
            if self.state == target_state \
                    or (self.state, target_state) in StateNiMotion.AUTOMATIC_TRANSITIONTABLE:
                break
            next_state = self._next_state(target_state)
            if next_state is not None:
                if self._change_state(next_state):
                    timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
                    continue
            if time.monotonic() > timeout:
                raise RuntimeError('Timeout when trying to change state, '
                                   'state: %s, next_state: %s' % (self.state, next_state))
            self.check_statusword()

    def _next_state(self, target_state):
        """
            Next state of the NiMotion PMM CAN State Machine on the node base target state and current state.

            :param target_state: Target state

            :return: Next state
        """
        from_state = self.state
        if (from_state, target_state) in StateNiMotion.TRANSITIONTABLE:
            return target_state
        else:
            return StateNiMotion.next_state_indirect(from_state)

    def _change_state(self, target_state):
        """
            Change current to target state of the NiMotion PMM CAN State Machine on the node

            :param target_state: Target state

            :return: True or Falce
        """
        try:
            self.controlword = StateNiMotion.TRANSITIONTABLE[(self.state, target_state)]
        except KeyError:
            raise ValueError(
                'Illegal state transition from {f} to {t}'.format(f=self.state, t=target_state))
        timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
        while True:
            if self.state == target_state \
                    or (self.state, target_state) in StateNiMotion.AUTOMATIC_TRANSITIONTABLE:
                break
            if time.monotonic() > timeout:
                return False
            self.check_statusword()
        return True

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def setup_NiMotion_state_machine(self, read_pdos=True):
        """
            Configure the state machine by searching for a TPDO that has the StatusWord mapped.

            :param read_pdos: Upload current PDO configuration from node.

            :raises ValueError:
                If the the node can't find a Statusword configured in any of the TPDOs.

            :return:
        """
        self.__setup_pdos(read_pdos)
        # check controlword_configured
        (index, subindex) = ODNiMotion.OD_CONTROL_WORD
        if index not in self.__rpdo_pointers:  # Controlword
            logger.warning(
                "Controlword not configured in node {0}'s PDOs. Using SDOs can cause slow performance.".format(
                    self.id))
        # check statusword configured
        (index, subindex) = ODNiMotion.OD_STATUS_WORD
        if index not in self.__tpdo_values:  # Statusword
            logger.warning(
                "Statusword not configured in node {0}'s PDOs. Using SDOs can cause slow performance.".format(
                    self.id))
        # check op mode configured
        (index, subindex) = ODNiMotion.OD_MODES_OF_OPERATION
        if index not in self.__rpdo_pointers:  # Operation Mode
            logger.warning(
                "Operation Mode not configured in node {0}'s PDOs. "
                "Using SDOs can cause slow performance.".format(self.id))
        (index, subindex) = ODNiMotion.OD_MODES_OF_OPERATION_DISPLAY
        if index not in self.__tpdo_values:  # Operation Mode Display
            logger.warning(
                "Operation Mode Display not configured in node {0}'s PDOs. "
                "Using SDOs can cause slow performance.".format(self.id))

    def reset_from_fault(self):
        """
            Reset node from fault and set it to Operation Enable state.

            :return:
        """
        if self.state == 'FAULT':
            # Resets the Fault Reset bit (rising edge 0 -> 1)
            self.controlword = StateNiMotion.CW_DISABLE_VOLTAGE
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
        bitmask, bits = StateNiMotion.SW_MASK['FAULT']
        return self.statusword & bitmask == bits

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
            self.__tpdo_values[obj.index] = obj.raw
