# -*- coding: utf-8 -*-
#
#  ~~~~~~~~~~~~
#
#  LeadShine LD2-CAN7010 Driver CAN-Open API base on PCAN-Open DS402
#  Inspired by the canopen BaseNode402
#
#  ~~~~~~~~~~~~
#
#  ------------------------------------------------------------------
#  Author : Nate Huang
#  Last change: 2023-09-26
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
    HomingMethod_01 = 0x01  # 零点为负限位触发信号
    HomingMethod_02 = 0x02  # 零点为正限位触发信号
    HomingMethod_03 = 0x03  # 见文档
    HomingMethod_04 = 0x04  # 见文档
    HomingMethod_05 = 0x05  # 见文档
    HomingMethod_06 = 0x06  # 见文档
    HomingMethod_07 = 0x07  # 见文档
    HomingMethod_08 = 0x08  # 见文档
    HomingMethod_09 = 0x09  # 见文档
    HomingMethod_10 = 0x0A  # 见文档
    HomingMethod_11 = 0x0B  # 见文档
    HomingMethod_12 = 0x0C  # 见文档
    HomingMethod_13 = 0x0D  # 见文档
    HomingMethod_14 = 0x0E  # 见文档
    HomingMethod_15 = 0x0F  # 预留
    HomingMethod_16 = 0x10  # 预留
    HomingMethod_17 = 0x11  # 见文档
    HomingMethod_18 = 0x12  # 见文档
    HomingMethod_19 = 0x13  # 见文档
    HomingMethod_20 = 0x14  # 预留
    HomingMethod_21 = 0x15  # 见文档
    HomingMethod_22 = 0x16  # 见文档
    HomingMethod_23 = 0x17  # 见文档
    HomingMethod_24 = 0x18  # 见文档
    HomingMethod_25 = 0x19  # 见文档
    HomingMethod_26 = 0x1A  # 见文档
    HomingMethod_27 = 0x1B  # 见文档
    HomingMethod_28 = 0x1C  # 见文档
    HomingMethod_29 = 0x1D  # 见文档
    HomingMethod_30 = 0x1E  # 见文档
    HomingMethod_31 = 0x1F  # 预留
    HomingMethod_32 = 0x20  # 预留
    HomingMethod_33 = 0x21  # 见文档
    HomingMethod_34 = 0x22  # 见文档
    HomingMethod_35 = 0x23  # 零点为当前位置
    HomingMethod_36 = 0x24  # 零点为当前位置
    HomingMethod_37 = 0x25  # 零点为当前位置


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
    # Braking with slow down ramp (deceleration ramp depending on operating mode)
    # and subsequent state change to Quick stop active;
    # control does not switch off and the motor remains energized.
    # You can switch back to the Operation enabled state.
    BRAKING_SLOW_AND_ENERGIZED = 0x05
    # Braking with quick stop ramp (6085h)
    # and subsequent state change to Quick Stop Active;
    # control does not switch off and the motor remains energized.
    # You can switch back to the Operation enabled state
    BRAKING_FAST_AND_ENERGIZED = 0x06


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
    DE_SOFTWARE_OVERCURRENT = 0x2211  # 软件过流（Software overcurrent）
    DE_HARDWARE_OVERCURRENT = 0x2212  # 硬件过流（Hardware overcurrent）
    DE_PHASE_MISSING = 0x3130  # 缺相（Phase missing）
    DE_PHASE_A_CIRCUIT_CURRENT_DETECTION_ERROR = 0x3150  # A相电流检测回路错误（Phase A circuit current detection error）
    DE_PHASE_B_CIRCUIT_CURRENT_DETECTION_ERROR = 0x3151  # B相电流检测回路错误（Phase B circuit current detection error）
    DE_ANALOG_INPUT_1_CIRCUIT_ERROR = 0x3152  # 模拟量输入1回路错误（Analog input 1 circuit error）
    DE_MOTOR_POWER_CABLE_NOT_CONNECTED = 0x3153  # 电源端子未连接（Motor power cable not connected）
    DE_ANALOG_INPUT_2_CIRCUIT_ERROR = 0x3154  # 模拟量输入2回路错误（Analog input 2 circuit error）
    DE_EXCESSIVE_ANALOG_INPUT1 = 0x3160  # 模拟量1输入过大（Excessive analog input 1）
    DE_EXCESSIVE_ANALOG_INPUT2 = 0x3161  # 模拟量2输入过大（Excessive analog input 2）
    DE_EXCESSIVE_ANALOG_INPUT3 = 0x3162  # 模拟量3输入过大（Excessive analog input 3）
    DE_DC_BUS_BASE_VOLTAGE_ERROR = 0x3201  # 直流母线基准电压错误（DC bus base voltage error）
    DE_CONTROL_CIRCUIT_VOLTAGE_TOO_LOW = 0x3205  # 控制电压过低（Control circuit voltage too low）
    DE_CONTROL_CIRCUIT_VOLTAGE_TOO_HIGH = 0x3206  # 控制电压过高（Control circuit voltage too high）
    DE_DC_BUS_VOLTAGE_TOO_HIGH = 0x3211  # 直流母线电压过高（DC bus voltage too high）
    DE_DC_BUS_VOLTAGE_TOO_LOW = 0x3221  # 直流母线电压过低（DC bus voltage too low）
    DE_MAIN_POWER_SUPPLY_DISCONNECTED = 0x3222  # 主电源断线（Main power supply disconnected）
    DE_TEMPERATURE_BASE_SAMPLING_ERROR = 0x4201  # 温度基准采样错误（Temperature base sampling error）
    DE_OVER_TEMPERATURE = 0x4210  # 驱动器温度过高（Drive over-temperature）
    # 不支持操作模式下驱动器使能（Servo unable to enable under current mode）
    DE_SERVO_UNABLE_TO_ENABLE_UNDER_CURRENT_MODE = 0x5201
    # 同步模式下不支持该操作模式启动（Mode not supported under synchronous mode）
    DE_MODE_NOT_SUPPORTED_UNDER_SYNCHRONOUS_MODE = 0x5202
    DE_IO_EMERGENCY_STOP = 0x5441  # IO急停（IO emergency stop）
    DE_RAM_FULL = 0x5510  # RAM不足（RAM full）
    DE_RAM_BOUNDARY = 0x5511  # RAM越界（RAM over boundary）
    DE_EEPROM_PARAMETERS_SAVING_ERROR = 0x5530  # 保存参数错误（EEPROM parameters saving error）
    DE_EEPROM_HARDWARE_ERROR = 0x5531  # EEPROM硬件错误（EEPROM hardware error）
    DE_SAVING_ALARM_HISTORY_RECORD_ERROR = 0x5532  # 保存历史报警错误（Error saving alarm history record）
    DE_SAVING_VENDOR_PARAMETERS_ERROR = 0x5533  # 保存厂商参数错误（Error occurred when saving vendor parameters）
    # 保存通讯参数错误（Error occurred when saving communication parameters）
    DE_SAVING_COMMUNICATION_PARAMETERS_ERROR = 0x5534
    DE_SAVING_PARAMETER_402_ERROR = 0x5535  # 保存402参数错误（Error occurred when saving parameter 402）
    DE_DATA_SAVING_ERROR_DURING_POWER_OFF = 0x5536  # 保存断电数据错误（Data saving error during power-off）
    DE_ESC_EEPROM_INACCESSIBLE = 0x5550  # ESC EEPROM无法访问（ESC EEPROM is inaccessible）
    DE_ESI_FILE_SAVING_ERROR = 0x5551  # ESI 文件保存错误（ESI file saving error）
    DE_LINKING_FAILED = 0x5552  # 链路建立失败（Linking failed）
    # 单位时间CANopen帧丢失过多（CANopen frame lost per unit time exceeds limit）
    DE_FRAME_LOST_PER_UNIT_TIME_EXCEEDS_LIMIT = 0xFF01
    DE_ESI_FILE_NOT_MATCH = 0x6201  # 保存的ESI文件与驱动器固件不匹配（Saved ESI file does not match driver firmware）
    DE_FOE_FIRMWARE_UPDATE_FAILED = 0x6202  # FOE升级固件失败（FOE firmware update failed）
    DE_FIRMWARE_INVALID = 0x6203  # 固件无效/失效（Firmware invalid）
    DE_IO_INPUT_CONFIGURATION_REPEATED = 0x6321  # 输入IO参数重复（I/O input configuration repeated）
    DE_IO_INPUT_PARAMETER_OUT_OF_RANGE = 0x6322  # 输入IO参数超过范围（I/O input parameter out of range）
    DE_IO_OUTPUT_PARAMETER_OUT_OF_RANGE = 0x6323  # 输出IO参数超过范围（I/O output parameter out of range）
    DE_FPGA_WRITE_PARAMETER_ERROR = 0x6329  # FPGA写参数错误（FPGA write parameter error）
    DE_WRONG_MOTOR_MODEL = 0x7122  # 电机型号错误（Wrong motor model）
    DE_ENCODER_DISCONNECTION = 0x7321  # 编码器断线（Encoder disconnection）
    DE_ENCODER_COMMUNICATION_ERROR = 0x7321  # 编码器通讯错误（Encoder communication error）
    DE_ENCODER_INITIAL_POSITION_ERROR = 0x7323  # 编码器初始位置错误（Encoder initial position error）
    DE_ENCODER_DATA_ERROR = 0x7324  # 编码器数据错误（Encoder data error）
    DE_ENCODER_DATA_LOADING_ERROR1 = 0x7325  # 编码器数据加载错误1（Encoder data loading error1）
    DE_ENCODER_DATA_LOADING_ERROR2 = 0x7326  # 编码器数据加载错误2（Encoder data loading error2）
    DE_ENCODER_DATA_LOADING_ERROR3 = 0x7327  # 编码器数据加载错误3（Encoder data loading error3）
    DE_ENCODER_DATA_LOADING_ERROR4 = 0x7328  # 编码器数据加载错误4（Encoder data loading error4）
    DE_LIMIT_ALARM = 0x7329  # 限位报警,限位功能选择为报警时有效（Limit Alarm）
    DE_BLEEDER_OVERLOAD = 0x7701  # 泄放过载（Bleeder overload）
    DE_BLEEDER_RESISTOR_FAULT = 0x7702  # 泄放电阻故障（Bleeder resistor fault）
    DE_CAN_OVERLOAD_ALARM = 0x8110  # CAN超载报警（CAN overload alarm）
    DE_PASSIVE_ERROR = 0x8120  # 被动错误（Passive error）
    DE_SYNC_TIMED_OUT = 0x8130  # 心跳/节点保护超时（Sync timed out）
    DE_OFFLINE_RECOVERY = 0x8140  # 掉线恢复（Offline recovery）
    DE_OFFLINE = 0x8141  # 掉线恢复（Offline）
    DE_ID_CONFLICT = 0x8150  # ID冲突（ID conflict）
    DE_COMMUNICATION_UNKNOWN_ERROR = 0x8150  # 通讯未知错误（Communication unknown error）
    DE_PDO_MAPPING_NOT_EXIST = 0x8207  # PDO映射的对象不存在（PDO mapping not exist）
    DE_PDO_MAPPING_LENGTH_ERROR = 0x8208  # PDO映射的对象长度错误（PDO mapping length error）
    DE_PDO_TIMEOUT_DUE_TO_LENGTH_ERROR = 0x8210  # 由于长度错误PDO未处理/处理超时（PDO timeout due to length error）
    DE_TPDO_TIMEOUT_DUE_TO_LENGTH_ERROR = 0x8211  # 由于长度错误TPDO未处理/处理超时（TPDO timeout due to length error）
    DE_RPDO_TIMEOUT_DUE_TO_LENGTH_ERROR = 0x8212  # 由于长度错误RPDO未处理/处理超时（RPDO timeout due to length error）
    DE_BOOT_NOT_SUPPORTED = 0x8213  # BOOT不支持（BOOT not supported）
    DE_INVALID_BOOT_MODE_CONFIGURATION = 0x8215  # BOOT模式配置无效（Invalid BOOT mode configuration）
    DE_INVALID_PREOP_CONFIGURATION = 0x8216  # Preop无效配置（Invalid Preop configuration）
    DE_INVALID_SM_CONFIGURATION = 0x8217  # 无效SM配置（Invalid SM configuration）
    DE_SM_WATCHDOG_TIMEOUT = 0x821B  # SM看门狗超时（SM watchdog timeout）
    DE_INVALID_SM_TYPE = 0x821C  # 无效SM类型（Invalid SM type）
    DE_INVALID_OUTPUT_CONFIGURATION = 0x821D  # 无效输出配置（Invalid output configuration）
    DE_INVALID_INPUT_CONFIGURATION = 0x821E  # 无效输入配置（Invalid input configuration）
    DE_INVALID_WATCHDOG_CONFIGURATION = 0x821F  # 无效看门狗配置（Invalid watchdog configuration）
    DE_PDO_LENGTH_EXCEEDS_THE_LIMIT = 0x8220  # PDO长度越界（PDO length exceeds the limit）
    DE_INVALID_TPDO_MAPPING = 0x8224  # TPDO映射无效（TPDO mapping is invalid）
    DE_INVALID_RPDO_MAPPING = 0x8225  # RPDO映射无效（RPDO mapping is invalid）
    DE_INCONSISTENT_CONFIGURATION = 0x8226  # 配置不一致（Inconsistent configuration）
    DE_OVERLOAD1 = 0x8310  # 过载1（Overload1）
    DE_OVERLOAD2 = 0x8311  # 过载2（Overload2）
    DE_TORQUE_OUT_OF_RANGE = 0x8305  # 转矩越界（Torque out of range）
    DE_EXCESSIVE_VIBRATION_ALARM = 0x8401  # 振动过大报警（Excessive vibration alarm）
    DE_OVERSPEED = 0x8402  # 超速（Overspeed）
    DE_SPEED_OUT_OF_CONTROL = 0x8403  # 速度失控（Speed out of control）
    DE_GEAR_RATIO_ERROR = 0x8503  # 电子齿轮比错误（Gear ratio error）
    DE_POSITION_LOOP_OUT_OF_TOLERANCE = 0x8611  # 电子齿轮比错误（Position loop out of tolerance）
    DE_POSITION_TRACKING_ERROR = 0x8610  # 位置跟踪错误（Position tracking error）
    DE_EXCESSIVE_POSITION_INCREMENT = 0x8612  # 位置增量过大（Excessive position increment）
    DE_SYNC_LOSS_ERROR = 0x871A  # 同步丢失错误（Sync loss error）
    DE_FREE_RUNNING_MODE_UNSUPPORTED = 0x8727  # 不支持自由运行模式（Free-running mode unsupported）
    DE_SYNC_MODE_UNSUPPORTED = 0x8728  # 不支持同步模式（Sync mode unsupported）
    DE_FATAL_SYNCHRONIZATION_ERROR = 0x872C  # 致命同步错误（Fatal synchronization error）
    DE_NO_SYNCHRONIZATION_ERROR = 0x872D  # 无同步错误（No synchronization error）
    DE_SYNCHRONIZATION_CYCLE_TOO_SMALL = 0x872E  # 无同步错误（Synchronization cycle too small）
    DE_INVALID_DC_CONFIGURATION = 0x8730  # 无效的DC配置（Invalid DC configuration）
    DE_DC_PLL_ERROR = 0x8732  # DC PLL错误（DC PLL error）
    DE_DC_SYNCHRONIZATION_IO_ERROR = 0x8733  # DC同步IO错误（DC synchronization IO error）
    DE_DC_SYNCHRONIZATION_TIMEOUT = 0x8734  # DC同步超时（DC synchronization timeout）
    DE_DC_CYCLE_INVALID = 0x8735  # DC周期无效（DC cycle invalid）
    DE_SYNC0_CYCLE_INVALID = 0x8736  # Sync0周期无效（Sync0 cycle invalid）
    DE_SYNC1_CYCLE_INVALID = 0x8737  # Sync1周期无效（Sync1 cycle invalid）
    DE_EXCESSIVE_LOSS_OF_SM2 = 0x873A  # SM2丢失过多（Excessive loss of SM2）
    DE_EXCESSIVE_LOSS_OF_SYNC0 = 0x873B  # Sync0丢失过多（Excessive loss of Sync0）
    DE_DC_ERROR_TOO_LARGE = 0x873C  # DC误差过大（DC error too large）

    # Message report
    MESSAGE_REPORT = {
        DE_READY_TO_SWITCH_ON: "伺服准备好（Ready to switch on）",
        DE_SOFTWARE_OVERCURRENT: "软件过流（Software overcurrent）",
        DE_HARDWARE_OVERCURRENT: "硬件过流（Hardware overcurrent）",
        DE_PHASE_MISSING: "缺相（Phase missing）",
        DE_PHASE_A_CIRCUIT_CURRENT_DETECTION_ERROR: "A相电流检测回路错误（Phase A circuit current detection error）",
        DE_PHASE_B_CIRCUIT_CURRENT_DETECTION_ERROR: "B相电流检测回路错误（Phase B circuit current detection error）",
        DE_ANALOG_INPUT_1_CIRCUIT_ERROR: "模拟量输入1回路错误（Analog input 1 circuit error）",
        DE_MOTOR_POWER_CABLE_NOT_CONNECTED: "电源端子未连接（Motor power cable not connected）",
        DE_ANALOG_INPUT_2_CIRCUIT_ERROR: "模拟量输入2回路错误（Analog input 2 circuit error）",
        DE_EXCESSIVE_ANALOG_INPUT1: "模拟量1输入过大（Excessive analog input 1）",
        DE_EXCESSIVE_ANALOG_INPUT2: "模拟量2输入过大（Excessive analog input 2）",
        DE_EXCESSIVE_ANALOG_INPUT3: "模拟量3输入过大（Excessive analog input 3）",
        DE_DC_BUS_BASE_VOLTAGE_ERROR: "直流母线基准电压错误（DC bus base voltage error）",
        DE_CONTROL_CIRCUIT_VOLTAGE_TOO_LOW: "控制电压过低（Control circuit voltage too low）",
        DE_CONTROL_CIRCUIT_VOLTAGE_TOO_HIGH: "控制电压过高（Control circuit voltage too high）",
        DE_DC_BUS_VOLTAGE_TOO_HIGH: "直流母线电压过高（DC bus voltage too high）",
        DE_DC_BUS_VOLTAGE_TOO_LOW: "直流母线电压过低（DC bus voltage too low）",
        DE_MAIN_POWER_SUPPLY_DISCONNECTED: "主电源断线（Main power supply disconnected）",
        DE_TEMPERATURE_BASE_SAMPLING_ERROR: "温度基准采样错误（Temperature base sampling error）",
        DE_OVER_TEMPERATURE: "驱动器温度过高（Drive over-temperature）",
        DE_SERVO_UNABLE_TO_ENABLE_UNDER_CURRENT_MODE: "不支持操作模式下驱动器使能"
                                                      "（Servo unable to enable under current mode）",
        DE_MODE_NOT_SUPPORTED_UNDER_SYNCHRONOUS_MODE: "同步模式下不支持该操作模式启动"
                                                      "（Mode not supported under synchronous mode）",
        DE_IO_EMERGENCY_STOP: "IO急停（IO emergency stop）",
        DE_RAM_FULL: "RAM不足（RAM full）",
        DE_RAM_BOUNDARY: "RAM越界（RAM over boundary）",
        DE_EEPROM_PARAMETERS_SAVING_ERROR: "保存参数错误（EEPROM parameters saving error）",
        DE_EEPROM_HARDWARE_ERROR: "EEPROM硬件错误（EEPROM hardware error）",
        DE_SAVING_ALARM_HISTORY_RECORD_ERROR: "保存历史报警错误（Error saving alarm history record）",
        DE_SAVING_VENDOR_PARAMETERS_ERROR: "保存厂商参数错误（Error occurred when saving vendor parameters）",
        DE_SAVING_COMMUNICATION_PARAMETERS_ERROR: "保存通讯参数错误（Error occurred when saving communication parameters）",
        DE_SAVING_PARAMETER_402_ERROR: "保存402参数错误（Error occurred when saving parameter 402）",
        DE_DATA_SAVING_ERROR_DURING_POWER_OFF: "保存断电数据错误（Data saving error during power-off）",
        DE_ESC_EEPROM_INACCESSIBLE: "ESC EEPROM无法访问（ESC EEPROM is inaccessible）",
        DE_ESI_FILE_SAVING_ERROR: "ESI 文件保存错误（ESI file saving error）",
        DE_LINKING_FAILED: "链路建立失败（Linking failed）",
        DE_FRAME_LOST_PER_UNIT_TIME_EXCEEDS_LIMIT: "单位时间CANopen帧丢失过多"
                                                   "（CANopen frame lost per unit time exceeds limit）",
        DE_ESI_FILE_NOT_MATCH: "保存的ESI文件与驱动器固件不匹配（Saved ESI file does not match driver firmware）",
        DE_FOE_FIRMWARE_UPDATE_FAILED: "FOE升级固件失败（FOE firmware update failed）",
        DE_FIRMWARE_INVALID: "固件无效/失效（Firmware invalid）",
        DE_IO_INPUT_CONFIGURATION_REPEATED: "输入IO参数重复（I/O input configuration repeated）",
        DE_IO_INPUT_PARAMETER_OUT_OF_RANGE: "输入IO参数超过范围（I/O input parameter out of range）",
        DE_IO_OUTPUT_PARAMETER_OUT_OF_RANGE: "输出IO参数超过范围（I/O output parameter out of range）",
        DE_FPGA_WRITE_PARAMETER_ERROR: "FPGA写参数错误（FPGA write parameter error）",
        DE_WRONG_MOTOR_MODEL: "电机型号错误（Wrong motor model）",
        DE_ENCODER_DISCONNECTION: "编码器断线（Encoder disconnection）",
        DE_ENCODER_COMMUNICATION_ERROR: "编码器通讯错误（Encoder communication error）",
        DE_ENCODER_INITIAL_POSITION_ERROR: "编码器初始位置错误（Encoder initial position error）",
        DE_ENCODER_DATA_ERROR: "编码器数据错误（Encoder data error）",
        DE_ENCODER_DATA_LOADING_ERROR1: "编码器数据加载错误1（Encoder data loading error1）",
        DE_ENCODER_DATA_LOADING_ERROR2: "编码器数据加载错误2（Encoder data loading error2）",
        DE_ENCODER_DATA_LOADING_ERROR3: "编码器数据加载错误3（Encoder data loading error3）",
        DE_ENCODER_DATA_LOADING_ERROR4: "编码器数据加载错误4（Encoder data loading error4）",
        DE_LIMIT_ALARM: "限位报警,限位功能选择为报警时有效（Limit Alarm）",
        DE_BLEEDER_OVERLOAD: "泄放过载（Bleeder overload）",
        DE_BLEEDER_RESISTOR_FAULT: "泄放电阻故障（Bleeder resistor fault）",
        DE_CAN_OVERLOAD_ALARM: "CAN超载报警（CAN overload alarm）",
        DE_PASSIVE_ERROR: "被动错误（Passive error）",
        DE_SYNC_TIMED_OUT: "心跳/节点保护超时（Sync timed out）",
        DE_OFFLINE_RECOVERY: "掉线恢复（Offline recovery）",
        DE_OFFLINE: "掉线恢复（Offline）",
        DE_ID_CONFLICT: "ID冲突（ID conflict）",
        DE_COMMUNICATION_UNKNOWN_ERROR: "通讯未知错误（Communication unknown error）",
        DE_PDO_MAPPING_NOT_EXIST: "PDO映射的对象不存在（PDO mapping not exist）",
        DE_PDO_MAPPING_LENGTH_ERROR: "PDO映射的对象长度错误（PDO mapping length error）",
        DE_PDO_TIMEOUT_DUE_TO_LENGTH_ERROR: "由于长度错误PDO未处理/处理超时（PDO timeout due to length error）",
        DE_TPDO_TIMEOUT_DUE_TO_LENGTH_ERROR: "由于长度错误TPDO未处理/处理超时（TPDO timeout due to length error）",
        DE_RPDO_TIMEOUT_DUE_TO_LENGTH_ERROR: "由于长度错误RPDO未处理/处理超时（RPDO timeout due to length error）",
        DE_BOOT_NOT_SUPPORTED: "BOOT不支持（BOOT not supported）",
        DE_INVALID_BOOT_MODE_CONFIGURATION: "BOOT模式配置无效（Invalid BOOT mode configuration）",
        DE_INVALID_PREOP_CONFIGURATION: "Preop无效配置（Invalid Preop configuration）",
        DE_INVALID_SM_CONFIGURATION: "无效SM配置（Invalid SM configuration）",
        DE_SM_WATCHDOG_TIMEOUT: "SM看门狗超时（SM watchdog timeout）",
        DE_INVALID_SM_TYPE: "无效SM类型（Invalid SM type）",
        DE_INVALID_OUTPUT_CONFIGURATION: "无效输出配置（Invalid output configuration）",
        DE_INVALID_INPUT_CONFIGURATION: "无效输入配置（Invalid input configuration）",
        DE_INVALID_WATCHDOG_CONFIGURATION: "无效看门狗配置（Invalid watchdog configuration）",
        DE_PDO_LENGTH_EXCEEDS_THE_LIMIT: "PDO长度越界（PDO length exceeds the limit）",
        DE_INVALID_TPDO_MAPPING: "TPDO映射无效（TPDO mapping is invalid）",
        DE_INVALID_RPDO_MAPPING: "RPDO映射无效（RPDO mapping is invalid）",
        DE_INCONSISTENT_CONFIGURATION: "配置不一致（Inconsistent configuration）",
        DE_OVERLOAD1: "过载1（Overload1）",
        DE_OVERLOAD2: "过载2（Overload2）",
        DE_TORQUE_OUT_OF_RANGE: "转矩越界（Torque out of range）",
        DE_EXCESSIVE_VIBRATION_ALARM: "振动过大报警（Excessive vibration alarm）",
        DE_OVERSPEED: "超速（Overspeed）",
        DE_SPEED_OUT_OF_CONTROL: "速度失控（Speed out of control）",
        DE_GEAR_RATIO_ERROR: "电子齿轮比错误（Gear ratio error）",
        DE_POSITION_LOOP_OUT_OF_TOLERANCE: "电子齿轮比错误（Position loop out of tolerance）",
        DE_POSITION_TRACKING_ERROR: "位置跟踪错误（Position tracking error）",
        DE_EXCESSIVE_POSITION_INCREMENT: "位置增量过大（Excessive position increment）",
        DE_SYNC_LOSS_ERROR: "同步丢失错误（Sync loss error）",
        DE_FREE_RUNNING_MODE_UNSUPPORTED: "不支持自由运行模式（Free-running mode unsupported）",
        DE_SYNC_MODE_UNSUPPORTED: "不支持同步模式（Sync mode unsupported）",
        DE_FATAL_SYNCHRONIZATION_ERROR: "致命同步错误（Fatal synchronization error）",
        DE_NO_SYNCHRONIZATION_ERROR: "无同步错误（No synchronization error）",
        DE_SYNCHRONIZATION_CYCLE_TOO_SMALL: "无同步错误（Synchronization cycle too small）",
        DE_INVALID_DC_CONFIGURATION: "无效的DC配置（Invalid DC configuration）",
        DE_DC_PLL_ERROR: "DC PLL错误（DC PLL error）",
        DE_DC_SYNCHRONIZATION_IO_ERROR: "DC同步IO错误（DC synchronization IO error）",
        DE_DC_SYNCHRONIZATION_TIMEOUT: "DC同步超时（DC synchronization timeout）",
        DE_DC_CYCLE_INVALID: "DC周期无效（DC cycle invalid）",
        DE_SYNC0_CYCLE_INVALID: "Sync0周期无效（Sync0 cycle invalid）",
        DE_SYNC1_CYCLE_INVALID: "Sync1周期无效（Sync1 cycle invalid）",
        DE_EXCESSIVE_LOSS_OF_SM2: "SM2丢失过多（Excessive loss of SM2）",
        DE_EXCESSIVE_LOSS_OF_SYNC0: "Sync0丢失过多（Excessive loss of Sync0）",
        DE_DC_ERROR_TOO_LARGE: "DC误差过大（DC error too large）"
    }


# /********************************************************************************************************************/
# /************************************      LeadShine LD2CAN Object Dictionary      **********************************/
# /********************************************************************************************************************/
class ODLD2CAN7010(object):
    # Communication Profile Area
    OD_ERROR_REGISTER = (0x1001, 0x00)  # 错误寄存器（Error register）

    # Manufacturer Specific Profile Area
    OD_MODEL_FOLLOWING_BANDWIDTH = (0x2000, 0x00)  # 模型跟随带宽（Model-following bandwidth）
    OD_CONTROL_MODE_SETTINGS = (0x2001, 0x00)  # 控制模式设定（Control Mode Settings）
    OD_REALTIME_AUTO_GAIN_ADJUSTING = (0x2002, 0x00)  # 设定实时自动调整（Real time Auto Gain Adjusting）
    OD_REALTIME_AUTO_STIFFNESS_ADJUSTING = (0x2003, 0x00)  # 实时自动调整机器刚性设定（Real time auto stiffness adjusting）
    OD_INERTIA_RATIO = (0x2004, 0x00)  # 惯量比（Inertia ratio）
    OD_ROTATIONAL_DIRECTION = (0x2006, 0x00)  # 运行方向（Rotational direction）
    OD_COMMAND_PULSE_COUNTS_PER_REVOLUTION = (0x2008, 0x00)  # 每转指令脉冲数（Command pulse counts per revolution）
    OD_FIRST_TORQUE_LIMIT = (0x2013, 0x00)  # 第1转矩限制（1st Torque Limit）
    OD_EXCESSIVE_POSITION_DEVIATION_SETTINGS = (0x2014, 0x00)  # 位置偏差过大设置（Excessive Position Deviation Settings）
    OD_ABSOLUTE_ENCODER_SETTINGS = (0x2015, 0x00)  # 绝对值编码器设置（Absolute Encoder settings）
    OD_REGENERATIVE_RESISTANCE = (0x2016, 0x00)  # 再生放电电阻值（Regenerative resistance）
    OD_REGENERATIVE_RESISTOR_POWER_RATING = (0x2017, 0x00)  # 再生放电功率值（Regenerative resistor power rating）
    OD_CAN_NODE = (0x2023, 0x00)  # CAN站号（CAN node）
    OD_CAN_BAUDRATE = (0x2024, 0x00)  # CAN波特率（CAN Baud rate）
    OD_SYNCHRONOUS_COMPENSATION_TIME1 = (0x2025, 0x00)  # 同步补偿时间1（Synchronous compensation time 1）
    OD_SYNCHRONOUS_COMPENSATION_TIME2 = (0x2026, 0x00)  # 同步补偿时间2（Synchronous compensation time 2）
    OD_FIRST_POSITION_LOOP_GAIN = (0x2100, 0x00)  # 第1位置环增益（1st position loop gain）
    OD_FIRST_VELOCITY_LOOP_GAIN = (0x2101, 0x00)  # 第1速度环增益（1st velocity loop gain）
    # 第1速度环积分时间常数（1st Integral Time Constant of Velocity Loop）
    OD_FIRST_INTEGRAL_TIME_CONSTANT_OF_VELOCITY_LOOP = (0x2102, 0x00)
    OD_FIRST_VELOCITY_DETECTION_FILTER = (0x2103, 0x00)  # 第1速度检测滤波器（1st velocity detection filter）
    OD_FIRST_TORQUE_FILTER_TIME_CONSTANT = (0x2104, 0x00)  # 第1转矩滤波器（1st Torque Filter Time Constant）
    OD_SECOND_POSITION_LOOP_GAIN = (0x2105, 0x00)  # 第2位置环增益（2st position loop gain）
    OD_SECOND_VELOCITY_LOOP_GAIN = (0x2106, 0x00)  # 第2速度环增益（2st velocity loop gain）
    # 第2速度环积分时间常数（2st Integral Time Constant of Velocity Loop）
    OD_SECOND_INTEGRAL_TIME_CONSTANT_OF_VELOCITY_LOOP = (0x2107, 0x00)
    OD_SECOND_VELOCITY_DETECTION_FILTER = (0x2108, 0x00)  # 第2速度检测滤波器（2st velocity detection filter）
    OD_SECOND_TORQUE_FILTER_TIME_CONSTANT = (0x2109, 0x00)  # 第2转矩滤波器（2st Torque Filter Time Constant）
    OD_VELOCITY_FEED_FORWARD_GAIN = (0x2110, 0x00)  # 速度前馈时间常数增益（Velocity feed forward gain）
    # 前馈滤波器时间常数滤波器（Velocity feed forward filter time constant）
    OD_VELOCITY_FEED_FORWARD_FILTER_TIME_CONSTANT = (0x2111, 0x00)
    OD_TORQUE_FRRD_FORWARD_GAIN = (0x2112, 0x00)  # 转矩前馈增益（Torque feed forward gain）
    # 转矩前馈滤波器（Torque feed forward filter time constant）
    OD_TORQUE_FRRD_FORWARD_FILTER_TIME_CONSTANT = (0x2113, 0x00)
    OD_POSITION_CONTROL_GAIN_SWITCHING_MODE = (0x2115, 0x00)  # 控制切换模式（Position control gain switching mode）
    OD_POSITION_CONTROL_GAIN_SWITCHING_LEVEL = (0x2117, 0x00)  # 控制切换等级（Position control gain switching level）
    # 控制切换时磁滞（Hysteresis at position control switching）
    OD_HYSTERESIS_AT_POSITION_CONTROL_SWITCHING = (0x2118, 0x00)
    OD_POSITION_GAIN_SWITCHING_TIME = (0x2119, 0x00)  # 增益切换时间（Position gain switching time）
    OD_SPECIAL_FUNCTION_REGISTER = (0x2137, 0x00)  # 特殊寄存器（Special function register）
    OD_ADAPTIVE_FILTERING_MODE_SETTINGS = (0x2200, 0x00)  # 自适应滤波器模式设定（Adaptive filtering mode settings）
    OD_FIRST_NOTCH_FREQUENCY = (0x2201, 0x00)  # 第1陷波频率（1st notch frequency）
    OD_FIRST_NOTCH_BANDWIDTH_SELECTION = (0x2202, 0x00)  # 第1陷波宽度选择（1st notch bandwidth selection）
    OD_FIRST_NOTCH_DEPTH_SELECTION = (0x2203, 0x00)  # 第1陷波深度选择（1st notch depth selection）
    OD_SECOND_NOTCH_FREQUENCY = (0x2204, 0x00)  # 第2陷波频率（2st notch frequency）
    OD_SECOND_NOTCH_BANDWIDTH_SELECTION = (0x2205, 0x00)  # 第2陷波宽度选择（2st notch bandwidth selection）
    OD_SECOND_NOTCH_DEPTH_SELECTION = (0x2206, 0x00)  # 第2陷波深度选择（2st notch depth selection）
    OD_THIRD_NOTCH_FREQUENCY = (0x2207, 0x00)  # 第3陷波频率（3st notch frequency）
    OD_FIRST_DAMPING_FREQUENCY = (0x2214, 0x00)  # 第1减震频率（1st damping frequency）
    OD_SECOND_DAMPING_FREQUENCY = (0x2215, 0x00)  # 第2减震频率（2st damping frequency）
    OD_POSITION_COMMAND_SMOOTHING_FILTER = (0x2222, 0x00)  # 位置指令平滑滤波器（Position command smoothing filter）
    OD_POSITION_COMMAND_FIR_FILTER = (0x2223, 0x00)  # 位置指令FIR滤波器（Position command FIR filter）
    OD_ACCELERATION_TIME_SETTINGS = (0x2312, 0x00)  # 加速时间设置（Acceleration time settings）
    OD_DECELERATION_TIME_SETTINGS = (0x2313, 0x00)  # 减速时间设置（Deceleration time settings）
    OD_SIGMOID_SETTINGS = (0x2314, 0x00)  # S字加减速设置（Sigmoid acceleration/deceleration settings）
    OD_ZERO_SPEED_CLAMP_LEVEL = (0x2316, 0x00)  # 零速箝位等级（Zero speed clamp level）
    OD_ZERO_SPEED_STATIONARY = (0x2323, 0x00)  # 速度模式零速静止（Speed mode zero speed stationary）
    OD_INPUT_SELECTION_DI1 = (0x2400, 0x00)  # SI1输入选择（Input selection DI1）
    OD_INPUT_SELECTION_DI2 = (0x2401, 0x00)  # SI2输入选择（Input selection DI2）
    OD_INPUT_SELECTION_DI3 = (0x2402, 0x00)  # SI3输入选择（Input selection DI3）
    OD_INPUT_SELECTION_DI4 = (0x2403, 0x00)  # SI4输入选择（Input selection DI4）
    OD_INPUT_SELECTION_DI5 = (0x2404, 0x00)  # SI5输入选择（Input selection DI5）
    OD_INPUT_SELECTION_DI6 = (0x2405, 0x00)  # SI6输入选择（Input selection DI6）
    OD_INPUT_SELECTION_DI7 = (0x2406, 0x00)  # SI7输入选择（Input selection DI7）
    OD_INPUT_SELECTION_DI8 = (0x2407, 0x00)  # SI8输入选择（Input selection DI8）
    OD_INPUT_SELECTION_DI9 = (0x2408, 0x00)  # SI9输入选择（Input selection DI9）
    OD_INPUT_SELECTION_DI10 = (0x2409, 0x00)  # SI10输入选择（Input selection DI10）
    OD_OUTPUT_SELECTION_D01 = (0x2410, 0x00)  # SO1输出选择（Output selection DO1）
    OD_OUTPUT_SELECTION_D02 = (0x2411, 0x00)  # SO2输出选择（Output selection DO2）
    OD_OUTPUT_SELECTION_D03 = (0x2412, 0x00)  # SO3输出选择（Output selection DO3）
    OD_OUTPUT_SELECTION_D04 = (0x2413, 0x00)  # SO4输出选择（Output selection DO4）
    OD_OUTPUT_SELECTION_D05 = (0x2414, 0x00)  # SO5输出选择（Output selection DO5）
    OD_OUTPUT_SELECTION_D06 = (0x2415, 0x00)  # SO6输出选择（Output selection DO6）
    OD_POSITION_COMPLETE_RANGE = (0x2431, 0x00)  # 定位结束范围（Positioning complete range）
    OD_POSITION_COMPLETE_OUTPUT_SETTING = (0x2432, 0x00)  # 定位结束输出设置（Positioning complete output setting）
    OD_INP_POSITIONING_DELAY_TIME = (0x2433, 0x00)  # INP保持时间（INP positioning delay time）
    OD_ZERO_SPEED = (0x2434, 0x00)  # 零速度（Zero speed）
    OD_VELOCITY_COINCIDENCE_RANGE = (0x2435, 0x00)  # 速度一致幅度（Velocity coincidence range）
    OD_ARRIVAL_VELOCITY = (0x2436, 0x00)  # 到达速度（Arrival velocity）
    OD_POWER_OFF_DELAY_TIME = (0x2437, 0x00)  # 停止时机械制动器动作设置（Motor power-off delay time）
    OD_DELAY_TIME_FOR_HOLDING_BRAKE = (0x2438, 0x00)  # 动作时机械制动器动作设置（Delay time for holding brake release）
    OD_HOLDING_BRAKE_ACTIVATION_SPEED = (0x2439, 0x00)  # 制动器解除速度设定（Holding brake activation speed）
    OD_EMERGENCY_STOP_FUNCTION = (0x2443, 0x00)  # e-stop功能有效（Emergency stop function）
    OD_INPUT_SELECTION_DI11 = (0x2444, 0x00)  # SI11输入选择（Input selection DI11）
    OD_INPUT_SELECTION_DI12 = (0x2445, 0x00)  # SI12输入选择（Input selection DI12）
    OD_INPUT_SELECTION_DI13 = (0x2446, 0x00)  # SI13输入选择（Input selection DI13）
    OD_INPUT_SELECTION_DI14 = (0x2447, 0x00)  # SI14输入选择（Input selection DI14）
    OD_DRIVER_PROHIBITION_INPUT_SETTINGS = (0x2504, 0x00)  # 驱动禁止输入设定（Driver prohibition input settings）
    OD_SERVO_OFF_MODE = (0x2505, 0x00)  # 伺服关闭时顺序设置（Servo-off mode）
    OD_MAIN_POWER_OFF_LV_TRIGGER_SELECTION = (0x2508, 0x00)  # 主电源关闭时LV触发选择（Main power-off LV trigger selection）
    OD_MAIN_POWER_OFF_DETECTION_TIME = (0x2509, 0x00)  # 主电源关闭检测时间（Main power-off detection time）
    OD_SERVO_OFF_DUE_TO_ALARM_MODE = (0x2510, 0x00)  # 动态制动模式（Servo-off due to alarm mode）
    OD_SERVO_BRAKING_TORQUE_SETTING = (0x2511, 0x00)  # 立即停止时转矩设定（Servo braking torque setting）
    OD_OVERLOAD_LEVEL_SETTING = (0x2512, 0x00)  # 过载等级设置（Overload level setting）
    OD_OVERSPEED_LEVEL_SETTING = (0x2513, 0x00)  # 过速度等级设置（Overspeed level setting）
    OD_POSITION_UNIT_SETTING = (0x2520, 0x00)  # 位置设定单位选择（Position unit settings）
    OD_TORQUE_LIMIT_SELECTION = (0x2521, 0x00)  # 转矩限位选择（Torque limit selection）
    OD_SECOND_TORQUE_LIMIT = (0x2522, 0x00)  # 第2转矩限制（2nd torque limit）
    OD_LED_INITIAL_STATE = (0x2528, 0x00)  # LED初始状态（LED initial state）
    OD_PREBE_1_SIGNAL_COMPENSATION_TIME = (0x2533, 0x00)  # 探针1信号补偿时间（Probe 1 signal compensation time）
    OD_PREBE_2_SIGNAL_COMPENSATION_TIME = (0x2534, 0x00)  # 探针2信号补偿时间（Probe 2 signal compensation time）
    OD_FRONT_PANEL_LOCKING_SETTING = (0x2535, 0x00)  # 前面板锁定设定（Front panel locking setting）
    OD_ENABLE_THE_SEVENTH_PARAMETERS = (0x2536, 0x00)  # 第七组参数开启（Enable the seventh parameters）
    # 转矩饱和报警检出时间（Torque warning threshold alarm delay time）
    OD_TORQUE_WARNING_THRESHOLD_ALARM_DELAY_TIME = (0x2537, 0x00)
    OD_THIRD_TORQUE_LIMIT = (0x2539, 0x00)  # 第3转矩限制（3nd torque limit）
    OD_ENCODER_ZERO_COMPENSATION = (0x2601, 0x00)  # 编码器零位补偿（Encoder zero compensation）
    OD_JOG_TRIAL_RUN_VELOCITY_COMMAND = (0x2604, 0x00)  # JOG试机指令速度（JOG trial run velocity command）
    OD_THIRD_POSITION_GAIN_VALID_TIME = (0x2605, 0x00)  # 位置第3增益有效时间（Position 3rd gain valid time）
    OD_THIRD_POSITION_GAIN_SCALE_FACTOR = (0x2606, 0x00)  # 位置第3增益倍率（Position 3rd gain scale factor）
    OD_TORQUE_COMMAND_ADDITIONAL_VALUE = (0x2607, 0x00)  # 转矩指令加算值（Torque command additional value）
    # 正方向转矩补偿值（Positive direction torque compensation value）
    OD_POSITION_DIRECTION_TORQUE_COMPENSATION_VALUE = (0x2608, 0x00)
    # 负方向转矩补偿值（Negative direction torque compensation value）
    OD_NEGATIVE_DIRECTION_TORQUE_COMPENSATION_VALUE = (0x2609, 0x00)
    OD_CURRENT_RESPONSE_SETTINGS = (0x2611, 0x00)  # 电流应答设定（Current response settings）
    # 编码器零点校正力矩限幅设定（Encoder zero position torque offset limit）
    OD_ENCODER_ZERO_POSITION_TORQUE_OFFSET_LIMIT = (0x2612, 0x00)
    OD_SECOND_INERTIA_RATIO = (0x2613, 0x00)  # 第2惯量比（2nd inertia ratio）
    OD_MAX_TIME_TO_STOP_AFTER_DISABLING = (0x2614, 0x00)  # 报警时立即停止时间（Max time to stop after disabling）
    OD_TRIAL_RUN_DISTANCE = (0x2620, 0x00)  # 试运行距离（Trial run distance）
    OD_TRIAL_RUN_WAITING_TIME = (0x2621, 0x00)  # 试运行等待时间（Trial run waiting time）
    OD_TRIAL_RUN_CYCLES_TIMES = (0x2622, 0x00)  # 试运行循环次数（Trial run cycles times）
    OD_TRIAL_RUN_ACCELERATION = (0x2625, 0x00)  # 试运行加速度（Trial run acceleration）
    OD_TRIAL_RUN_MODE = (0x2626, 0x00)  # 试运行模式（Trial run mode）
    OD_FRAME_ERROR_WINDOW_TIME = (0x2634, 0x00)  # 帧错误窗口时间（Frame error window time）
    OD_FRAME_ERROR_WINDOW = (0x2635, 0x00)  # 帧错误窗口（Frame error window）
    OD_Z_SIGNAL_HOLDING_TIME = (0x2661, 0x00)  # Z信号维持时间（Z signal holding time）
    OD_OVERLOAD_THRESHOLD = (0x2662, 0x00)  # 过载警告阈值（Overload threshold）
    OD_ABSOLUTE_MULTITURN_DATA_UPPER_LIMIT = (0x2663, 0x00)  # 绝对式多圈位置上限值（Absolute multiturn data upper limit）

    OD_RPDO_USAGE_LENGTH = (0x5004, 0x01)  # RPDO使用长度（RPDO usage length）
    OD_TPDO_USAGE_LENGTH = (0x5004, 0x02)  # TPDO使用长度（TPDO usage length）
    OD_RPDO_COUNT = (0x5004, 0x03)  # RPDO个数（RPDO count）
    OD_TPDO_COUNT = (0x5004, 0x04)  # RPDO个数（TPDO count）
    OD_TIMEOUT_WATCHDOG_COUNTER = (0x5004, 0x05)  # 超时看门狗计数器（Timeout watchdog counter）
    # 断线检测看门狗时间设定（Watchdog time for wire breakage detection）
    OD_WATCHDOG_TIME_FOR_WIRE_BREAKAGE_DETECTION = (0x5004, 0x06)
    OD_SYNC0_CYCLE_TIME_CALCULATION = (0x5004, 0x07)  # Sync0周期时间计算（Sync0 cycle time calculation）
    OD_SYNC0_DRIFT_WATCHDOG_COUNTER = (0x5004, 0x08)  # Sync0漂移看门狗计数器（Sync0 drift watchdog counter）
    OD_SYNC0_DRIFT_WATCHDOG_LIMIT = (0x5004, 0x09)  # Sync0漂移看门狗限定值（Sync0 drift watchdog limit）
    OD_SM2_WATCHDOG_COUNTER = (0x5004, 0x0A)  # SM2看门狗计数器（SM2 watchdog counter）
    OD_SM2_WATCHDOG_LIMIT = (0x5004, 0x0B)  # SM2看门狗限定值（SM2 watchdog limit）
    # 应用层SM2/Sync0看门狗计数器（Application layer SM2/Sync0 watchdog counter）
    OD_APPLICATION_SM2_AND_SYNC0_WATCHDOG_COUNTER = (0x5004, 0x0C)
    # 应用层SM2/Sync0看门狗计数器（Application layer SM2/Sync0 watchdog limit）
    OD_APPLICATION_SM2_AND_SYNC0_WATCHDOG_LIMIT = (0x5004, 0x0D)
    OD_TIME_INTERVAL_FROM_SM2_TO_SYNC0 = (0x5004, 0x0B)  # SM2到Sync0的时间间隔（Time interval from SM2 to Sync0）
    OD_SYNCHRONIZE_ALARM_SETTINGS = (0x5006, 0x00)  # 同步报警设置（Synchronize alarm settings）
    OD_PDO_WATCHDOG_TIMEOUT = (0x5010, 0x00)  # PDO看门狗超时时间（PDO watchdog timeout）
    OD_HOME_SETTING = (0x5012, 0x04)  # 回原点设置（Home setting）
    OD_SYNCHRONIZATION_CYCLE_MINIMUM_SETTING = (0x5400, 0x01)  # 同步周期最小值设置（Synchronization cycle minimum setting）
    OD_SYNCHRONIZATION_CYCLE_MAXMUM_SETTING = (0x5400, 0x02)  # 同步周期最大值设置（Synchronization cycle maxmum setting）
    OD_ABSOLUTE_ENCODER_MULTIPLE_TURNS = (0x5500, 0x01)  # 绝对值编码器多圈数（Absolute encoder multiple turns）
    OD_ENCODER_SINGLE_TURN_POSITION = (0x5500, 0x02)  # 编码器单圈位置（Encoder single turn position）
    OD_ENCODER_FEEDBACK_POSITION_LOW_32BIT = (0x5500, 0x03)  # 编码器反馈位置低32位（Encoder feedback position low 32bit）
    OD_ENCODER_FEEDBACK_POSITION_HIGH_32BIT = (0x5500, 0x04)  # 编码器反馈位置高32位（Encoder feedback position high 32bit）
    OD_MECHANICAL_ACTUAL_POSITION_LOW_32BIT = (0x5500, 0x05)  # 机械实际位置低32位（Mechanical actual position low 32bit）
    OD_MECHANICAL_ACTUAL_POSITION_HIGH_32BIT = (0x5500, 0x06)  # 机械实际位置低32位（Mechanical actual position high 32bit）
    OD_ENCODER_COMMUNICATION_ERROR_TIMES = (0x5500, 0x07)  # 编码器通信异常次数（Encoder Communication error times）
    OD_MOTOR_VELOCITY = (0x5501, 0x01)  # 电机速度（Motor velocity）
    OD_POSITION_COMMAND_VELOCITY = (0x5501, 0x02)  # 位置指令速度（Position command velocity）
    OD_VELOCITY_COMMAND = (0x5501, 0x03)  # 速度指令（Velocity command）
    OD_ACTUAL_TORQUE = (0x5501, 0x04)  # 实际转矩（Actual torque）
    OD_TORQUE_COMMAND = (0x5501, 0x05)  # 转矩指令（Torque command）
    OD_RELATIVE_POSITION_ERROR = (0x5501, 0x06)  # 位置相对误差（Relative position error）
    OD_INTERNAL_POSITION_COMMAND = (0x5501, 0x07)  # 内部位置指令（Internal position command）
    OD_OVERLOAD_RATE = (0x5501, 0x08)  # 过载率（Overload rate）
    OD_DISCHARGE_LOAD_RATE = (0x5501, 0x09)  # 泄放负载率（Discharge load rate）
    # OD_INERTIA_RATIO = (0x5501, 0x0A)  # 惯量比（Inertia ratio）
    OD_ACTUAL_POSITION_TORQUE_LIMIT_VALUE = (0x5501, 0x0B)  # 实际正向转矩限制值（Actual positive torque limit value）
    OD_ACTUAL_NEGATIVE_TORQUE_LIMIT_VALUE = (0x5501, 0x0C)  # 实际负向转矩限制值（Actual negative torque limit value）
    OD_U_PHASE_CURRENT = (0x5501, 0x0D)  # U相电流检测值（U phase current）
    OD_W_PHASE_CURRENT = (0x5501, 0x0E)  # W相电流检测值（W phase current）
    OD_SI_PHYSICAL_SIGNAL = (0x5502, 0x01)  # SI物理信号（SI physical signal）
    OD_SO_PHYSICAL_SIGNAL = (0x5502, 0x02)  # SO物理信号（SO physical signal）
    OD_BUS_VOLTAGE = (0x5502, 0x05)  # 母线电压（Bus voltage）
    OD_TEMPERATURE = (0x5502, 0x06)  # 温度（Temperature）
    OD_POWER_ON_TIME = (0x5502, 0x07)  # 上电时间（Power on time）

    # Standardised Device Profile Area
    OD_ERROR_CODE = (0x603F, 0x00)  # 错误代码（Error code）
    OD_CONTROL_WORD = (0x6040, 0x00)  # 控制字（Control word）
    OD_STATUS_WORD = (0x6041, 0x00)  # 状态字（Status word）
    OD_QUICK_STOP_OPTION_CODE = (0x605A, 0x00)  # 急停代码（Quick stop option code）
    OD_SHUTDOWN_OPTION_CODE = (0x605B, 0x00)  # 关机代码（Shutdown option code）
    OD_DISABLE_OPERATION_OPTION_CODE = (0x605C, 0x00)  # 禁用操作选项代码（Disable operation option code）
    OD_HALT_OPTION_CODE = (0x605D, 0x00)  # 停止选项代码（Halt option code）
    # OD_FAULT_REACTION_OPTION_CODE = (0x605E, 0x00)  # 故障反应选项代码（Fault reaction option code）
    OD_ALARM_STOP_CODE = (0x605E, 0x00)  # 报警停止代码（Alarm stop code）
    OD_MODES_OF_OPERATION = (0x6060, 0x00)  # 运行模式（Modes of operation）
    OD_MODES_OF_OPERATION_DISPLAY = (0x6061, 0x00)  # 运行模式显示（Modes of operation display）
    OD_POSITION_DEMAND_VALUE = (0x6062, 0x00)  # 用户位置指令（Position demand value）
    OD_ACTUAL_POSITION_INTERNAL_UNITS = (0x6063, 0x00)  # 实际位置（内部单位）（Actual position internal units）
    OD_ACTUAL_POSITION_VALUE = (0x6064, 0x00)  # 实际位置（Actual position value）
    OD_POSITION_FOLLOWING_ERROR_WINDOW = (0x6065, 0x00)  # 位置跟随误差窗口（Position following error window）
    OD_POSITION_FOLLOWING_ERROR_TIMEOUT = (0x6066, 0x00)  # 位置跟随误差超时（Position following error timeout）
    # OD_POSITION_WINDOW = (0x6067, 0x00)  # 位置窗口（Position window）
    # OD_POSITION_WINDOW_TIME = (0x6068, 0x00)  # 位置窗口时间（Position window time）
    # OD_VELOCITY_SENSOR_ACTUAL_VALUE = (0x6069, 0x00)  # 速度传感器实际值（Velocity sensor actual value）
    OD_VELOCITY_DEMAND_VALUE = (0x606B, 0x00)  # 速度指令值（Velocity demand value）
    OD_ACTUAL_VELOCITY = (0x606C, 0x00)  # 速度实际值（Actual velocity）
    # OD_VELOCITY_WINDOW = (0x606D, 0x00)  # 速度窗口（Velocity window）
    # OD_VELOCITY_WINDOW_TIME = (0x606E, 0x00)  # 速度窗口时间（Velocity window time）
    # OD_VELOCITY_THRESHOLD = (0x606F, 0x00)  # 速度阈值（Velocity threshold）
    # OD_VELOCITY_THRESHOLD_TIME = (0x6070, 0x00)  # 速度阈值时间（Velocity threshold time）
    OD_TARGET_TORQUE = (0x6071, 0x00)  # 目标扭矩（Target torque）
    OD_MAX_TORQUE = (0x6072, 0x00)  # 最大扭矩（Max torque）
    OD_MAX_CURRENT = (0x6073, 0x00)  # 最大电流（Max current）
    OD_TORQUE_DEMAND_VALUE = (0x6074, 0x00)  # 扭矩需求值（Torque demand value）
    OD_MOTOR_RATED_CURRENT = (0x6075, 0x00)  # 电机额定电流（Motor rated current）
    OD_MOTOR_RATED_TORQUE = (0x6076, 0x00)  # 电机额定扭矩（Motor rated torque）
    OD_TORQUE_ACTUAL_VALUE = (0x6077, 0x00)  # 实际扭矩（Torque actual value）
    # OD_MOTOR_ACTUAL_CUEENT = (0x6078, 0x00)  # 电机实际电流（Motor actual current）
    # OD_DC_LINK_CIRCUIT_VOLTAGE = (0x6079, 0x00)  # 直流链路电压（DC link circuit voltage）
    OD_DC_BUS_VOLTAGE = (0x6079, 0x00)  # 母线电压（DC bus voltage）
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
    OD_POLARITY = (0x607E, 0x00)  # 极性（速度和位置） Polarity (velocity & position) 方向
    OD_MAX_PROFILE_VELOCITY = (0x607F, 0x00)  # 最大轮廓速度（Max profile velocity）
    OD_MAX_MOTOR_SPEED = (0x6080, 0x00)  # 最大电机速度（Max motor speed）
    OD_PROFILE_VELOCITY = (0x6081, 0x00)  # 轮廓速度（Profile velocity）
    OD_END_VELOCITY = (0x6082, 0x00)  # 结束速度（End velocity）
    OD_PROFILE_ACCELERATION = (0x6083, 0x00)  # 轮廓加速度（Profile acceleration）
    OD_PROFILE_DECELERATION = (0x6084, 0x00)  # 轮廓减速度（Profile deceleration）
    OD_QUICK_STOP_DECELERATION = (0x6085, 0x00)  # 急停减速度（Quick stop deceleration）
    # OD_MOTION_PROFILE_TYPE = (0x6086, 0x00)  # 运动轮廓类型（Motion profile type）
    OD_TORQUE_SLOPE = (0x6087, 0x00)  # 扭矩斜坡（Torque slope）
    OD_ENCODER_INCREMENTS = (0x608F, 0x01)  # 编码器分辨率（Encoder Increments）
    OD_MOTOR_REVOLUTIONS = (0x608F, 0x02)  # 电机圈数（Motor Revolutions）
    OD_ELECTRONIC_GEAR_MOLECULE = (0x6091, 0x01)  # 电子齿轮分子（Electronic gear molecule）
    OD_ELECTRONIC_GEAR_DENOMINATOR = (0x6091, 0x02)  # 电子齿轮分母（Electronic gear denominator）
    OD_PULSES_PER_CYCLE = (0x6092, 0x01)  # 一圈脉冲数（Pulses per cycle）
    OD_PHYSICAL_AXIS_TURNS = (0x6092, 0x02)  # 物理轴圈数（Physical axis turns）
    # OD_POSITION_FACTOR = (0x6093, 0x00)  # 位置因子（Position factor）
    # OD_VELOCITY_ENCODER_FACTOR = (0x6094, 0x00)  # 速度编码器系数（Velocity encoder factor）
    # OD_VELOCITY_FACTOR1 = (0x6095, 0x00)  # 速度系数 1（Velocity factor 1）
    # OD_ACCELERATION_FACTOR = (0x6097, 0x00)  # 加速度因子（Acceleration factor）
    OD_HOMING_METHOD = (0x6098, 0x00)  # 回零方式（Homing method）
    OD_HOMING_HIGH_VELOCITY = (0x6099, 0x01)  # 回零高速（Homing high velocity）
    OD_HOMING_LOW_VELOCITY = (0x6099, 0x02)  # 回零低速（Homing low velocity）
    OD_HOMING_ACCELERATION = (0x609A, 0x00)  # 回零加速度（Homing acceleration）
    OD_POSITION_OFFSET = (0x60B0, 0x00)  # 位置偏移值（Position offset） 位置前馈
    OD_VELOCITY_OFFSET = (0x60B1, 0x00)  # 速度偏移值（Velocity offset） 速度前馈（受6080限制）
    OD_TORQUE_OFFSET = (0x60B2, 0x00)  # 扭矩偏移值（Torque offset） 转矩前馈
    OD_PROBE_FUNCTION = (0x60B8, 0x00)  # 探针功能（Probe function）
    OD_PROBE_STATE = (0x60B9, 0x00)  # 探针状态（Probe state）
    OD_PROBE1_RISING_EDGE_CAPTURE_POSITION = (0x60BA, 0x00)  # 探针1上升沿捕获位置（Probe 1 rising edge capture position）
    OD_PROBE1_FALLING_EDGE_CAPTURE_POSITION = (0x60BB, 0x00)  # 探针1下降沿捕获位置（Probe 1 falling edge capture position）
    OD_PROBE2_RISING_EDGE_CAPTURE_POSITION = (0x60BC, 0x00)  # 探针2上升沿捕获位置（Probe 2 rising edge capture position）
    OD_PROBE2_FALLING_EDGE_CAPTURE_POSITION = (0x60BD, 0x00)  # 探针2下降沿捕获位置（Probe 2 falling edge capture position）
    # OD_INTERPOLATED_POSITION_MODE = (0x60C0, 0x00)  # 插补子模式（interpolated position mode）
    # OD_INTERPOLATED_DATA_RECORD = (0x60C1, 0x00)  # 插补数据记录（interpolated data record）
    # OD_INTERPOLATED_TIME_PERIOD = (0X60C2, 0x00)  # 插补周期（interpolated time period）
    OD_INTERPOLATED_TIME_PERIOD = (0X60C2, 0x01)  # 插补周期（interpolated time period）
    OD_INTERPOLATED_TIME_INDEX = (0X60C2, 0x02)  # 插补周期（interpolated time index）
    OD_MAX_ACCELERATION = (0x60C5, 0x00)  # 最大加速度（Max acceleration）
    OD_MAX_DECELERATION = (0x60C6, 0x00)  # 最大减速度（Max deceleration）
    OD_PROBE1_RISING_EDGE_CAPTURE_TIMES = (0x60D5, 0x00)  # 探针1上升沿捕获次数（Probe 1 rising edge capture times）
    OD_PROBE1_FALLING_EDGE_CAPTURE_TIMES = (0x60D6, 0x00)  # 探针1下降沿捕获次数（Probe 1 falling edge capture times）
    OD_PROBE2_RISING_EDGE_CAPTURE_TIMES = (0x60D7, 0x00)  # 探针2上升沿捕获次数（Probe 2 rising edge capture times）
    OD_PROBE2_FALLING_EDGE_CAPTURE_TIMES = (0x60D8, 0x00)  # 探针2下降沿捕获次数（Probe 2 falling edge capture times）
    OD_POSITIVE_TORQUE_LIMIT_VALUE = (0x60E0, 0x00)  # 正扭矩限制（Positive torque limit value）
    OD_NEGATIVE_TORQUE_LIMIT_VALUE = (0x60E1, 0x00)  # 正扭矩限制（Negative torque limit value）
    # OD_POSITION_OPTION_CODE = (0x60F2, 0x00)  # 位置选项代码（Position option code）
    OD_FOLLOWING_ERROR_ACTUAL_VALUE = (0x60F4, 0x00)  # 跟随误差实际值（Following error actual value）
    OD_CONTROL_EFFORT = (0x60FA, 0x00)  # 位置环输出速度（Control Effort）
    OD_MOTOR_POSITION_DEMAND_VALUE = (0x60FC, 0x00)  # 电机位置指令（Position demand value）
    OD_DIGITAL_INPUTS = (0x60FD, 0x00)  # 数字输入（Digital inputs）
    OD_DIGITAL_OUTPUTS_VALID = (0x60FE, 0x01)  # 输出IO有效（Digital outputs）
    OD_DIGITAL_OUTPUTS_ENABLE = (0x60FE, 0x02)  # 输出IO使能（Digital outputs）
    OD_TARGET_VELOCITY = (0x60FF, 0x00)  # 目标速度（Target velocity）
    OD_SUPPORTED_DRIVE_MODES = (0x6502, 0x00)  # 支持伺服运行模式（Supported drive modes）


# /********************************************************************************************************************/
# /******************************************      LeadShine LD2CAN State      ****************************************/
# /********************************************************************************************************************/
class StateLD2CAN7010(object):
    # LeadShine LD2-CAN 7010 Driver Controlword (0x6040) commands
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
    # PP             | new set-point | change set immediately | absolute/relative | reserverd | reserved | reserved
    # PV             | reserverd     | reserverd              | reserverd         | reserverd | reserved | reserved
    # PT             | reserverd     | reserverd              | reserverd         | reserverd | reserved | reserved
    # HM             | homing start  |
    # IP             |                                      not support
    # CSP            |                                      not support
    # CSV            |                                      not support
    # CST            |                                      not support

    CW_OPERATION_ENABLED = 0x000F  # Valid Bit0~3
    CW_SHUTDOWN = 0x0006  # Valid Bit1 and Bit2
    CW_SWITCH_ON = 0x0007  # Valid Bit0~2
    CW_QUICK_STOP = 0x0002  # Valid Bit1
    CW_DISABLE_VOLTAGE = 0x0000  # Invalid all
    CW_SWITCH_ON_DISABLED = 0x0080  # Valid Bit7
    # CW_HALT = 0x0100                     # Valid Bit8

    # LeadShine LD2-CAN 7010 Specific
    # Profile Position Mode
    CW_PP_NEW_SET_POINT = 0x0010  # New set-point in PP operation mode
    CW_PP_CHANGE_SET_IMMEDIATELY = 0x0020  # Change set immediately in PP operation mode
    CW_PP_RELATIVE = 0x0040  # Relative mode in PP operation mode, default Absolute mode
    CW_PP_HALT = 0x0100  # Stop movement with halt option code
    # Profile Velocity Mode
    CW_PV_HALT = 0x0100  # Motion is stopped, driver decelerates
    # Profile Velocity Mode
    CW_PT_HALT = 0x0100  # Motion is stopped, driver decelerates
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

    # LeadShine LD2-CAN 7010 Driver Statusword (0x6041) information (Bit7~15 reserverd)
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

        # LeadShine LD2-CAN 7010 Specific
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

    # Not trasitionable table from The LeadShine LD2-CAN 7010 Device State Machine
    NOT_TRANSITIONTABLE_TABLE = ['START', 'NOT READY TO SWITCH ON',
                                 'FAULT REACTION ACTIVE', 'FAULT']

    # Conditional tansition table from The LeadShine LD2-CAN 7010 Device State Machine
    CONDITIONAL_TRANSITIONTABLE = {'QUICK STOP ACTIVE': 'OPERATION ENABLED'}

    # Automatic tansition table from the LeadShine LD2-CAN 7010 Device State Machine
    AUTOMATIC_TRANSITIONTABLE = [('NOT READY TO SWITCH ON', 'START'),
                                 ('SWITCH ON DISABLED', 'NOT READY TO SWITCH ON'),
                                 ('FAULT', 'QUICK STOP ACTIVE')]  # ('SWITCH ON DISABLED', 'QUICK STOP ACTIVE')]

    # Tansition table from the LeadShine LD2-CAN 7010 Device State Machine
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
        for cond, next_state in StateLD2CAN7010.NEXTSTATE2ANY.items():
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
    # INTERPOLATED_POSITION = 7  # Not supported
    # CYCLIC_SYNCHRONOUS_POSITION = 8  # Not supported
    # CYCLIC_SYNCHRONOUS_VELOCITY = 9  # Not supported
    # CYCLIC_SYNCHRONOUS_TORQUE = 10  # Not supported

    # OPEN_LOOP_SCALAR_MODE = -1  # Not supported
    # OPEN_LOOP_VECTOR_MODE = -2  # Not supported

    CODE2NAME = {
        NO_MODE: 'NO MODE',
        PROFILED_POSITION: 'PROFILED POSITION',
        # VELOCITY: 'VELOCITY',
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
        # 'VELOCITY':                     VELOCITY,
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
        # 'VELOCITY':                     0x0002,
        'PROFILED VELOCITY': 0x0004,
        'PROFILED TORQUE': 0x0008,
        'HOMING': 0x0020,
        # 'INTERPOLATED POSITION':        0x0040,
        # 'CYCLIC SYNCHRONOUS POSITION': 0x0080,
        # 'CYCLIC SYNCHRONOUS VELOCITY': 0x0100,
        # 'CYCLIC SYNCHRONOUS TORQUE': 0x0200,
    }


# /********************************************************************************************************************/
# /***************************************      LeadShine LD2CAN Base Node      ***************************************/
# /********************************************************************************************************************/
class BaseNodeLD2CAN7010(RemoteNode):
    """
        A CANopen LeadShine LD2-CAN 7010 profile slave node.

        :param node_id: Node ID (set to None or 0 if specified by object dictionary)
        :param object_dictionary: Object dictionary as an ODLD2CAN7010.
    """
    TIMEOUT_RESET_FAULT = 1.4  # seconds
    TIMEOUT_SWITCH_OP_MODE = 1.5  # seconds
    TIMEOUT_SWITCH_STATE_SINGLE = 1.4  # seconds
    TIMEOUT_CHECK_TPDO = 1.2  # seconds
    TIMEOUT_HOMING_DEFAULT = 30  # seconds

    def __init__(self, node_id, object_dictionary):
        super(BaseNodeLD2CAN7010, self).__init__(node_id, object_dictionary)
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
            - 'INTERPOLATED POSITION' (Not supported)
            - 'CYCLIC SYNCHRONOUS POSITION' (Not supported)
            - 'CYCLIC SYNCHRONOUS VELOCITY' (Not supported)
            - 'CYCLIC SYNCHRONOUS TORQUE' (Not supported)
            - 'OPEN LOOP SCALAR MODE' (Not supported)
            - 'OPEN LOOP VECTOR MODE' (Not supported)

            :raises TypeError: When setting a mode not advertised as supported by the node.
            :raises RuntimeError: If the switch is not confirmed within the configured timeout.
        """
        (index, subindex) = ODLD2CAN7010.OD_MODES_OF_OPERATION_DISPLAY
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
            - 'VELOCITY' (Not supported)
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
            (index, subindex) = ODLD2CAN7010.OD_MODES_OF_OPERATION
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
        (index, subindex) = ODLD2CAN7010.OD_STATUS_WORD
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
        (index, subindex) = ODLD2CAN7010.OD_STATUS_WORD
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
        (index, subindex) = ODLD2CAN7010.OD_CONTROL_WORD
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
            Manipulate current state of the LeadShine LD2-CAN 7010 State Machine on the node.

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
        for state, mask_val_pair in StateLD2CAN7010.SW_MASK.items():
            bitmask, bits = mask_val_pair
            if self.statusword & bitmask == bits:
                return state
        raise RuntimeError('Unknown machine status.')

    @state.setter
    def state(self, target_state):
        """
            Manipulate current state of the LeadShine LD2-CAN 7010 State Machine on the node.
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
        if target_state in StateLD2CAN7010.NOT_TRANSITIONTABLE_TABLE:
            raise ValueError(
                'Target state %s cannot be entered programmatically' % target_state)
        if target_state in StateLD2CAN7010.CONDITIONAL_TRANSITIONTABLE:
            if current_state != StateLD2CAN7010.CONDITIONAL_TRANSITIONTABLE[target_state]:
                raise ValueError(
                    'Target state %s cannot be entered programmatically '
                    'when current state is not %s' % (target_state, current_state))
        # State switch
        timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
        while True:
            if self.state == target_state \
                    or (self.state, target_state) in StateLD2CAN7010.AUTOMATIC_TRANSITIONTABLE:
                break
            next_state = self._next_state(target_state)
            if next_state is not None:
                if self._change_state(next_state):
                    timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
                    continue
            if time.monotonic() > timeout:
                raise RuntimeError('Timeout when trying to change state (%s, %s)' % (self.state, next_state))
            self.check_statusword()

    def _next_state(self, target_state):
        """
            Next state of the LeadShine LD2-CAN 7010 State Machine on the node base target state and current state.

            :param target_state: Target state

            :return: Next state
        """
        from_state = self.state
        if (from_state, target_state) in StateLD2CAN7010.TRANSITIONTABLE:
            return target_state
        else:
            return StateLD2CAN7010.next_state_indirect(from_state)

    def _change_state(self, target_state):
        """
            Change current to target state of the LeadShine LD2-CAN 7010 State Machine on the node

            :param target_state: Target state

            :return: True or Falce
        """
        try:
            self.controlword = StateLD2CAN7010.TRANSITIONTABLE[(self.state, target_state)]
        except KeyError:
            raise ValueError(
                'Illegal state transition from {f} to {t}'.format(f=self.state, t=target_state))
        timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
        while True:
            if self.state == target_state \
                    or (self.state, target_state) in StateLD2CAN7010.AUTOMATIC_TRANSITIONTABLE:
                break
            if time.monotonic() > timeout:
                return False
            self.check_statusword()
        return True

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def setup_state_machine(self, read_pdos=True):
        """
            Configure the state machine by searching for a TPDO that has the StatusWord mapped.

            :param read_pdos: Upload current PDO configuration from node.

            :raises ValueError:
                If the the node can't find a Statusword configured in any of the TPDOs.

            :return:
        """
        self.__setup_pdos(read_pdos)
        # check controlword_configured
        (index, subindex) = ODLD2CAN7010.OD_CONTROL_WORD
        if index not in self.__rpdo_pointers:  # Controlword
            logger.warning(
                "Controlword not configured in node {0}'s PDOs. Using SDOs can cause slow performance.".format(
                    self.id))
        # check statusword configured
        (index, subindex) = ODLD2CAN7010.OD_STATUS_WORD
        if index not in self.__tpdo_values:  # Statusword
            logger.warning(
                "Statusword not configured in node {0}'s PDOs. Using SDOs can cause slow performance.".format(
                    self.id))
        # check op mode configured
        (index, subindex) = ODLD2CAN7010.OD_MODES_OF_OPERATION
        if index not in self.__rpdo_pointers:  # Operation Mode
            logger.warning(
                "Operation Mode not configured in node {0}'s PDOs. "
                "Using SDOs can cause slow performance.".format(self.id))
        (index, subindex) = ODLD2CAN7010.OD_MODES_OF_OPERATION_DISPLAY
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
            self.controlword = StateLD2CAN7010.CW_DISABLE_VOLTAGE
            # FIXME! The rising edge happens with the transitions toward OPERATION
            # ENABLED below, but until then the loop will always reach the timeout!
            timeout = time.monotonic() + self.TIMEOUT_RESET_FAULT
            while self.is_faulted():
                if time.monotonic() > timeout:
                    break
                self.check_statusword()
            time.sleep(0.1)
            self.state = 'SWITCH ON DISABLED'
            time.sleep(0.2)

    def is_faulted(self):
        """
            Current state is FAULT or not

            :return: True or False
        """
        bitmask, bits = StateLD2CAN7010.SW_MASK['FAULT']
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
            # print("Index %s receive data: %s" % (obj.index, obj.raw))
            self.__tpdo_values[obj.index] = obj.raw
