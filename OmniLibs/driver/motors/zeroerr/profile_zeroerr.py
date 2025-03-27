# -*- coding: utf-8 -*-
#  profile_zeroerr.py
#
#  ~~~~~~~~~~~~
#
#  ZeroErr Driver CAN-Open API base on PCAN-Open DS402
#  Inspired by the canopen BaseNode402
#
#  ~~~~~~~~~~~~
#
#  ------------------------------------------------------------------
#  Author : Nate Huang
#  Last change: 2023-08-03
#
#  Language: Python 3.x
#  ------------------------------------------------------------------
#
import time

from SitePackages import RemoteNode
from SitePackages import SdoCommunicationError

from OmniLibs import logger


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
    DE_OVER_CURRENT = 0x2214  # 电机电流过流(Motor current is over current)
    DE_SUM_OF_THREE_PHASE_CURRENT_EXCEED_LIMIT = 0x2250  # 电机三相电流和超限（Sum of three phase current exceed the limit）
    DE_U_PHASE_OVER_CURRENT = 0x2341  # U 相过流（The U phase over current）
    DE_V_PHASE_OVER_CURRENT = 0x2342  # V 相过流（The V phase over current）
    DE_W_PHASE_OVER_CURRENT = 0x2343  # W 相过流（The W phase over current）
    DE_OVER_VOLTAGE = 0x3210  # 母线电压过压（The bus voltage is overvoltage）
    DE_UNDER_VOLTAGE = 0x3220  # 母线电压欠压（The bus voltage is undervoltage）
    DE_HIGH_TEMPERATURE = 0x4110  # 功率部分温度过高（The temperature of the power component is too high）
    DE_MOTOR_BLOCKED = 0x7121  # 电机堵转（Blocked motor rotation）
    # 负载端单圈编码器读取的数据出错（The data read from the single-turn encoder at the load side is incorrect）
    DE_LOAD_SIDE_ENCODER_DATA_ERROR = 0x7305
    # 电机端单圈编码器读取的数据出错（The data read from the single-turn encoder at the motor side is incorrect）
    DE_MOTOR_SIDE_ENCODER_DATA_ERROR = 0x7306
    DE_BATTERY_WARNING_ERROR = 0x730D  # 电池警告错误（Battery warning error）
    DE_BATTERY_LOW = 0x730F  # 电池电压低（Battery low voltage）
    # 采样的电机端位置误差超限（The position error of the sampled motor end exceeds the limit）
    DE_MOTOR_SIDE_POSITION_ERROR = 0x7311
    # 检测到多圈计数用电池重新接入过，重置负载端编码器清除该报警（The power failure is detected）
    DE_MULTI_TURN_ENCODER_POWER_FAILTURE = 0x7314
    # 采样的负载端位置误差超限（The sampling load position error exceeds the upper limit）
    DE_LOAD_SIDE_POSITION_ERROR = 0x7315
    DE_MOTOR_SIDE_ENCODER_NOT_SUPPORTED = 0x7350  # 电机端编码器类型不支持（Motor side encoder type is not supported）
    DE_MULTI_TURN_POSITION_ERROR = 0x7374  # 多圈位置错误（Multi-turn position error）
    DE_RESET_PIN_ERROR = 0x7377  # 检测到复位引脚的报错信息（Error message for reset pin detected）
    # 负载端单圈编码器启动错误（Error in startup of single-turn encoder at the load side）
    DE_LOAD_SIDE_STARTUP_ERROR = 0x737A
    # 电机端单圈编码器启动错误（Error in startup of single-turn encoder at the motor side）
    DE_MOTOR_SIDE_STARTUP_ERROR = 0x737E
    DE_CAN_HEARTBEAT_ERROR = 0x8130  # CAN 心跳错误（CAN Heartbeat error）
    DE_VELOCITY_ERROR_OVER_LIMIT = 0x8400  # 速度误差超出限制值（The velocity error exceeds the limit value）
    DE_MOTOR_VELOCITY_OVER_LIMIT = 0x8401  # 电机速度过高（Motor velocity exceeds the limit value）
    DE_POSITION_ERROR_OVER_LIMIT = 0x8500  # 位置误差超出限制值（The position error exceeds the limit value）
    DE_MASTER_STATION_OFFLINE = 0xA000  # 主站掉线（The master station goes offline）
    DE_ETHERCAT_INIT_ERROR = 0xF004  # EtherCAT 初始化错误（EtherCAT initialization error）
    DE_STO_IS_ACTIVATED = 0xF005  # STO 功能被激活（The STO function is activated）
    DE_MULTI_TURN_CIRCLE_COUNT_ERROR = 0xF006  # 多圈计数错误（Multi-turn circle count error）
    # 母线电压低于允许的最小供电电压（19V）（The bus voltage is lower than the minimum allowable supply voltage 19V）
    DE_UNDER_LOWER_VOLTAGE_ERROR = 0xF008

    FATAL_ERROR = [DE_OVER_CURRENT,
                   DE_SUM_OF_THREE_PHASE_CURRENT_EXCEED_LIMIT,
                   DE_U_PHASE_OVER_CURRENT,
                   DE_V_PHASE_OVER_CURRENT,
                   DE_W_PHASE_OVER_CURRENT,
                   DE_W_PHASE_OVER_CURRENT,
                   DE_OVER_VOLTAGE,
                   DE_UNDER_VOLTAGE,
                   DE_HIGH_TEMPERATURE,
                   DE_MOTOR_BLOCKED,
                   DE_MULTI_TURN_ENCODER_POWER_FAILTURE,
                   DE_MOTOR_SIDE_ENCODER_NOT_SUPPORTED,
                   DE_MULTI_TURN_POSITION_ERROR,
                   DE_MASTER_STATION_OFFLINE,
                   DE_ETHERCAT_INIT_ERROR,
                   DE_MULTI_TURN_CIRCLE_COUNT_ERROR,
                   DE_UNDER_LOWER_VOLTAGE_ERROR]

    # Message report
    MESSAGE_REPORT = {
        DE_READY_TO_SWITCH_ON: "伺服准备好（Ready to switch on）",
        DE_OVER_CURRENT: "电机电流过流(Motor current is over current)",
        DE_SUM_OF_THREE_PHASE_CURRENT_EXCEED_LIMIT: "电机三相电流和超限（Sum of three phase current exceed the limit）",
        DE_U_PHASE_OVER_CURRENT: "U 相过流（The U phase over current）",
        DE_V_PHASE_OVER_CURRENT: "V 相过流（The V phase over current）",
        DE_W_PHASE_OVER_CURRENT: "W 相过流（The W phase over current）",
        DE_OVER_VOLTAGE: "母线电压过压（The bus voltage is overvoltage）",
        DE_UNDER_VOLTAGE: "母线电压欠压（The bus voltage is undervoltage）",
        DE_HIGH_TEMPERATURE: "功率部分温度过高（The temperature of the power component is too high）",
        DE_MOTOR_BLOCKED: "电机堵转（Blocked motor rotation）",
        DE_LOAD_SIDE_ENCODER_DATA_ERROR: "负载端单圈编码器读取的数据出错"
                                         "（The data read from the single-turn encoder at the load side is incorrect）",
        DE_MOTOR_SIDE_ENCODER_DATA_ERROR: "电机端单圈编码器读取的数据出错"
                                          "（The data read from the single-turn encoder at the motor side is incorrect）",
        DE_BATTERY_WARNING_ERROR: "电池警告错误（Battery warning error）",
        DE_BATTERY_LOW: "电池电压低（Battery low voltage）",
        DE_MOTOR_SIDE_POSITION_ERROR: "采样的电机端位置误差超限"
                                      "（The position error of the sampled motor end exceeds the limit）",
        DE_MULTI_TURN_ENCODER_POWER_FAILTURE: "检测到多圈计数用电池重新接入过，重置负载端编码器清除该报警"
                                              "（The power failure is detected）",
        DE_LOAD_SIDE_POSITION_ERROR: "采样的负载端位置误差超限（The sampling load position error exceeds the upper limit）",
        DE_MOTOR_SIDE_ENCODER_NOT_SUPPORTED: "电机端编码器类型不支持（Motor side encoder type is not supported）",
        DE_MULTI_TURN_POSITION_ERROR: "多圈位置错误（Multi-turn position error）",
        DE_RESET_PIN_ERROR: "检测到复位引脚的报错信息（Error message for reset pin detected）",
        DE_LOAD_SIDE_STARTUP_ERROR: "负载端单圈编码器启动错误（Error in startup of single-turn encoder at the load side）",
        DE_MOTOR_SIDE_STARTUP_ERROR: "电机端单圈编码器启动错误（Error in startup of single-turn encoder at the motor side）",
        DE_CAN_HEARTBEAT_ERROR: "CAN 心跳错误（CAN Heartbeat error）",
        DE_VELOCITY_ERROR_OVER_LIMIT: "速度误差超出限制值（The velocity error exceeds the limit value）",
        DE_MOTOR_VELOCITY_OVER_LIMIT: "电机速度过高（Motor velocity exceeds the limit value）",
        DE_POSITION_ERROR_OVER_LIMIT: "位置误差超出限制值（The position error exceeds the limit value）",
        DE_MASTER_STATION_OFFLINE: "主站掉线（The master station goes offline）",
        DE_ETHERCAT_INIT_ERROR: "EtherCAT 初始化错误（EtherCAT initialization error）",
        DE_STO_IS_ACTIVATED: "STO 功能被激活（The STO function is activated）",
        DE_MULTI_TURN_CIRCLE_COUNT_ERROR: "多圈计数错误（Multi-turn circle count error）",
        DE_UNDER_LOWER_VOLTAGE_ERROR: "母线电压低于允许的最小供电电压（19V）"
                                      "（The bus voltage is lower than the minimum allowable supply voltage 19V）"
    }


# /********************************************************************************************************************/
# /****************************************      ZeroErr Object Dictionary      ***************************************/
# /********************************************************************************************************************/
class ODZeroErr(object):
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

    # Manufacturer Specific Profile Area
    # 堵转参数设置（Locked-rotor parameter set）-电机堵转电流（Motor locked-rotor current）
    OD_LOCKEDROTOR_PARAMETER_CURRENT = (0x200A, 0x01)
    # 堵转参数设置（Locked-rotor parameter set）-电机堵转时间（Motor locked-rotor time）
    OD_LOCKEDROTOR_PARAMETER_TIME = (0x200A, 0x02)
    # 堵转参数设置（Locked-rotor parameter set）-电机堵转速度（Motor locked-rotor speed）
    OD_LOCKEDROTOR_PARAMETER_SPEED = (0x200A, 0x02)
    OD_LOADSIDE_ENCODER_POSITION = (0x20A0, 0x00)  # 负载端编码器位置（Load-side encoder position）
    OD_ANALOG_INPUT = (0x2205, 0x00)  # 模拟输入（Analog input）
    OD_MOTOR_ENCODER_POSITION = (0x2240, 0x00)  # 电机编码器位置（Motor encoder position）
    OD_DUAL_ENCODER_DIFFERENCE_VALUE = (0x2241, 0x00)  # 双编码器差值（Dual encoder difference value）
    OD_RESET_LOAD_SIDE_ENCODER = (0x2242, 0x00)  # 重置负载端编码器（Reset load side encoder）
    OD_DRIVE_TEMPERATURE = (0x22A2, 0x00)  # 驱动温度（Drive temperature）
    OD_CURRENT_LOOP_PARAMETER_GAIN = (0x2380, 0x01)  # 电流环参数（Current loop parameter）-电流环增益（Current loop gain）
    # 电流环参数（Current loop parameter）-电流环积分（Current loop integral）
    OD_CURRENT_LOOP_PARAMETER_INTEGRAL = (0x2380, 0x02)
    # 速度环参数（Velocity loop parameter）-速度环增益（Velocity loop gain）
    OD_VELOCITY_LOOP_PARAMETER_GAIN = (0x2381, 0x01)
    # 速度环参数（Velocity loop parameter）-速度环积分（Velocity loop integral）
    OD_VELOCITY_LOOP_PARAMETER_INTEGRAL = (0x2381, 0x02)
    OD_POSITION_LOOP_PARAMETER_GAIN = (0x2382, 0x01)  # 位置环增益（Position loop gain）
    OD_PREPARE_DOWNLOAD = (0x2420, 0x00)  # 准备下载（Prepare download）
    OD_HARDWARE_VERSION_NUMBER = (0x2421, 0x00)  # 硬件版本号（Hardware version number）
    OD_FIRMWARE_VERSION_NUMBER = (0x2422, 0x00)  # 伺服固件版本号（Firmware version number）
    OD_FIRMWARE_LENGTH = (0x2423, 0x00)  # 固件长度（Firmware length）
    OD_MAX_INTEGRAL = (0x3000, 0x00)  # 积分上限（Max integral）
    OD_VELOCITY_OFFSET_SWITCH = (0x3B59, 0x00)  # 速度偏移开关（Velocity offset switch）
    OD_VELOCITY_FOLLOWING_ERROR_WINDOW = (0x3B60, 0x00)  # 速度跟随误差窗口（Velocity following error window）
    OD_SOFT_VELOCITY_FOLLOWING_ERROR_WINDOW = (0x3B61, 0x00)  # 软速度跟随误差窗口（Soft velocity following error window）
    OD_SOFT_POSIITON_FOLLOWING_ERROR_WINDOW = (0x3B62, 0x00)  # 软位置跟随误差窗口（Soft position following error window）
    OD_FILTER_WINDOW_VALUE = (0x3B64, 0x00)  # 滤波器 1： 滤波窗口值（Filter 1： Filter window value）
    # 软堵转参数设置（Soft motor locked-rotor parameter set）-软堵转电流（Soft motor locked-rotor current）
    OD_SOFT_MOTOR_LOCKEDROTOR_PARAMETER_CURRENT = (0x3B67, 0x01)
    # 软堵转参数设置（Soft motor locked-rotor parameter set）-软堵转电流（Soft motor locked-rotor time）
    OD_SOFT_MOTOR_LOCKEDROTOR_PARAMETER_TIME = (0x3B67, 0x02)
    # 软堵转参数设置（Soft motor locked-rotor parameter set）-软堵转速度（Soft motor locked-rotor velocity）
    OD_SOFT_MOTOR_LOCKEDROTOR_PARAMETER_VELOCITY = (0x3B67, 0x03)
    OD_WARNING_CODE = (0x3B68, 0x00)  # 警告代码（Warning code）
    OD_TORQUE_SENSOR = (0x3B69, 0x00)  # 扭矩传感器值（Torque sensor）
    OD_TORQUE_SENSOR_RATIO = (0x3B6A, 0x00)  # 扭矩传感器比率（Torque sensor ratio）
    OD_QUICK_STOP_OPTION_CODE = (0x605A, 0x00)  # 快速停止选项代码（Quick stop option code）
    OD_TORQUE_MODE_MAX_VELOCITY_LIMIT = (0x3B6B, 0x00)  # 扭矩模式最大速度限制（Torque mode maximum velocity limit）
    # 速度前馈滤波系数（Feedforward filter coefficient of velocity）
    OD_FEEDFORWARD_FILTER_COEFFICIENT_OF_VELOCITY = (0x3B6C, 0x00)
    OD_RELEASE_BRAKE = (0x4602, 0x00)  # 释放刹车（Release brake）

    # Standardised Device Profile Area
    OD_ERROR_CODE = (0x603F, 0x00)  # 错误代码（Error code）
    OD_CONTROL_WORD = (0x6040, 0x00)  # 控制字（Control word）
    OD_STATUS_WORD = (0x6041, 0x00)  # 状态字（Status word）
    OD_SHUTDOWN_OPTION_CODE = (0x605B, 0x00)  # 关机代码（Shutdown option code）
    OD_DISABLE_OPERATION_OPTION_CODE = (0x605C, 0x00)  # 禁用操作选项代码（Disable operation option code）
    OD_HALT_OPTION_CODE = (0x605D, 0x00)  # 停止选项代码（Halt option code）
    OD_FAULT_REACTION_OPTION_CODE = (0x605E, 0x00)  # 故障反应选项代码（Fault reaction option code）
    OD_MODES_OF_OPERATION = (0x6060, 0x00)  # 运行模式（Modes of operation）
    OD_MODES_OF_OPERATION_DISPLAY = (0x6061, 0x00)  # 运行模式显示（Modes of operation display）
    OD_POSITION_DEMAND_VALUE = (0x6062, 0x00)  # 用户位置指令（Position demand value）
    OD_ACTUAL_POSITION_INTERNAL_UNITS = (0x6063, 0x00)  # 实际位置（内部单位）（Actual position internal units）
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
    OD_DC_LINK_CIRCUIT_VOLTAGE = (0x6079, 0x00)  # 直流链路电压（DC link circuit voltage）
    OD_TARGET_POSITION = (0x607A, 0x00)  # 目标位置（Target position）
    # 位置范围限制（Position range limit）-最小位置范围限制（Min position range limit）
    OD_POSITION_RANGE_LIMIT_MIN = (0x607B, 0x01)
    # 位置范围限制（Position range limit）-最大位置范围限制（Max position range limit）
    OD_POSITION_RANGE_LIMIT_MAX = (0x607B, 0x02)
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
    OD_MOTION_PROFILE_TYPE = (0x6086, 0x00)  # 运动轮廓类型（Motion profile type）
    OD_TORQUE_SLOPE = (0x6087, 0x00)  # 扭矩斜坡（Torque slope）
    OD_POSITION_FACTOR = (0x6093, 0x00)  # 位置因子（Position factor）
    OD_VELOCITY_ENCODER_FACTOR = (0x6094, 0x00)  # 速度编码器系数（Velocity encoder factor）
    OD_VELOCITY_FACTOR1 = (0x6095, 0x00)  # 速度系数 1（Velocity factor 1）
    OD_ACCELERATION_FACTOR = (0x6097, 0x00)  # 加速度因子（Acceleration factor）
    OD_HOMING_METHOD = (0x6098, 0x00)  # 回零方式（Homing method）
    OD_HOMING_VELOCITY = (0x6099, 0x00)  # 回零速度（Homing velocity）
    OD_HOMING_ACCELERATION = (0x609A, 0x00)  # 回零加速度（Homing acceleration）
    OD_POSITION_OFFSET = (0x60B0, 0x00)  # 位置偏移值（Position offset）
    OD_VELOCITY_OFFSET = (0x60B1, 0x00)  # 速度偏移值（Velocity offset）
    OD_TORQUE_OFFSET = (0x60B2, 0x00)  # 扭矩偏移值（Torque offset）
    OD_INTERPOLATED_POSITION_MODE = (0x60C0, 0x00)  # 插补子模式（interpolated position mode）
    OD_INTERPOLATED_DATA_RECORD = (0x60C1, 0x00)  # 插补数据记录（interpolated data record）
    OD_INTERPOLATED_TIME_PERIOD = (0X60C2, 0x00)  # 插补周期（interpolated time period）
    OD_MAX_ACCELERATION = (0x60C5, 0x00)  # 最大加速度（Max acceleration）
    OD_MAX_DECELERATION = (0x60C6, 0x00)  # 最大减速度（Max deceleration）
    OD_POSITIVE_TORQUE_LIMIT_VALUE = (0x60E0, 0x00)  # 正扭矩限制（Positive torque limit value）
    OD_NEGATIVE_TORQUE_LIMIT_VALUE = (0x60E1, 0x00)  # 正扭矩限制（Negative torque limit value）
    OD_POSITION_OPTION_CODE = (0x60F2, 0x00)  # 位置选项代码（Position option code）
    OD_FOLLOWING_ERROR_ACTUAL_VALUE = (0x60F4, 0x00)  # 跟随误差实际值（Following error actual value）
    OD_MOTOR_POSITION_DEMAND_VALUE = (0x60FC, 0x00)  # 电机位置指令（Position demand value）
    OD_DIGITAL_INPUTS = (0x60FD, 0x00)  # 数字输入（Digital inputs）
    OD_DIGITAL_OUTPUTS = (0x60FE, 0x00)  # 数字输出（Digital outputs）
    OD_TARGET_VELOCITY = (0x60FF, 0x00)  # 目标速度（Target velocity）
    OD_SUPPORTED_DRIVE_MODES = (0x6502, 0x00)  # 支持伺服运行模式（Supported drive modes）


# /********************************************************************************************************************/
# /**********************************************      ZeroErr State      *********************************************/
# /********************************************************************************************************************/
class StateZeroErr(object):
    # ZeroErr Driver Controlword (0x6040) commands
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
    # HM             |                                      not support
    # IP             |                                      not support
    # CSP            | reserverd     | reserverd              | reserverd         | reserverd | reserved | reserved
    # CSV            | reserverd     | reserverd              | reserverd         | reserverd | reserved | reserved
    # CST            | reserverd     | reserverd              | reserverd         | reserverd | reserved | reserved

    CW_OPERATION_ENABLED = 0x000F  # Valid Bit0~3
    CW_SHUTDOWN = 0x0006  # Valid Bit1 and Bit2
    CW_SWITCH_ON = 0x0007  # Valid Bit0~2
    CW_QUICK_STOP = 0x0002  # Valid Bit1
    CW_DISABLE_VOLTAGE = 0x0000  # Invalid all
    CW_SWITCH_ON_DISABLED = 0x0080  # Valid Bit7
    # CW_HALT = 0x0100                     # Valid Bit8

    # ZeroErr Specific
    # Profile Position Mode
    CW_PP_NEW_SET_POINT = 0x0010  # New set-point in PP operation mode
    CW_PP_CHANGE_SET_IMMEDIATELY = 0x0020  # Change set immediately in PP operation mode
    CW_PP_RELATIVE = 0x0040  # Relative mode in PP operation mode, default Absolute mode, Relative mode not support
    CW_PP_HALT = 0x100  # Stop movement with halt option code
    # Profile Velocity Mode
    CW_PV_HALT = 0x100  # Motion is stopped, driver decelerates
    # Profile Velocity Mode
    CW_PT_HALT = 0x100  # Motion is stopped, driver decelerates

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

    # ZeroErr Driver Statusword (0x6041) information (Bit7~15 reserverd)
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

        # ZeroErr Specific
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

    # Not trasitionable table from The ZeroErr Device State Machine
    NOT_TRANSITIONTABLE_TABLE = ['START', 'NOT READY TO SWITCH ON',
                                 'FAULT REACTION ACTIVE', 'FAULT']

    # Conditional tansition table from The ZeroErr Device State Machine
    CONDITIONAL_TRANSITIONTABLE = {'QUICK STOP ACTIVE': 'OPERATION ENABLED'}

    # Automatic tansition table from the ZeroErr Device State Machine
    AUTOMATIC_TRANSITIONTABLE = [('NOT READY TO SWITCH ON', 'START'),
                                 ('SWITCH ON DISABLED', 'NOT READY TO SWITCH ON'),
                                 ('FAULT', 'QUICK STOP ACTIVE'),
                                 ('SWITCH ON DISABLED', 'QUICK STOP ACTIVE')]

    # Tansition table from the ZeroErr Device State Machine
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
        for cond, next_state in StateZeroErr.NEXTSTATE2ANY.items():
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
    # HOMING = 6  # Not supported
    # INTERPOLATED_POSITION = 7  # Not supported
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
        # HOMING: 'HOMING',
        # INTERPOLATED_POSITION: 'INTERPOLATED POSITION',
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
        # 'HOMING':                       HOMING,
        # 'INTERPOLATED POSITION':        INTERPOLATED_POSITION,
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
        # 'HOMING':                       0x0020,
        # 'INTERPOLATED POSITION':        0x0040,
        'CYCLIC SYNCHRONOUS POSITION': 0x0080,
        'CYCLIC SYNCHRONOUS VELOCITY': 0x0100,
        'CYCLIC SYNCHRONOUS TORQUE': 0x0200,
    }


# /********************************************************************************************************************/
# /*******************************************      ZeroErr Base Node      ********************************************/
# /********************************************************************************************************************/
class BaseNodeZeroErr(RemoteNode):
    """
        A CANopen ZeroErr profile slave node.

        :param node_id: Node ID (set to None or 0 if specified by object dictionary)
        :param object_dictionary: Object dictionary as an ODZeroErr.
    """
    TIMEOUT_RESET_FAULT = 1.4  # seconds
    TIMEOUT_SWITCH_OP_MODE = 1.5  # seconds
    TIMEOUT_SWITCH_STATE_SINGLE = 1.4  # seconds
    TIMEOUT_CHECK_TPDO = 1.2  # seconds
    TIMEOUT_HOMING_DEFAULT = 30  # seconds

    def __init__(self, node_id, object_dictionary):
        super(BaseNodeZeroErr, self).__init__(node_id, object_dictionary)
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
            - 'HOMING' (Not supported)
            - 'INTERPOLATED POSITION' (Not supported)
            - 'CYCLIC SYNCHRONOUS POSITION'
            - 'CYCLIC SYNCHRONOUS VELOCITY'
            - 'CYCLIC SYNCHRONOUS TORQUE'
            - 'OPEN LOOP SCALAR MODE' (Not supported)
            - 'OPEN LOOP VECTOR MODE' (Not supported)

            :raises TypeError: When setting a mode not advertised as supported by the node.
            :raises RuntimeError: If the switch is not confirmed within the configured timeout.
        """
        (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION_DISPLAY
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
            - 'HOMING' (Not supported)
            - 'INTERPOLATED POSITION' (Not supported)
            - 'CYCLIC SYNCHRONOUS POSITION'
            - 'CYCLIC SYNCHRONOUS VELOCITY'
            - 'CYCLIC SYNCHRONOUS TORQUE'
            - 'OPEN LOOP SCALAR MODE' (Not supported)
            - 'OPEN LOOP VECTOR MODE' (Not supported)
        """
        try:
            (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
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
        (index, subindex) = ODZeroErr.OD_STATUS_WORD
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
        (index, subindex) = ODZeroErr.OD_STATUS_WORD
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
        (index, subindex) = ODZeroErr.OD_CONTROL_WORD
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
            Manipulate current state of the ZeroErr State Machine on the node.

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
        for state, mask_val_pair in StateZeroErr.SW_MASK.items():
            bitmask, bits = mask_val_pair
            if self.statusword & bitmask == bits:
                return state
        raise RuntimeError('Unknown machine status.')

    @state.setter
    def state(self, target_state):
        """
            Manipulate current state of the ZeroErr State Machine on the node.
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
        if target_state in StateZeroErr.NOT_TRANSITIONTABLE_TABLE:
            raise ValueError(
                'Target state %s cannot be entered programmatically' % target_state)
        if target_state in StateZeroErr.CONDITIONAL_TRANSITIONTABLE:
            if current_state != StateZeroErr.CONDITIONAL_TRANSITIONTABLE[target_state]:
                raise ValueError(
                    'Target state %s cannot be entered programmatically '
                    'when current state is not %s' % (target_state, current_state))
        # State switch
        timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
        while True:
            if self.state == target_state \
                    or (self.state, target_state) in StateZeroErr.AUTOMATIC_TRANSITIONTABLE:
                break
            next_state = self._next_state(target_state)
            if next_state is not None:
                if self._change_state(next_state):
                    timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
                    continue
            if time.monotonic() > timeout:
                raise RuntimeError('Timeout when trying to change state(%s, %s)' % (self.state, target_state))
            self.check_statusword()

    def _next_state(self, target_state):
        """
            Next state of the ZeroErr State Machine on the node base target state and current state.

            :param target_state: Target state

            :return: Next state
        """
        from_state = self.state
        if (from_state, target_state) in StateZeroErr.TRANSITIONTABLE:
            return target_state
        else:
            return StateZeroErr.next_state_indirect(from_state)

    def _change_state(self, target_state):
        """
            Change current to target state of the ZeroErr State Machine on the node

            :param target_state: Target state

            :return: True or Falce
        """
        try:
            self.controlword = StateZeroErr.TRANSITIONTABLE[(self.state, target_state)]
        except KeyError:
            raise ValueError(
                'Illegal state transition from {f} to {t}'.format(f=self.state, t=target_state))
        timeout = time.monotonic() + self.TIMEOUT_SWITCH_STATE_SINGLE
        while True:
            if self.state == target_state \
                    or (self.state, target_state) in StateZeroErr.AUTOMATIC_TRANSITIONTABLE:
                break
            if time.monotonic() > timeout:
                return False
            self.check_statusword()
        return True

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def setup_ZeroErr_state_machine(self, read_pdos=True):
        """
            Configure the state machine by searching for a TPDO that has the StatusWord mapped.

            :param read_pdos: Upload current PDO configuration from node.

            :raises ValueError:
                If the the node can't find a Statusword configured in any of the TPDOs.

            :return:
        """
        self.__setup_pdos(read_pdos)
        # check controlword_configured
        (index, subindex) = ODZeroErr.OD_CONTROL_WORD
        if index not in self.__rpdo_pointers:  # Controlword
            logger.warning(
                "Controlword not configured in node {0}'s PDOs. Using SDOs can cause slow performance.".format(
                    self.id))
        # check statusword configured
        (index, subindex) = ODZeroErr.OD_STATUS_WORD
        if index not in self.__tpdo_values:  # Statusword
            logger.warning(
                "Statusword not configured in node {0}'s PDOs. Using SDOs can cause slow performance.".format(
                    self.id))
        # check op mode configured
        (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
        if index not in self.__rpdo_pointers:  # Operation Mode
            logger.warning(
                "Operation Mode not configured in node {0}'s PDOs. "
                "Using SDOs can cause slow performance.".format(self.id))
        (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION_DISPLAY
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
            self.controlword = StateZeroErr.CW_DISABLE_VOLTAGE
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
        bitmask, bits = StateZeroErr.SW_MASK['FAULT']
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
