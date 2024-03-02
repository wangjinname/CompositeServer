# -*- coding: utf-8 -*-
# 错误代码
ERROR_FPGA_COMMUNICATION_ERROR = 0x0090                             # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR1 = 0x0091                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR2 = 0x0092                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR3 = 0x0093                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR4 = 0x0094                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR5 = 0x0095                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR6 = 0x0096                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR7 = 0x0097                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR8 = 0x0098                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR9 = 0x0099                            # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR10 = 0x009A                           # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR11 = 0x009B                           # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR12 = 0x009C                           # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR13 = 0x009D                           # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR14 = 0x009E                           # 与 FPGA 通讯错误
ERROR_FPGA_COMMUNICATION_ERROR15 = 0x009F                           # 与 FPGA 通讯错误
CIRCUIT_CURRENT_DETECTION_ERROR = 0x00A0                            # 电流检测回路错误
CIRCUIT_CURRENT_DETECTION_ERROR1 = 0x00A1                           # 电流检测回路错误
ANALOG_INPUT_ERROR = 0x00A2                                         # 模拟量AI1输入回路错误
MOTOR_POWER_CABLE_NOT_CONNECTED = 0x00A3                            # UVW动力线或内部绕组断线
ANALOG_INPUT3_ERROR = 0x00A4                                        # 模拟量AI3输入回路错误
DC_BUS_ERROR = 0x00A5                                               # 直流母线回路错误
TEMPERATURE_MEASURING_ERROR = 0x00A6                                # 温度检测回路错误
CONTROL_CIRCUIT_POWER_SUPPLY_VOLTAGE_TOO_LOW = 0x00B0               # 控制电源电压过低
CONTROL_CIRCUIT_POWER_SUPPLY_VOLTAGE_TOO_HIGH = 0x00B1              # 控制电源电压过高
DC_BUS_OVERVOLTAGE = 0x00C1                                         # 直流母线电压过高
DC_BUS_UNDERVOLTAGE = 0x00D0                                        # 直流母线电压过低
SINGLE_PHASING_OF_MAIN_POWER_SUPPLY = 0x00D1                        # 主电输入电压缺相
NO_MAIN_POWER_SUPPLY_DETECTED = 0x00D2                              # 主电输入断开
OVERCURRENT = 0x00E0                                                # 过电流
INTELLIGENT_POWER_MODULE_OVERCURRENT = 0x00E1                       # 智能功率模块 (IPM) 过流
POWER_OUTPUT_TO_MOTOR_SHORTED_TO_GROUND = 0x00E2                    # UVW 与 PE 短路
PHASE_OVERCURRENT = 0x00E4                                          # 相电流过流
DRIVER_OVERHEATED = 0x00F0                                          # 驱动器过热
MOTOR_OVERLOADED = 0x0100                                           # 电机过载
DRIVER_OVERLOADED = 0x0101                                          # 驱动器过载
MOTOR_ROTOR_BLOCKED = 0x0102                                        # 电机堵转
RELAY_FAILURE = 0x0110                                              # 继电器故障
FAN_FAILURE = 0x0111                                                # 风扇故障
REGENERATIVE_RESISTOR_OVERVOLTAGE = 0x0120                          # 电阻泄放回路过载
HOLDING_BRAKE_ERROR = 0x0121                                        # 制动故障
REGENERATIVE_RESISTOR_VALUE_TOO_LOW = 0x0122                        # 泄放电阻过小
ENCODER_DISCONNECTED = 0x0150                                       # 编码器断线
ENCODER_COMMUNICATION_ERROR = 0x0151                                # 编码器通信错误
ENCODER_INITIAL_POSITION_ERROR = 0x0152                             # 编码器初始化位置错误
MULTITURN_ENCODER_ERROR = 0x0153                                    # 多圈编码器电池故障
ENCODER_PARAMETER_SETTINGS_ERROR = 0x0154                           # 编码器参数下载故障
ENCODER_DATA_OVERFLOW = 0x0155                                      # 多圈数据跳变故障
ENCODER_OVERHEATED = 0x0156                                         # 编码器过热
ENCODER_COUNTER_ERROR = 0x0157                                      # 多圈编码器多圈数据计数溢出故障
ENCODER_DATA_ERROR = 0x0170                                         # 编码器数据出错
ENCODER_PARAMETER_INITIALIZATION_ERROR = 0x0171                     # 电机编码器参数读取错误
EXCESSIVE_POSITION_DEVIATION = 0x0180                               # 位置误差过大错误
EXCESSIVE_VELOCITY_DEVIATION = 0x0181                               # 速度误差过大错误
MOTOR_VIBRATION_TOO_STRONG = 0x0190                                 # 振动过大
EXCESSIVE_HYBRID_POSITION_DEVIATION = 0x0191                        # 混合位置偏差过大（全闭环）
OVERSPEED = 0x01A0                                                  # 电机超速
VELOCITY_OUT_OF_CONTROL = 0x01A1                                    # 速度失控飞车
SECOND_ENCODER_OVERSPEED = 0x01A2                                   # 第二编码器超速
BUS_INPUT_SIGNAL_DITHERING = 0x01B0                                 # 输入脉冲格式不对或超频
INCORRECT_ELECTRONIC_GEAR_RATIO = 0x01B1                            # 电子齿轮比设置超限
ENCODER_SINGLE_LOOP_DATA_OVERFLOW = 0x01B2                          # 编码器单圈数据溢出
EXTERNAL_ENCODER_FREQUENCY_DIVIDER_PARAMETER_ERROR = 0x01B3         # 外部编码器分频参数错误
TWO_STO_FAULTS = 0x01C0                                             # 两路 STO 故障
FIRST_STO_FAULTS = 0x01C1                                           # 第一路 STO 故障
SECOND_STO_FAULTS = 0x01C2                                          # 第二路 STO 故障
STO_POWER_SUPPLY_3_3V_ABNORMAL = 0x01C3                             # STO 电源 3.3V 异常
STO_POWER_SUPPLY_5V_ABNORMAL = 0x01C4                               # STO 电源 5.0V 异常
STO_INTERNAL_OPTOCOUPLER_AND_INVERTER_FAULT = 0x01C5                # STO 内部光耦、反相器故障
STO_INTERNAL_OPTOCOUPLER_AND_INVERTER_FAULT1 = 0x01C6               # STO 内部光耦、反相器故障
STO_INTERNAL_OPTOCOUPLER_AND_INVERTER_FAULT2 = 0x01C7               # STO 内部光耦、反相器故障
STO_INTERNAL_OPTOCOUPLER_AND_INVERTER_FAULT3 = 0x01C8               # STO 内部光耦、反相器故障
IO_INPUT_INTERFACE_ASSIGNMENT_ERROR = 0x0210                        # I/O 输入端口功能分配重复
IO_INPUT_INTERFACE_FUNCTION_ASSIGNMENT_ERROR = 0x0211               # I/O 输入端口功能设定错误
IO_OUTPUT_INTERFACE_FUNCTION_ASSIGNMENT_ERROR = 0x0212              # I/O 输出端口功能设定错误
CRC_CORRECTION_DURING_EEPROM_PARAMETER_SAVING = 0x0240              # EEPROM 参数保存时 CRC 校验错误
GANTRY_DEVIATION_ERROR = 0x0250                                     # 龙门误差错误
GANTRY_COMMUNICATION_ERROR = 0x0251                                 # 龙门通讯错误
SLAVE_AXIS_NOT_ENABLED = 0x0252                                     # 从轴未使能
EXCESSIVE_DEVIATION_OF_GANTRY_SYNCHRONOUS_TORQUE = 0x0253           # 龙门同步转矩偏差过大
GANTRY_SYNCHRONIZATION_MODE_IN_NON_POSITION_CONTROL_MODE = 0x0254   # 龙门同步模式处于非位置控制模式
GANTRY_ALIGNMENT_FAILED = 0x0255                                    # 龙门对齐失败
POSITION_LIMIT_TRIGGERED_UNDER_NON_HOMING_MODE = 0x0260             # 非回零模式下正 / 负限位输入有效
ANALOG_1_INPUT_OVERRUN_LIMIT = 0x0270                               # 模拟量 1 输入超出范围
ANALOG_2_INPUT_OVERRUN_LIMIT = 0x0271                               # 模拟量 2 输入超出范围
ANALOG_3_INPUT_OVERRUN_LIMIT = 0x0272                               # 模拟量 3 输入超出范围
FREQUENCY_DIVISION_OUTPUT_PULSE_FREQUENCY_TOO_HIGH = 0x0280         # 分频输出脉冲频率过高
CONTROL_MODE_NOT_MATCH_UNDER_FULL_CLOSED_LOOP_MODE = 0x0290         # 全闭环模式下控制模式不匹配
ENCODER_MODE_NOT_MATCH_UNDER_FULL_CLOSED_LOOP_MODE = 0x0291         # 全闭环模式下编码器模式不匹配
EXTERNAL_ABZ_ENCODER_DISCONNECTED = 0x0550                          # 外部 ABZ 编码器断线
EXTERNAL_ABZ_ENCODER_A_PHASE_DISCONNECTED = 0x0551                  # 外部 ABZ 编码器 A 相断线
EXTERNAL_ABZ_ENCODER_B_PHASE_DISCONNECTED = 0x0552                  # 外部 ABZ 编码器 B 相断线
EXTERNAL_ABZ_ENCODER_Z_PHASE_DISCONNECTED = 0x0553                  # 外部 ABZ 编码器 Z 相断线
FORCED_ALARM_INPUT_VALID = 0x0570                                   # 强制报警输入
MOTOR_MODEL_DETECTION_ERROR = 0x05F0                                # 电机型号设置错误
DRIVER_POWER_MODULE_DETECTION_ERROR = 0x05F1                        # 驱动器功率段识别错误
MAIN_LOOP_INTERRUPTED_TIMEOUT = 0x0600                              # 主中断超时
VELOCITY_LOOP_INTERRUPTED_TIMEOUT = 0x0601                          # 速度环中断超时
ENCRYPTION_ERROR = 0x0700                                           # 加密出错
HOMING_ERROR = 0x0890                                               # 加密出错
EXTERNAL_ENCODER_PARAMETER_INITIALIZATION_ERROR = 0x0920            # 外部编码器参数初始化错误

# 控制模式
CONTROL_MODE_POSITION = 0x00
CONTROL_MODE_VELOCITY = 0x01
CONTROL_MODE_TORQUE = 0x02
CONTROL_MODE_POSITION_VELOCITY = 0x03
CONTROL_MODE_POSITION_TORQUE = 0x04
CONTROL_MODE_VELOCITY_TORQUE = 0x05
CONTROL_MODE_PR = 0x06

# 辅助功能 控制字
AUXILIARY_FUNCTION_RESET_CURRENT_ERROR = 0x1111         # 复位当前报警
AUXILIARY_FUNCTION_RESET_ERROR = 0x1122                 # 复位历史报警
AUXILIARY_FUNCTION_SAVE_TO_EEPROM = 0x2211              # 保存所有参数到 EEPROM
AUXILIARY_FUNCTION_INITIALIZE = 0x2222                  # 参数初始化（不含电机参数）
AUXILIARY_FUNCTION_RESTORE_FACTORY_SETTINGS = 0x2233    # 所有参数恢复到出厂值
AUXILIARY_FUNCTION_SAVE_MAPPING_TO_EEPROM = 0x2244      # 保持所有映射参数进 EEPROM
AUXILIARY_FUNCTION_ANALOG_QUANTITY_2_SELF_LEARNING_ZERO_POINT = 0x3322    # 模拟量2自学习零点
AUXILIARY_FUNCTION_ANALOG_QUANTITY_3_SELF_LEARNING_ZERO_POINT = 0x3333    # 模拟量3自学习零点
AUXILIARY_FUNCTION_JOG_P = 0x4001                       # JOG_P（50ms 发一次）
AUXILIARY_FUNCTION_JOG_N = 0x4002                       # JOG_N（50ms 发一次）
AUXILIARY_FUNCTION_ENCODER_AUTOMATIC_ZEROING = 0x4411   # 编码器自动较零
AUXILIARY_FUNCTION_RESET = 0x6666   # 软件复位

# 读取
CONTROL_OPERATION_READ_PATH0_DEFAULT = 0x0000               # 表示0段路径定位完成
CONTROL_OPERATION_READ_PATH1_DEFAULT = 0x0001               # 表示1段路径定位完成
CONTROL_OPERATION_READ_PATH2_DEFAULT = 0x0002               # 表示2段路径定位完成
CONTROL_OPERATION_READ_PATH3_DEFAULT = 0x0003               # 表示3段路径定位完成
CONTROL_OPERATION_READ_PATH4_DEFAULT = 0x0004               # 表示4段路径定位完成
CONTROL_OPERATION_READ_PATH5_DEFAULT = 0x0005               # 表示5段路径定位完成
CONTROL_OPERATION_READ_PATH6_DEFAULT = 0x0006               # 表示6段路径定位完成
CONTROL_OPERATION_READ_PATH7_DEFAULT = 0x0007               # 表示7段路径定位完成
CONTROL_OPERATION_READ_PATH8_DEFAULT = 0x0008               # 表示8段路径定位完成
CONTROL_OPERATION_READ_PATH9_DEFAULT = 0x0009               # 表示9段路径定位完成
CONTROL_OPERATION_READ_PATH10_DEFAULT = 0x000A              # 表示10段路径定位完成
CONTROL_OPERATION_READ_PATH11_DEFAULT = 0x000B              # 表示11段路径定位完成
CONTROL_OPERATION_READ_PATH12_DEFAULT = 0x000C              # 表示12段路径定位完成
CONTROL_OPERATION_READ_PATH13_DEFAULT = 0x000D              # 表示13段路径定位完成
CONTROL_OPERATION_READ_PATH14_DEFAULT = 0x000E              # 表示14段路径定位完成
CONTROL_OPERATION_READ_PATH15_DEFAULT = 0x000F              # 表示15段路径定位完成
CONTROL_OPERATION_READ_PATH0_RUNNING = 0x0100         # 0段路径运行中
CONTROL_OPERATION_READ_PATH1_RUNNING = 0x0101         # 1段路径运行中
CONTROL_OPERATION_READ_PATH2_RUNNING = 0x0102         # 2段路径运行中
CONTROL_OPERATION_READ_PATH3_RUNNING = 0x0103         # 3段路径运行中
CONTROL_OPERATION_READ_PATH4_RUNNING = 0x0104         # 4段路径运行中
CONTROL_OPERATION_READ_PATH5_RUNNING = 0x0105         # 5段路径运行中
CONTROL_OPERATION_READ_PATH6_RUNNING = 0x0106         # 6段路径运行中
CONTROL_OPERATION_READ_PATH7_RUNNING = 0x0107         # 7段路径运行中
CONTROL_OPERATION_READ_PATH8_RUNNING = 0x0108         # 8段路径运行中
CONTROL_OPERATION_READ_PATH9_RUNNING = 0x0109         # 9段路径运行中
CONTROL_OPERATION_READ_PATH10_RUNNING = 0x010A        # 10段路径运行中
CONTROL_OPERATION_READ_PATH11_RUNNING = 0x010B        # 11段路径运行中
CONTROL_OPERATION_READ_PATH12_RUNNING = 0x010C        # 12段路径运行中
CONTROL_OPERATION_READ_PATH13_RUNNING = 0x010D        # 13段路径运行中
CONTROL_OPERATION_READ_PATH14_RUNNING = 0x010E        # 14段路径运行中
CONTROL_OPERATION_READ_PATH15_RUNNING = 0x010F        # 15段路径运行中
CONTROL_OPERATION_READ_WAITING = 0x0200               # 表示指令完成等待定位。

# 触发寄存器
CONTROL_OPERATION_PATH0 = 0x0010                      # 0段路径定位
CONTROL_OPERATION_PATH1 = 0x0011                      # 1段路径定位
CONTROL_OPERATION_PATH2 = 0x0012                      # 2段路径定位
CONTROL_OPERATION_PATH3 = 0x0013                      # 3段路径定位
CONTROL_OPERATION_PATH4 = 0x0014                      # 4段路径定位
CONTROL_OPERATION_PATH5 = 0x0015                      # 5段路径定位
CONTROL_OPERATION_PATH6 = 0x0016                      # 6段路径定位
CONTROL_OPERATION_PATH7 = 0x0017                      # 7段路径定位
CONTROL_OPERATION_PATH8 = 0x0018                      # 8段路径定位
CONTROL_OPERATION_PATH9 = 0x0019                      # 9段路径定位
CONTROL_OPERATION_PATH10 = 0x001A                     # 10段路径定位
CONTROL_OPERATION_PATH11 = 0x001B                     # 11段路径定位
CONTROL_OPERATION_PATH12 = 0x001C                     # 12段路径定位
CONTROL_OPERATION_PATH13 = 0x001D                     # 13段路径定位
CONTROL_OPERATION_PATH14 = 0x001E                     # 14段路径定位
CONTROL_OPERATION_PATH15 = 0x001F                     # 15段路径定位
CONTROL_OPERATION_HOMING = 0x0020                     # 回零
CONTROL_OPERATION_MANUAL_HOMING = 0x0021              # 当前位置手动设零
CONTROL_OPERATION_ESTOP = 0x0040                      # 急停

# 运行状态
STATUS_RDY = 1                  # 伺服准备好
STATUS_RUN = 2                  # 伺服运行
STATUS_ERR = 4                  # 驱动器故障
STATUS_HOME_OK = 8              # 回零完成
STATUS_INP = 16                 # 定位完成
STATUS_AT_SPEED = 32            # 速度到达

# 运动模式路径
MOTION_MODE_TYPE_NONE = 0                   # 无动作
MOTION_MODE_TYPE_POSITION = 1               # 位置定位
MOTION_MODE_TYPE_VELOCITY = 2               # 速度运行
MOTION_MODE_TYPE_HOMING = 3                 # 回零
MOTION_MODE_TYPE_ESTOP = 4                 # 回零
MOTION_MODE_INS = 0                         # 可插断（默认）
MOTION_MODE_NO_INS = 16                     # 屏蔽插断
MOTION_MODE_NO_OVLP = 0                     # 不重叠
MOTION_MODE_OVLP = 32                       # 重叠
MOTION_MODE_ABSOLUTE = 0                    # 绝对位置
MOTION_MODE_RELATIVE = 64                   # 相对位置
MOTION_MODE_JUMP_PATH0 = 0                  # 跳转到路径0
MOTION_MODE_JUMP_PATH1 = 0x0100             # 跳转到路径1
MOTION_MODE_JUMP_PATH2 = 0x0200             # 跳转到路径2
MOTION_MODE_JUMP_PATH3 = 0x0300             # 跳转到路径3
MOTION_MODE_JUMP_PATH4 = 0x0400             # 跳转到路径4
MOTION_MODE_JUMP_PATH5 = 0x0500             # 跳转到路径5
MOTION_MODE_JUMP_PATH6 = 0x0600             # 跳转到路径6
MOTION_MODE_JUMP_PATH7 = 0x0700             # 跳转到路径7
MOTION_MODE_JUMP_PATH8 = 0x0800             # 跳转到路径8
MOTION_MODE_JUMP_PATH9 = 0x0900             # 跳转到路径9
MOTION_MODE_JUMP_PATH10 = 0x0A00            # 跳转到路径10
MOTION_MODE_JUMP_PATH11 = 0x0B00            # 跳转到路径11
MOTION_MODE_JUMP_PATH12 = 0x0C00            # 跳转到路径12
MOTION_MODE_JUMP_PATH13 = 0x0D00            # 跳转到路径13
MOTION_MODE_JUMP_PATH14 = 0x0E00            # 跳转到路径14
MOTION_MODE_JUMP_PATH15 = 0x0F00            # 跳转到路径15
MOTION_MODE_NO_JUMP = 0                     # 0 不跳转
MOTION_MODE_JUMP = 0x4000                   # 1 跳转

# /********************************************************************************************************************/
# /***********************************************      基本参数寄存器      **********************************************/
# /********************************************************************************************************************/
MODEL_FOLLOWING_BANDWIDTH = 0x0001                                  # 模型跟随带宽（MFC）
CONTROL_MODE_SETTINGS = 0x0003                                      # 控制模式
REAL_TIME_AUTO_GAIN_ADJUSTING = 0x0005                              # 实时自动调整设定
REAL_TIME_AUTO_STIFFNESS_ADJUSTING = 0x0007                         # 实时自动调整刚性设定
INERTIA_RATIO = 0x0009                                              # 惯量比
COMMAND_PULSE_INPUT_SELECTION = 0x000B                              # 指令脉冲输入选择
COMMAND_PULSE_POLARITY_INVERSION = 0x000D                           # 指令脉冲极性反转
COMMAND_PULSE_INPUT_MODE = 0x000F                                   # 指令脉冲输入模式设置
FIRST_COMMAND_PULSE_COUNT_PER_REVOLUTION = 0x0010                   # 第1电机每转指令脉冲数
FIRST_COMMAND_FREQUENCY_DIVIDER_MULTIPLIER_NUMERATOR = 0x0012       # 第1指令分倍频分子
FIRST_COMMAND_FREQUENCY_DIVIDER_MULTIPLIER_DENOMINATOR = 0x0014     # 第1指令分倍频分母
ENCODER_OUTPUT_PULSE_COUNT_PER_REVOLUTION = 0x0017                  # 编码器每转输出脉冲数
PULSE_OUTPUT_LOGIC_INVERSION = 0x0019                               # 脉冲输出逻辑反转
FIRST_TORQUE_LIMIT = 0x001B                                         # 第1转矩限制
EXCESSIVE_POSITION_DEVIATION_SETTING = 0x001D                       # 位置偏差过大设置
ABSOLUTE_ENCODER_SETTINGS = 0x001F                                  # 绝对值编码器设定
REGENERATIVE_RESISTANCE = 0x0021                                    # 再生放电电阻阻值
REGENERATIVE_RESISTOR_POWER_RATING = 0x0023                         # 再生放电电阻功率
PR_AND_PST_SWITCHING = 0x002D                                       # PR与P/S/T切换选择
AUXILIARY_FUNCTION = 0x0033                                         # 辅助功能
SIMULATED_IO = 0x0035                                               # 虚拟IO
MAPPING_PARAMETER_1 = 0x0050                                        # 映射参数1
MAPPING_PARAMETER_2 = 0x0052                                        # 映射参数2
MAPPING_PARAMETER_3 = 0x0054                                        # 映射参数3
MAPPING_PARAMETER_4 = 0x0056                                        # 映射参数4
MAPPING_PARAMETER_5 = 0x0058                                        # 映射参数5
MAPPING_PARAMETER_6 = 0x005A                                        # 映射参数6
MAPPING_PARAMETER_7 = 0x005C                                        # 映射参数7
MAPPING_PARAMETER_8 = 0x005E                                        # 映射参数8
MAPPING_PARAMETER_1_INDICATOR = 0x0064                              # 映射参数1指针
MAPPING_PARAMETER_2_INDICATOR = 0x0066                              # 映射参数2指针
MAPPING_PARAMETER_3_INDICATOR = 0x0068                              # 映射参数3指针
MAPPING_PARAMETER_4_INDICATOR = 0x006A                              # 映射参数4指针
MAPPING_PARAMETER_5_INDICATOR = 0x006C                              # 映射参数5指针
MAPPING_PARAMETER_6_INDICATOR = 0x006E                              # 映射参数6指针
MAPPING_PARAMETER_7_INDICATOR = 0x0070                              # 映射参数7指针
MAPPING_PARAMETER_8_INDICATOR = 0x0072                              # 映射参数8指针
FIRST_POSITION_LOOP_GAIN = 0x0101                                   # 第1位置环增益
FIRST_VELOCITY_LOOP_GAIN = 0x0103                                   # 第1速度环增益
FIRST_INTEGRAL_TIME_CONSTANT_OF_VELOCITY_LOOP = 0x0105              # 第1速度环积分时间常数
FIRST_VELOCITY_DETECTION_FILTER = 0x0107                            # 第1速度检测滤波器
FIRST_TORQUE_FILTER_TIME_CONSTANT = 0x0109                          # 第1转矩滤波器时间常数
SECOND_POSITION_LOOP_GAIN = 0x010B                                  # 第2位置环增益
SECOND_VELOCITY_LOOP_GAIN = 0x010D                                  # 第2速度环增益
SECOND_INTEGRAL_TIME_CONSTANT_OF_VELOCITY_LOOP = 0x010F             # 第2速度环积分时间常数
SECOND_VELOCITY_DETECTION_FILTER = 0x0111                           # 第2速度检测滤波器
SECOND_TORQUE_FILTER_TIME_CONSTANT = 0x0113                         # 第2转矩滤波器时间常数
VELOCITY_FEED_FORWARD_GAIN = 0x0115                                 # 速度前馈增益
VELOCITY_FEED_FORWARD_FILTER_TIME_CONSTANT = 0x0117                 # 速度前馈滤波器时间常数
TORQUE_FEED_FORWARD_GAIN = 0x0119                                   # 转矩前馈增益
TORQUE_FEED_FORWARD_FILTER_TIME_CONSTANT = 0x011B                   # 转矩前馈滤波器时间常数
POSITION_CONTROL_GAIN_SWITCHING_MODE = 0x011F                       # 位置控制参数切换模式
POSITION_CONTROL_GAIN_SWITCHING_LEVEL = 0x0123                      # 位置控制参数切换等级
HYSTERESIS_AT_POSITION_CONTROL_SWITCHING = 0x0125                   # 位置控制参数切换磁滞
POSITION_CONTROL_SWITCHING_TIME = 0x0127                            # 位置控制参数切换时间
POSITION_COMMAND_PULSE_FILTER_TIME = 0x0147                         # 位置指令脉冲滤波时间
ADAPTIVE_FILTERING_MODE_SETTINGS = 0x0201                           # 自适应陷波滤波器模式设定
FIRST_NOTCH_FREQUENCY = 0x0203                                      # 第1陷波频率
FIRST_NOTCH_WIDTH = 0x0205                                          # 第1陷波宽度选择
FIRST_NOTCH_DEPTH = 0x0207                                          # 第1陷波深度选择
SECOND_NOTCH_FREQUENCY = 0x0209                                     # 第2陷波频率
SECOND_NOTCH_WIDTH = 0x020B                                         # 第2陷波宽度选择
SECOND_NOTCH_DEPTH = 0x020D                                         # 第2陷波深度选择
THIRD_NOTCH_FREQUENCY = 0x020F                                      # 第3陷波频率
THIRD_NOTCH_WIDTH = 0x0211                                          # 第3陷波宽度选择
THIRD_NOTCH_DEPTH = 0x0213                                          # 第3陷波深度选择
FIRST_DAMPING_FREQUENCY = 0x021D                                    # 第1减震频率
SECOND_DAMPING_FREQUENCY = 0x0221                                   # 第2减震频率
POSITION_COMMAND_SMOOTHING_FILTER = 0x022D                          # 位置指令平滑滤波器
POSITION_COMMAND_FIR_FILTER = 0x022F                                # 位置指令FIR滤波器
ADJUSTMENT_MODE = 0x0261                                            # 调整模式设置
MFC_TYPE = 0x0265                                                   # MFC类型
VELOCITY_FEEDFORWARD_COMPENSATION_COEFFICIENT = 0x0267              # 速度前馈补偿系数
TORQUE_FEEDFORWARD_COMPENSATION_COEFFICIENT = 0x0269                # 转矩前馈补偿系数
DYNAMIC_FRICTION_COMPENSATION_COEFFICIENT = 0x026B                  # 动摩擦补偿系数
OVERSHOOT_TIME_COEFFICIENT = 0x026D                                 # 超调时间常数
OVERSHOOT_SUPPRESSION_GAIN = 0x026F                                 # 超调抑制增益
VELOCITY_INTERNAL_EXTERNAL_SWITCHING = 0x0301                       # 速度设置内外切换
VELOCITY_COMMAND_ROTATIONAL_DIRECTION_SELECTION = 0x0303            # 速度指令方向选择
VELOCITY_COMMAND_INPUT_GAIN = 0x0305                                # 速度指令输入增益
VELOCITY_COMMAND_INPUT_INVERSION = 0x0307                           # 速度指令输入反转
FIRST_SPEED_OF_VELOCITY_SETTING = 0x0309                            # 速度设置第1速
SECOND_SPEED_OF_VELOCITY_SETTING = 0x030B                           # 速度设置第2速
THIRD_SPEED_OF_VELOCITY_SETTING = 0x030D                            # 速度设置第3速
FOURTH_SPEED_OF_VELOCITY_SETTING = 0x030F                           # 速度设置第4速
FIFTH_SPEED_OF_VELOCITY_SETTING = 0x0311                            # 速度设置第5速
SIXTH_SPEED_OF_VELOCITY_SETTING = 0x0313                            # 速度设置第6速
SEVENTH_SPEED_OF_VELOCITY_SETTING = 0x0315                          # 速度设置第7速
EIGHTH_SPEED_OF_VELOCITY_SETTING = 0x0317                           # 速度设置第8速
ACCELERATION_TIME_SETTINGS = 0x0319                                 # 加速时间设置
DECELERATION_TIME_SETTINGS = 0x031B                                 # 减速时间设置
SIGMOID_ACCELERATION_DECELERATION_SETTINGS = 0x031D                 # S型加减速设置
ZERO_SPEED_CLAMP_FUNCTION_SELECTION = 0x031F                        # 零速箝位功能选择
ZERO_SPEED_CLAMP_LEVEL = 0x0321                                     # 零速箝位等级
TORQUE_INTERNAL_EXTERNAL_SWITCHING = 0x0323                         # 转矩设置内外切换
TORQUE_COMMAND_DIRECTION_SELECTION = 0x0325                         # 转矩指令方向选择
TORQUE_COMMAND_INPUT_GAIN = 0x0327                                  # 转矩指令输入增益
TORQUE_COMMAND_INPUT_INVERSION = 0x0329                             # 转矩指令输入反转
VELOCITY_LIMIT_IN_TORQUE_MODE = 0x032B                              # 转矩模式速度限制值
TORQUE_COMMAND = 0x032D                                             # 内部转矩指令
ZERO_SPEED_DELAY_TIME_IN_VELOCITY_MODE = 0x032F                     # 速度模式零速静止延迟时间
MAXIMUM_MOTOR_ROTATIONAL_SPEED = 0x0331                             # 电机最高转速
ANALOG_1_CLAMPING_VOLTAGE = 0x033B                                  # 模拟量1箝位电压
ANALOG_3_CLAMPING_VOLTAGE = 0x033D                                  # 模拟量3箝位电压
INPUT_SELECTION_DI1 = 0x0401                                        # DI1输入选择
INPUT_SELECTION_DI2 = 0x0403                                        # DI2输入选择
INPUT_SELECTION_DI3 = 0x0405                                        # DI3输入选择
INPUT_SELECTION_DI4 = 0x0407                                        # DI4输入选择
INPUT_SELECTION_DI5 = 0x0409                                        # DI5输入选择
INPUT_SELECTION_DI6 = 0x040B                                        # DI6输入选择
INPUT_SELECTION_DI7 = 0x040D                                        # DI7输入选择
INPUT_SELECTION_DI8 = 0x040F                                        # DI8输入选择
OUTPUT_SELECTION_DO1 = 0x0415                                       # DO1输出选择
OUTPUT_SELECTION_DO2 = 0x0417                                       # DO2输出选择
OUTPUT_SELECTION_DO3 = 0x0419                                       # DO3输出选择
OUTPUT_SELECTION_DO4 = 0x041B                                       # DO4输出选择
OUTPUT_SELECTION_DO5 = 0x041D                                       # DO5输出选择
ANALOG_INPUT_1_ZERO_DRIFT_SETTINGS = 0x042D                         # 模拟输入1（AI1）零漂设定
ANALOG_INPUT_1_FILTER = 0x042F                                      # 模拟输入1（AI1）滤波器
ANALOG_INPUT_1_OVERVOLTAGE_SETTINGS = 0x0431                        # 模拟输入1（AI1）过电压设定
ANALOG_INPUT_3_ZERO_DRIFT_SETTINGS = 0x0439                         # 模拟输入3（AI3）零漂设定
ANALOG_INPUT_3_FILTER = 0x043B                                      # 模拟输入3（AI1）滤波器
ANALOG_INPUT_3_OVERVOLTAGE_SETTINGS = 0x043D                        # 模拟输入3（AI1）过电压设定
POSITIONING_COMPLETE_RANGE = 0x043F                                 # 定位结束范围
POSITIONING_COMPLETE_OUTPUT_SETTING = 0x0441                        # 定位结束输出设置
INP_POSITIONING_DELAY_TIME = 0x0443                                 # INP 延时到位输出时间
ZERO_SPEED = 0x0445                                                 # 零速度
VELOCITY_COINCIDENCE_RANGE = 0x0447                                 # 速度一致幅度
ARRIVAL_VELOCITY = 0x0449                                           # 到达速度
MOTOR_POWER_OFF_DELAY_TIME = 0x044B                                 # 电机掉电延迟时间
WAITING_FOR_HOLDING_BRAKE_RELEASE_TIME = 0x044D                     # 等待抱闸解除时间
CONTROL_OPERATION_HOLDING_BRAKE_BRAKING_SPEED = 0x044F                        # 触发抱闸制动速度
EMERGENCY_STOP_FUNCTION = 0x0457                                    # E-STOP功能选择
FEEDBACK_POLARITY_SETTING = 0x047D                                  # 位置/速度/转矩反馈极性设置
A01_OUTPUT_MODE = 0x0481                                            # A01输出模式
A01_SIGNAL_SELECTION = 0x0483                                       # A01信号选择
A01_MAGNIFICATION = 0x0485                                          # A01倍率
A01_COMMUNICATION_GIVEN = 0x0487                                    # A01通讯给定
A01_OFFSET = 0x0489                                                 # A01偏移量
SECOND_PULSE_COUNT_PER_REVOLUTION = 0x0500                          # 第2电机每转指令脉冲数
SECOND_COMMAND_FREQUENCY_DIVIDER_MULTIPLIER_NUMERATOR = 0x0502      # 第2指令分倍频分子
SECOND_COMMAND_FREQUENCY_DIVIDER_MULTIPLIER_DENOMINATOR = 0x0504    # 第2指令分倍频分母
DRIVER_PROHIBITION_INPUT_SETTINGS = 0x0509                          # 驱动禁止输入设定
SERVO_OFF_MODE = 0x050D                                             # 伺服使能关闭时序模式
DC_BUS_VOLTAGE_UNDERVOLTAGE = 0x0513                                # 直流母线欠压检测时间
MAIN_POWER_OFF_DETECTION_TIME = 0x0515                              # 伺服报警时序模式
SERVO_OFF_DUE_TO_ALARM_MODE = 0x0517                                # 报警停止时转矩限制
SERVO_BRAKING_TORQUE_SETTING = 0x0519                               # 过载等级设置
OVERLOAD_LEVEL_SETTING = 0x051B                                     # 过速度等级设置
IO_DIGITAL_FILTER = 0x051F                                          # I/O数字滤波器
COUNTER_CLEARING_INPUT_MODE = 0x0523                                # 计数器清零输入模式
WARNING_CLEARING_MODE = 0x0525                                      # 报警清除模式
POSITION_UNIT_SETTINGS = 0x0529                                     # 位置设定单位选择
TORQUE_LIMIT_SELECTION = 0x052B                                     # 转矩限制选择
SECOND_TORQUE_LIMIT = 0x052D                                        # 第2转矩限制
POSITIVE_TORQUE_WARNING_THRESHOLD = 0x052F                          # 正转矩警告阈值
NEGATIVE_TORQUE_WARNING_THRESHOLD = 0x0531                          # 负转矩警告阈值
LED_INITIAL_STATUS = 0x0539                                         # LED初始状态
RS485_COMMUNICATION_MODE = 0x053B                                   # RS485通信模式设定
RS485_COMMUNICATION_BAUD_RATE = 0x053D                              # RS485通信波特率设定
RS485_AXIS_ADDRESS = 0x053F                                         # RS485轴地址
MAX_COMMAND_PULSE_INPUT_FREQUENCY = 0x0541                          # 指令脉冲输入频率最大设定
TORQUE_SATURATION_ALARM_DETECTION_TIME = 0x0549                     # 转矩饱和报警检出时间
FREQUENCY_DIVISION_OUTPUT_Z_POLARITY_SETTING = 0x0555               # 分频输出Z极性设置
FREQUENCY_DIVISION_OUTPUT_Z_WIDTH_SETTING = 0x0557                  # 分频输出Z宽度设置
INTERRUPT_FIXED_LENGTH_ENABLE = 0x0581                              # 中断定长使能
INTERRUPT_FIXED_LENGTH_POLARITY_SETTING = 0x0583                    # 中断定长极性设置
INTERRUPT_FIXED_LENGTH_LOCK_RELEASE_SIGNAL = 0x0585                 # 中断定长锁定解除信号
INTERRUPT_FIXED_LENGTH_CONSTANT_SPEED_RUNNING_SPEED = 0x0587        # 中断定长恒速运行速度
INTERRUPT_FIXED_LENGTH_DISPLACEMENT = 0x0589                        # 中断定长位移
INTERRUPT_FIXED_LENGTH_ACCELERATION_DECELERATION_TIME = 0x058B      # 中断定长加减速时间
ENCODER_ZERO_POSITION_COMPENSATION = 0x0603                         # 编码器零位补偿
JOG_TRIAL_RUN_TORQUE_COMMAND = 0x0607                               # JOG试机指令转矩
JOG_TRIAL_RUN_VELOCITY_COMMAND = 0x0609                             # JOG试机指令速度
POSITION_THIRD_GAIN_VALID_TIME = 0x060B                             # 位置第3增益有效时间
POSITION_THIRD_GAIN_SCALE_FACTOR = 0x060D                           # 位置第3增益倍率
TORQUE_COMMAND_ADDITIONAL_VALUE = 0x060F                            # 转矩指令加算值
POSITIVE_DIRECTION_TORQUE_COMPENSATION_VALUE = 0x0611               # 正方向转矩补偿值
NEGATIVE_DIRECTION_TORQUE_COMPENSATION_VALUE = 0x0613               # 负方向转矩补偿值
CURRENT_RESPONSE_SETTINGS = 0x0617                                  # 电流应答设定
MAX_TIME_TO_STOP_AFTER_DISABLING = 0x061D                           # 断使能时停止最大时间
TRIAL_RUN_DISTANCE = 0x0629                                         # 试运行距离
TRIAL_RUN_WAITING_TIME = 0x062B                                     # 试运行等待时间
TRIAL_RUN_CYCLES = 0x062D                                           # 试运行循环次数
TRIAL_RUN_ACCELERATION = 0x0633                                     # 试运行加速度
OBSERVER_GAIN = 0x0639                                              # 观测器增益
OBSERVER_FILTER = 0x063B                                            # 观测器滤波
BLOCKED_ROTOR_ALARM_TORQUE_THRESHOLD = 0x0671                       # 电机堵转报警转矩阈值
BLOCKED_ROTOR_ALARM_DELAY_TIME = 0x0673                             # 电机堵转报警窗口时间
ABSOLUTE_MULTITURN_DATA_UPPER_LIMIT = 0x067F                        # 绝对式多圈数据上限值

SOFTWARE_VERSION_1_DSP = 0x0B00                                     # 软件版本1（DSP）
SOFTWARE_VERSION_2_CPLD = 0x0B01                                    # 软件版本2（CPLD）
SOFTWARE_VERSION_3_OTHER = 0x0B02                                   # 软件版本 3（其它）
CURRENT_ALARM = 0x0B03                                              # 当前报警
MOTOR_NOT_ROTATING_CAUSE = 0x0B04                                   # 电机不旋转原因
DRIVER_OPERATION_STATUS = 0x0B05                                    # 驱动器运行状态
MOTOR_SPEED_BEFORE_FILTER = 0x0B06                                  # 电机速度（未滤波）
MOTOR_TORQUE = 0x0B07                                               # 电机力矩
MOTOR_CURRENT = 0x0B08                                              # 电机电流
MOTOR_SPEED_AFTER_FILTER = 0x0B09                                   # 电机速度（滤波后）
DC_BUS_VOLTAGE = 0x0B0A                                             # 直流母线电压
DRIVER_TEMPERATURE = 0x0B0B                                         # 驱动器温度
EXTERNAL_ANALOG_1 = 0x0B0C                                          # 外部模拟量1
EXTERNAL_ANALOG_2 = 0x0B0D                                          # 外部模拟量2
EXTERNAL_ANALOG_3 = 0x0B0E                                          # 外部模拟量3
MOTOR_OVERLOAD_RATE = 0x0B0F                                        # 电机负载率
VENT_OVERLOAD_RATE = 0x0B10                                         # 泄放负载率
PHYSICAL_IO_INPUT_STATUS = 0x0B11                                   # 物理IO输入状态
PHYSICAL_IO_OUTPUT_STATUS = 0x0B12                                  # 物理IO输出状态
COMMAND_POSITION_COMMAND_UNIT = 0x0B14                              # 指令位置（指令单位）
MOTOR_POSITION_COMMAND_UNIT = 0x0B16                                # 电机位置（指令单位）
POSITION_DEVIATION_COMMAND_UNIT = 0x0B18                            # 位置误差（指令单位）
COMMAND_POSITION_ENCODER_UNIT = 0x0B1A                              # 指令位置（编码器单位）
MOTOR_POSITION_ENCODER_UNIT = 0x0B1C                                # 电机位置（编码器单位）
POSITION_DEVIATION_ENCODER_UNIT = 0x0B1E                            # 位置误差（编码器单位）
ROTATIONAL_ENCODER_POSITION_FEEDBACK = 0x0B20                       # 旋转模式电机位置反馈（指令单位）

PR_CONTROL = 0x6000                                                 # PR控制设置
PATH_COUNT = 0x6001                                                 # 路径数量
CONTROL_OPERATION = 0x6002                                          # 控制操作
SOFTWARE_POSITIVE_LIMIT_H = 0x6006                                  # 正软件限位H
SOFTWARE_POSITIVE_LIMIT_L = 0x6007                                  # 正软件限位L
SOFTWARE_NEGATIVE_LIMIT_H = 0x6008                                  # 负软件限位H
SOFTWARE_NEGATIVE_LIMIT_L = 0x6009                                  # 负软件限位L
HOMING_MODE = 0x600A                                                # 回零模式
ZERO_POSITION_H = 0x600B                                            # 零位位置H
ZERO_POSITION_L = 0x600C                                            # 零位位置L
HOME_POSITION_OFFSET_H = 0x600D                                     # 回零偏移位置H
HOME_POSITION_OFFSET_L = 0x600E                                     # 回零偏移位置L

HIGH_HOMING_VELOCITY = 0x600F                                       # 回零高速
LOW_HOMING_VELOCITY = 0x6010                                        # 回零低速
HOMING_ACCELERATION = 0x6011                                        # 回零加速度
HOMING_DECELERATION = 0x6012                                        # 回零减速度
HOMING_TORQUE_HOLDING_TIME = 0x6013                                 # 回零力矩保持时间
HOMING_TORQUE = 0x6014                                              # 回零力矩值
HOMING_OVERTRAVEL_ALARM_RANGE = 0x6015                              # 回零超程告警范围
EMERGENCY_STOP_AT_LIMIT_DECELERATION = 0x6016                       # 限位急停减速度
STP_EMERGENCY_STOP_DECELERATION = 0x6017                            # STP急停减速度
IO_COMBINATION_CONTROL_OPERATION_MODE = 0x601A                                # IO组合触发模式
IO_COMMBINATION_FILTER = 0x601B                                     # IO组合滤波
S_CODE_CURRENT_OUTPUT_VALUE = 0x601C                                # S码当前输出值
PR_WARNING = 0x601D                                                 # PR警告
JOG_VELOCITY = 0x6027                                               # JOG速度
JOG_ACCELERATION = 0x6028                                           # JOG加速度
JOG_DECELERATION = 0x6029                                           # JOG减速度
COMMAND_POSITION_H = 0x602A                                         # 命令位置H
COMMAND_POSITION_L = 0x602B                                         # 命令位置L
MOTOR_POSITION_H = 0x602C                                           # 电机位置H
MOTOR_POSITION_L = 0x602D                                           # 电机位置L
INPUT_IO_STATUS = 0x602E                                            # 输入IO状态
OUTPUT_IO_STATUS = 0x602F                                           # 输出IO状态
PATH_0_S_CODE = 0x6030                                              # 路径0的S码设置
PATH_1_S_CODE = 0x6031                                              # 路径1的S码设置
PATH_2_S_CODE = 0x6032                                              # 路径2的S码设置
PATH_3_S_CODE = 0x6033                                              # 路径3的S码设置
PATH_4_S_CODE = 0x6034                                              # 路径4的S码设置
PATH_5_S_CODE = 0x6035                                              # 路径5的S码设置
PATH_6_S_CODE = 0x6036                                              # 路径6的S码设置
PATH_7_S_CODE = 0x6037                                              # 路径7的S码设置
PATH_8_S_CODE = 0x6038                                              # 路径8的S码设置
PATH_9_S_CODE = 0x6039                                              # 路径9的S码设置
PATH_10_S_CODE = 0x603A                                             # 路径10的S码设置
PATH_11_S_CODE = 0x603B                                             # 路径11的S码设置
PATH_12_S_CODE = 0x603C                                             # 路径12的S码设置
PATH_13_S_CODE = 0x603D                                             # 路径13的S码设置
PATH_14_S_CODE = 0x603E                                             # 路径14的S码设置
PATH_15_S_CODE = 0x603F                                             # 路径15的S码设置

# 路径0
PR_PATH0_MOTION_MODE = 0x6200                                       # 运动模式路径 0
PR_PATH0_POSITION_H = 0x6201                                        # 位置 H
PR_PATH0_POSITION_L = 0x6202                                        # 位置 L
PR_PATH0_VELOCITY = 0x6203                                          # 运行速度
PR_PATH0_ACCELERATION = 0x6204                                      # 加速时间
PR_PATH0_DECELERATION = 0x6205                                      # 减速时间
PR_PATH0_DELAY = 0x6206                                             # 停顿时间
PR_PATH0_SPECIAL = 0x6207                                           # 特殊参数
# 路径1
PR_PATH1_MOTION_MODE = 0x6208                                       # 运动模式路径 1
PR_PATH1_POSITION_H = 0x6209                                        # 位置 H
PR_PATH1_POSITION_L = 0x620A                                        # 位置 L
PR_PATH1_VELOCITY = 0x620B                                          # 运行速度
PR_PATH1_ACCELERATION = 0x620C                                      # 加速时间
PR_PATH1_DECELERATION = 0x620D                                      # 减速时间
PR_PATH1_DELAY = 0x620E                                             # 停顿时间
PR_PATH1_SPECIAL = 0x620F                                           # 特殊参数
# 路径2
PR_PATH2_MOTION_MODE = 0x6210                                       # 运动模式路径 2
PR_PATH2_POSITION_H = 0x6211                                        # 位置 H
PR_PATH2_POSITION_L = 0x6212                                        # 位置 L
PR_PATH2_VELOCITY = 0x6213                                          # 运行速度
PR_PATH2_ACCELERATION = 0x6214                                      # 加速时间
PR_PATH2_DECELERATION = 0x6215                                      # 减速时间
PR_PATH2_DELAY = 0x6216                                             # 停顿时间
PR_PATH2_SPECIAL = 0x6217                                           # 特殊参数
# 路径3
PR_PATH3_MOTION_MODE = 0x6218                                       # 运动模式路径 3
PR_PATH3_POSITION_H = 0x6219                                        # 位置 H
PR_PATH3_POSITION_L = 0x621A                                        # 位置 L
PR_PATH3_VELOCITY = 0x621B                                          # 运行速度
PR_PATH3_ACCELERATION = 0x621C                                      # 加速时间
PR_PATH3_DECELERATION = 0x621D                                      # 减速时间
PR_PATH3_DELAY = 0x621E                                             # 停顿时间
PR_PATH3_SPECIAL = 0x621F                                           # 特殊参数
# 路径4
PR_PATH4_MOTION_MODE = 0x6220                                       # 运动模式路径 4
PR_PATH4_POSITION_H = 0x6221                                        # 位置 H
PR_PATH4_POSITION_L = 0x6222                                        # 位置 L
PR_PATH4_VELOCITY = 0x6223                                          # 运行速度
PR_PATH4_ACCELERATION = 0x6224                                      # 加速时间
PR_PATH4_DECELERATION = 0x6225                                      # 减速时间
PR_PATH4_DELAY = 0x6226                                             # 停顿时间
PR_PATH4_SPECIAL = 0x6227                                           # 特殊参数
# 路径5
PR_PATH5_MOTION_MODE = 0x6228                                       # 运动模式路径 5
PR_PATH5_POSITION_H = 0x6229                                        # 位置 H
PR_PATH5_POSITION_L = 0x622A                                        # 位置 L
PR_PATH5_VELOCITY = 0x622B                                          # 运行速度
PR_PATH5_ACCELERATION = 0x622C                                      # 加速时间
PR_PATH5_DECELERATION = 0x622D                                      # 减速时间
PR_PATH5_DELAY = 0x622E                                             # 停顿时间
PR_PATH5_SPECIAL = 0x622F                                           # 特殊参数
# 路径6
PR_PATH6_MOTION_MODE = 0x6230                                       # 运动模式路径 6
PR_PATH6_POSITION_H = 0x6231                                        # 位置 H
PR_PATH6_POSITION_L = 0x6232                                        # 位置 L
PR_PATH6_VELOCITY = 0x6233                                          # 运行速度
PR_PATH6_ACCELERATION = 0x6234                                      # 加速时间
PR_PATH6_DECELERATION = 0x6235                                      # 减速时间
PR_PATH6_DELAY = 0x6236                                             # 停顿时间
PR_PATH6_SPECIAL = 0x6237                                           # 特殊参数
# 路径7
PR_PATH7_MOTION_MODE = 0x6238                                       # 运动模式路径 7
PR_PATH7_POSITION_H = 0x6239                                        # 位置 H
PR_PATH7_POSITION_L = 0x623A                                        # 位置 L
PR_PATH7_VELOCITY = 0x623B                                          # 运行速度
PR_PATH7_ACCELERATION = 0x623C                                      # 加速时间
PR_PATH7_DECELERATION = 0x623D                                      # 减速时间
PR_PATH7_DELAY = 0x623E                                             # 停顿时间
PR_PATH7_SPECIAL = 0x623F                                           # 特殊参数
# 路径8
PR_PATH8_MOTION_MODE = 0x6240                                       # 运动模式路径 8
PR_PATH8_POSITION_H = 0x6241                                        # 位置 H
PR_PATH8_POSITION_L = 0x6242                                        # 位置 L
PR_PATH8_VELOCITY = 0x6243                                          # 运行速度
PR_PATH8_ACCELERATION = 0x6244                                      # 加速时间
PR_PATH8_DECELERATION = 0x6245                                      # 减速时间
PR_PATH8_DELAY = 0x6246                                             # 停顿时间
PR_PATH8_SPECIAL = 0x6247                                           # 特殊参数
# 路径9
PR_PATH9_MOTION_MODE = 0x6248                                       # 运动模式路径 9
PR_PATH9_POSITION_H = 0x6249                                        # 位置 H
PR_PATH9_POSITION_L = 0x624A                                        # 位置 L
PR_PATH9_VELOCITY = 0x624B                                          # 运行速度
PR_PATH9_ACCELERATION = 0x624C                                      # 加速时间
PR_PATH9_DECELERATION = 0x624D                                      # 减速时间
PR_PATH9_DELAY = 0x624E                                             # 停顿时间
PR_PATH9_SPECIAL = 0x624F                                           # 特殊参数
# 路径10
PR_PATH10_MOTION_MODE = 0x6250                                      # 运动模式路径 10
PR_PATH10_POSITION_H = 0x6251                                       # 位置 H
PR_PATH10_POSITION_L = 0x6252                                       # 位置 L
PR_PATH10_VELOCITY = 0x6253                                         # 运行速度
PR_PATH10_ACCELERATION = 0x6254                                     # 加速时间
PR_PATH10_DECELERATION = 0x6255                                     # 减速时间
PR_PATH10_DELAY = 0x6256                                            # 停顿时间
PR_PATH10_SPECIAL = 0x6257                                          # 特殊参数
# 路径11
PR_PATH11_MOTION_MODE = 0x6258                                       # 运动模式路径 11
PR_PATH11_POSITION_H = 0x6259                                        # 位置 H
PR_PATH11_POSITION_L = 0x625A                                        # 位置 L
PR_PATH11_VELOCITY = 0x625B                                          # 运行速度
PR_PATH11_ACCELERATION = 0x625C                                      # 加速时间
PR_PATH11_DECELERATION = 0x625D                                      # 减速时间
PR_PATH11_DELAY = 0x625E                                             # 停顿时间
PR_PATH11_SPECIAL = 0x625F                                           # 特殊参数
# 路径12
PR_PATH12_MOTION_MODE = 0x6260                                      # 运动模式路径 12
PR_PATH12_POSITION_H = 0x6261                                       # 位置 H
PR_PATH12_POSITION_L = 0x6262                                       # 位置 L
PR_PATH12_VELOCITY = 0x6263                                         # 运行速度
PR_PATH12_ACCELERATION = 0x6264                                     # 加速时间
PR_PATH12_DECELERATION = 0x6265                                     # 减速时间
PR_PATH12_DELAY = 0x6266                                            # 停顿时间
PR_PATH12_SPECIAL = 0x6267                                          # 特殊参数
# 路径13
PR_PATH13_MOTION_MODE = 0x6268                                       # 运动模式路径 13
PR_PATH13_POSITION_H = 0x6269                                        # 位置 H
PR_PATH13_POSITION_L = 0x626A                                        # 位置 L
PR_PATH13_VELOCITY = 0x626B                                          # 运行速度
PR_PATH13_ACCELERATION = 0x626C                                      # 加速时间
PR_PATH13_DECELERATION = 0x626D                                      # 减速时间
PR_PATH13_DELAY = 0x626E                                             # 停顿时间
PR_PATH13_SPECIAL = 0x626F                                           # 特殊参数
# 路径14
PR_PATH14_MOTION_MODE = 0x6270                                      # 运动模式路径 14
PR_PATH14_POSITION_H = 0x6271                                       # 位置 H
PR_PATH14_POSITION_L = 0x6272                                       # 位置 L
PR_PATH14_VELOCITY = 0x6273                                         # 运行速度
PR_PATH14_ACCELERATION = 0x6274                                     # 加速时间
PR_PATH14_DECELERATION = 0x6275                                     # 减速时间
PR_PATH14_DELAY = 0x6276                                            # 停顿时间
PR_PATH14_SPECIAL = 0x6277                                          # 特殊参数
# 路径15
PR_PATH15_MOTION_MODE = 0x6278                                       # 运动模式路径 15
PR_PATH15_POSITION_H = 0x6279                                        # 位置 H
PR_PATH15_POSITION_L = 0x627A                                        # 位置 L
PR_PATH15_VELOCITY = 0x627B                                          # 运行速度
PR_PATH15_ACCELERATION = 0x627C                                      # 加速时间
PR_PATH15_DECELERATION = 0x627D                                      # 减速时间
PR_PATH15_DELAY = 0x627E                                             # 停顿时间
PR_PATH15_SPECIAL = 0x627F                                           # 特殊参数





























































