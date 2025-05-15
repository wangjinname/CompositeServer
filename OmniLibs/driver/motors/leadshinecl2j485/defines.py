# -*- coding: utf-8 -*-
# 指令脉冲数范围
PULSE_COUNT_MIN = 200                   # 指令脉冲数最小值
PULSE_COUNT_MAX = 51200                 # 指令脉冲数最大值

# 开闭环模式选择
LOOP_MODE_OPEN = 0                      # 开环模式
LOOP_MODE_CLOSE = 2                     # 闭环模式

# 电机运行方向
MOTOR_DIRECTION_POSITIVE = 0            # 正方向
MOTOR_DIRECTION_NEGATIVE = 1            # 负方向

# 跟踪误差最大值
MAX_TRACKING_ERROR_MIN = 9              # 跟踪误差最小值
MAX_TRACKING_ERROR_MAX = 65536          # 跟踪误差最大值

# 强制使能
NO_FORCED_ENABLE = 0                    # 不强制使能
FORCED_ENABLE = 1                       # 强制使能

# 位置环 Kp
POSITION_LOOP_KP_MIN = 0                # 位置环 Kp最小值
POSITION_LOOP_KP_MAX = 3000             # 位置环 Kp最大值

# 速度环 KI
VELOCITY_LOOP_KI_MIN = 0                # 速度环 KI最小值
VELOCITY_LOOP_KI_MAX = 3000             # 速度环 KI最大值

# 速度环 Kp
VELOCITY_LOOP_KP_MIN = 0                # 速度环 Kp最小值
VELOCITY_LOOP_KP_MAX = 3000             # 速度环 Kp最大值

# 位置环 KpH
POSITION_LOOP_KPH_MIN = 0               # 位置环 KpH最小值
POSITION_LOOP_KPH_MAX = 3000            # 位置环 KpH最大值

# 指令脉冲滤波时间
PULSE_FILTERING_TIME_MIN = 0            # 指令脉冲滤波时间最小值
PULSE_FILTERING_TIME_MAX = 512          # 指令脉冲滤波时间最大值

# 开环切到闭环速度阀值
OPEN_TO_CLOSE_VEL_THRESHOLD_MIN = 0     # 开环切到闭环速度阀值最小值
OPEN_TO_CLOSE_VEL_THRESHOLD_MAX = 200   # 开环切到闭环速度阀值最大值

# 闭环切到开环速度阀值
CLOSE_TO_OPEN_VEL_THRESHOLD_MIN = 0     # 闭环切到开环速度阀值最小值
CLOSE_TO_OPEN_VEL_THRESHOLD_MAX = 200   # 闭环切到开环速度阀值最大值

# 开环切到闭环延时
OPEN_TO_CLOSE_DELAY_MIN = 0             # 开环切到闭环延时最小值
OPEN_TO_CLOSE_DELAY_MAX = 32767         # 开环切到闭环延时最大值

# 闭环切到开环延时
CLOSE_TO_OPEN_DELAY_MIN = 0             # 开环切到闭环延时最小值
CLOSE_TO_OPEN_DELAY_MAX = 32767         # 开环切到闭环延时最大值

# 闭切到开环反馈速度阀值
CLOSE_TO_OPEN_FEEDBACK_VEL_THRESHOLD_MIN = 0    # 闭切到开环反馈速度阀值最小值
CLOSE_TO_OPEN_FEEDBACK_VEL_THRESHOLD_MAX = 200  # 闭切到开环反馈速度阀值最大值

# 静止时超前角切换
LEAD_ANGLE_SWITCH_MIN = 0               # 静止时超前角切换最小值
LEAD_ANGLE_SWITCH_MAX = 65535           # 静止时超前角切换最大值

# 输入口(默认为常开，端口值+0x80 可成常闭)
# DI1 默认为使能输入，常闭信号
DI_INVALID = 0x00           # 无效输入
DI_ERROR_CLEAR = 0x07       # 报警清除
DI_ENABLE = 0x08            # 使能（地址 0x000F 为软件强制使能）
DI_CMD_TRIGGER = 0x20       # 触发命令
DI_HOMING_TRIGGER = 0x21    # 回零触发
DI_ESTOP = 0x22             # 强制急停
DI_POSITIVE_JOG = 0x23      # 正向 JOG
DI_NEGATIVE_JOG = 0x24      # 反向 JOG
DI_POSITIVE_LIMIT = 0x25    # 正向限位
DI_NEGATIVE_LIMIT = 0x26    # 反向限位
DI_ZERO_SIGNAL = 0x27       # 原点信号
DI_PATH0 = 0x28             # 路径地址 0
DI_PATH1 = 0x29             # 路径地址 1
DI_PATH2 = 0x2A             # 路径地址 2
DI_PATH3 = 0x2B             # 路径地址 3

# 输出口(默认为常开，端口值+0x80 可成常闭)
DO_INVALID = 0x00           # 无效输入
DO_CMD_COMPELETE = 0x20     # 指令完成
DO_PATH_COMPELETE = 0x21    # 路径完成
DO_HOMING_COMPELETE = 0x22  # 回零完成
DO_MOTION_COMPELETE = 0x23  # 到位完成
DO_BRAKE = 0x24             # 抱闸输出
DO_ERROR = 0x25             # 报警输出

# 抱闸松开的延时
BRAKE_RELEASE_DELAY_MIN = 0             # 抱闸松开的延时最小值
BRAKE_RELEASE_DELAY_MAX = 1500          # 抱闸松开的延时最大值

# 抱闸吸合的延时
BRAKE_HOLD_DELAY_MIN = 0                # 抱闸吸合的延时最小值
BRAKE_HOLD_DELAY_MAX = 1500             # 抱闸吸合的延时最大值

# 抱闸吸合速度阀值
BRAKE_HOLD_VEL_THRESHOLD_MIN = 0        # 抱闸吸合速度阀值最小值
BRAKE_HOLD_VEL_THRESHOLD_MAX = 500      # 抱闸吸合速度阀值最大值

# 故障检测选择
ERROR_DETECTION_OVER_CURRENT = 1        # 过流报警
ERROR_DETECTION_OVER_VOLTAGE = 2        # 过压故障
ERROR_DETECTION_OVER_TOLERANCE = 4      # 超差报警（闭环）
ERROR_DETECTION_ADC_SAMPLE_LOOP = 8     # adc 采样回路故障
ERROR_DETECTION_LOCK = 16               # 锁轴报警
ERROR_DETECTION_EEPROM = 32             # EEPROM 报警
ERROR_DETECTION_AUTO_ADJUST = 64        # 参数自整定错误

# 到位时位置误差设定
MOTOR_COMPELETE_ERROR_MIN = 0           # 到位时位置误差设定最小值
MOTOR_COMPELETE_ERROR_MAX = 1500        # 到位时位置误差设定最大值

# 到位时位置误差软件消抖延时
MOTOR_COMPELETE_ANTI_JITTER_DELAY_MIN = 0       # 到位时位置误差软件消抖延时最小值
MOTOR_COMPELETE_ANTI_JITTER_DELAY_MAX = 100     # 到位时位置误差软件消抖延时最大值

# 零速度阀值
ZERO_VEL_THRESHOLD_MIN = 0              # 零速度阀值最小值
ZERO_VEL_THRESHOLD_MAX = 500            # 零速度阀值最大值

# 母线电压
BUS_VOLTAGE_MIN = 0                     # 母线电压最小值
BUS_VOLTAGE_MAX = 65535                 # 母线电压最大值

# 锁轴持续时间
LOCK_HOLDING_TIME_MIN = 0               # 锁轴持续时间最小值
LOCK_HOLDING_TIME_MAX = 1500            # 锁轴持续时间最大值

# 锁轴相位
LOCK_PHASE_MIN = 0                      # 锁轴相位最小值
LOCK_PHASE_MAX = 65535                  # 锁轴相位最大值

# 上电锁轴电流上升时间
LOCK_RAISING_CURRENT_TIME_MIN = 1       # 上电锁轴电流上升时间最小值
LOCK_RAISING_CURRENT_TIME_MAX = 60      # 上电锁轴电流上升时间最大值

# 上电起动时间
POWER_ON_STARTUP_TIME_MIN = 0           # 上电起动时间最小值
POWER_ON_STARTUP_TIME_MAX = 30          # 上电起动时间最大值

# 上电自动运行
NO_POWER_ON_AUTO_RUNNING = 0            # 上电不自动运行
POWER_ON_AUTO_RUNNING = 1               # 上电自动运行

# 停车最长时间
BRAKE_MAX_TIME_MIN = 100                # 停车最长时间最小值
BRAKE_MAX_TIME_MAX = 1000               # 停车最长时间最大值

# 电流环上电自整定
NO_CURRENT_LOOP_AUTO_ADJUST = 0         # 上电不自整定
CURRENT_LOOP_AUTO_ADJUST = 1            # 上电自整定

# 485 波特率
BUADRATE_2400 = 0
BUADRATE_4800 = 1
BUADRATE_9600 = 2
BUADRATE_19200 = 3
BUADRATE_38400 = 4
BUADRATE_57600 = 5
BUADRATE_115200 = 6

# 485 数据类型选择
BYTE_8_PARITY_EVEN_STOPBITS_2 = 0       # 8 位数据，偶校验，2 个停止位
BYTE_8_PARITY_ODD_STOPBITS_2 = 0        # 8 位数据，奇校验，2 个停止位
BYTE_8_PARITY_EVEN_STOPBITS_1 = 0       # 8 位数据，偶校验，1 个停止位
BYTE_8_PARITY_ODD_STOPBITS_1 = 0        # 8 位数据，奇校验，1 个停止位
BYTE_8_PARITY_NONE_STOPBITS_1 = 0       # 8 位数据，无校验，1 个停止位
BYTE_8_PARITY_NONE_STOPBITS_2 = 0       # 8 位数据，无校验，2 个停止位

# 485 控制命令字
CONTROL_WORD_MIN = 0                    # 485 控制命令字最小值
CONTROL_WORD_MAX = 32767                # 485 控制命令字最大值

# 485 通讯位延迟
COMM_BYTE_DELAY_MIN = 15                # 485 通讯位延迟最小值
COMM_BYTE_DELAY_MAX = 100               # 485 通讯位延迟最大值

# 待机时间
STANDBY_TIME_MIN = 10                   # 待机时间最小值
STANDBY_TIME_MAX = 65535                # 待机时间最大值

# 试运行（JOG）速度指令
TEST_RUN_VELOCITY_CMD_MIN = 0           # 试运行（JOG）速度指令最小值
TEST_RUN_VELOCITY_CMD_MAX = 5000        # 试运行（JOG）速度指令最大值

# 试运行（JOG）等待间隔
TEST_RUN_INTERVAL_MIN = 0               # 试运行（JOG）等待间隔最小值
TEST_RUN_INTERVAL_MAX = 10000           # 试运行（JOG）等待间隔最大值

# 试运行循环次数
TEST_RUN_LOOP_TIMES_MIN = 0             # 试运行循环次数最小值
TEST_RUN_LOOP_TIMES_MAX = 30000         # 试运行循环次数最大值

# 试运行（JOG）加减速时间
TEST_RUN_ACCELERATION_TIME_MIN = 0      # 试运行（JOG）加减速时间最小值
TEST_RUN_ACCELERATION_TIME_MAX = 10000  # 试运行（JOG）加减速时间最大值

# 编码器分辨率
ENCODER_RESOLUTION_MIN = 200            # 编码器分辨率最小值
ENCODER_RESOLUTION_MAX = 20000          # 编码器分辨率最大值

# 反电势系数
BACK_EMF_COEFFICIENT_MIN = 0            # 反电势系数最小值
BACK_EMF_COEFFICIENT_MAX = 32767        # 反电势系数最大值

# 电流环比例增益 P
CURRENT_LOOP_KP_MIN = 0                 # 电流环比例增益 P最小值
CURRENT_LOOP_KP_MAX = 3000              # 电流环比例增益 P最大值

# 电流环积分增益 I
CURRENT_LOOP_KI_MIN = 0                 # 电流环积分增益 I最小值
CURRENT_LOOP_KI_MAX = 1500              # 电流环积分增益 I最大值

# 电流环增益调整比例
CURRENT_LOOP_GAIN_MIN = 0               # 电流环增益调整比例最小值
CURRENT_LOOP_GAIN_MAX = 1024            # 电流环增益调整比例最大值

# 电流环 Kc
CURRENT_LOOP_KC_MIN = 0                 # 电流环 Kc最小值
CURRENT_LOOP_KC_MAX = 1024              # 电流环 Kc最大值

# 过压阀值
OVER_VOLTAGE_THRESHOLD_MIN = 0         # 电流环 Kc最小值
OVER_VOLTAGE_THRESHOLD_MAX = 1000      # 电流环 Kc最大值

# 运行状态
STATUS_ERROR = 1                # 故障
STATUS_ENABLE = 2               # 使能
STATUS_RUNNING = 4              # 运行
STATUS_INVALID = 8              # 无效
STATUS_CMD_COMPELETE = 16       # 指令完成
STATUS_PATH_COMPELETE = 32      # 路径完成
STATUS_HOMING_COMPELETE = 64    # 回零完成

# 辅助功能 控制字
CONTROL_WORD_RESET_CURRENT_ERROR = 0x1111       # 复位当前报警
CONTROL_WORD_RESET_ERROR = 0x1122               # 复位历史报警
CONTROL_WORD_SAVE_TO_EEPROM = 0x2211            # 保存所有参数到 EEPROM
CONTROL_WORD_INITIALIZE = 0x2222                # 参数初始化（不含电机参数）
CONTROL_WORD_RESTORE_FACTORY_SETTINGS = 0x2233  # 所有参数恢复到出厂值
CONTROL_WORD_SAVE_MAPPING_TO_EEPROM = 0x2244    # 保持所有映射参数进 EEPROM

# 辅助功能 保存参数状态字
STATUS_WORD_DEFAULT = 0x1111                    # 默认数值
STATUS_WORD_SAVE_SUCCESS = 0x5555               # 保存成功
STATUS_WORD_SAVE_FAULT = 0xAAAA                 # 保存失败

# 报警信息参数
ERROR_OVER_CURRENT = 0x0001                     # 过流
ERROR_OVER_VOLTAGE = 0x0002                     # 过压
ERROR_CURRENT_SAMPLE_LOOP = 0x0040              # 电流采样回路故障
ERROR_LOCK_LOSS_PHASE = 0x0080                  # 锁轴（缺相）故障
ERROR_EEPROM = 0x0200                           # EEPROM 故障
ERROR_AUTO_ADJUST = 0x0100                      # 参数自整定故障
ERROR_OVER_TOLERANCE = 0x0020                   # 超差报警
ERROR_ENCODER_BROKEN_WIRE = 0x0000              # 编码器断线检测报警 !!!故障码为0
ERROR_INPUT_IO_SETUP = 0x0000                   # 输入 IO 配置重复报警 !!!故障码为0

# PR回零
# 回零方向
HOMING_DIRECTION_NEGATIVE = 0       # 反向
HOMING_DIRECTION_POSITIVE = 1       # 正向
# 回零后是否移动到指定位置
HOMING_NO_TO_REST = 0               # 回零后不移动到指定位置
HOMING_TO_REST = 2                  # 回零后不移动到指定位置
# 回零模式(对地址0x6002写入0x21可以当前点设为零)
HOMING_MODE_LIMIT = 0               # 限位回零
HOMING_MODE_ZERO = 4                # 原点回零
HOMING_MODE_SINGLE_Z = 8            # 单圈Z回零
HOMING_MODE_TORQUE = HOMING_MODE_ZERO | HOMING_MODE_SINGLE_Z    # 力矩回零
HOMING_MODE_CURRENT = 32            # 以当前点作为原点
HOMING_MODE_WITH_Z_SIGNAL = 256     # 回零带Z信号
HOMING_MODE_WITHOUT_Z_SIGNAL = 0    # 回零不带Z信号

# PR控制设置
CONTROL_PARAM_RISING_EDGE_TRIGGER = 0       # 上升沿触发
CONTROL_PARAM_BILATERAL_TRIGGER = 1         # 双边沿触发
CONTROL_PARAM_SOFTWARE_LIMIT_INVALID = 0    # 软件限位无效
CONTROL_PARAM_SOFTWARE_LIMIT_VALID = 2      # 软件限位有效
CONTROL_PARAM_POWER_ON_HOMING_INVALID = 0   # 上电回零无效
CONTROL_PARAM_POWER_ON_HOMING_VALID = 4     # 上电回零有效
CONTROL_PARAM_LEVEL_TRIGGER_INVALID = 0     # 电平触发无效
CONTROL_PARAM_LEVEL_TRIGGER_VALID = 16      # 电平触发有效(电平触发有效情况下，Bit0的触发方式和485通讯触发都将无效)

# 触发寄存器
TRIGGER_PATH0 = 0x0010                      # 0段路径定位
TRIGGER_PATH1 = 0x0011                      # 1段路径定位
TRIGGER_PATH2 = 0x0012                      # 2段路径定位
TRIGGER_PATH3 = 0x0013                      # 3段路径定位
TRIGGER_PATH4 = 0x0014                      # 4段路径定位
TRIGGER_PATH5 = 0x0015                      # 5段路径定位
TRIGGER_PATH6 = 0x0016                      # 6段路径定位
TRIGGER_PATH7 = 0x0017                      # 7段路径定位
TRIGGER_PATH8 = 0x0018                      # 8段路径定位
TRIGGER_PATH9 = 0x0019                      # 9段路径定位
TRIGGER_PATH10 = 0x001A                     # 10段路径定位
TRIGGER_PATH11 = 0x001B                     # 11段路径定位
TRIGGER_PATH12 = 0x001C                     # 12段路径定位
TRIGGER_PATH13 = 0x001D                     # 13段路径定位
TRIGGER_PATH14 = 0x001E                     # 14段路径定位
TRIGGER_PATH15 = 0x001F                     # 15段路径定位
TRIGGER_HOMING = 0x0020                     # 回零
TRIGGER_MANUAL_HOMING = 0x0021              # 当前位置手动设零
TRIGGER_ESTOP = 0x0040                      # 急停
TRIGGER_IO_DISABLE = 0x0000                 # 关闭IO组合触发
TRIGGER_IO_ENABLE_AND_HOMING = 0x0001       # 开启 IO 组合触发，回零OK 才有效
TRIGGER_IO_ENABLE_AND_NO_HOMING = 0x0002    # 开启 IO 组合触发，不用回零

# 读取
TRIGGER_READ_DEFAULT = 0x0000               # 表示定位完成，可接收新数据
TRIGGER_READ_PATH0_RUNNING = 0x0100         # 0段路径运行中
TRIGGER_READ_PATH1_RUNNING = 0x0101         # 1段路径运行中
TRIGGER_READ_PATH2_RUNNING = 0x0102         # 2段路径运行中
TRIGGER_READ_PATH3_RUNNING = 0x0103         # 3段路径运行中
TRIGGER_READ_PATH4_RUNNING = 0x0104         # 4段路径运行中
TRIGGER_READ_PATH5_RUNNING = 0x0105         # 5段路径运行中
TRIGGER_READ_PATH6_RUNNING = 0x0106         # 6段路径运行中
TRIGGER_READ_PATH7_RUNNING = 0x0107         # 7段路径运行中
TRIGGER_READ_PATH8_RUNNING = 0x0108         # 8段路径运行中
TRIGGER_READ_PATH9_RUNNING = 0x0109         # 9段路径运行中
TRIGGER_READ_PATH10_RUNNING = 0x010A        # 10段路径运行中
TRIGGER_READ_PATH11_RUNNING = 0x010B        # 11段路径运行中
TRIGGER_READ_PATH12_RUNNING = 0x010C        # 12段路径运行中
TRIGGER_READ_PATH13_RUNNING = 0x010D        # 13段路径运行中
TRIGGER_READ_PATH14_RUNNING = 0x010E        # 14段路径运行中
TRIGGER_READ_PATH15_RUNNING = 0x010F        # 15段路径运行中
TRIGGER_READ_WAITING = 0x0200               # 表示指令完成等待定位。

# 运动模式路径
MOTION_MODE_TYPE_NONE = 0                   # 无动作
MOTION_MODE_TYPE_POSITION = 1               # 位置定位
MOTION_MODE_TYPE_VELOCITY = 2               # 速度运行
MOTION_MODE_TYPE_HOMING = 3                 # 回零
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

# 基本参数寄存器
BASE_REGISTER_PULSE_COUNT = 0x0001                                  # 指令脉冲数/转
BASE_REGISTER_LOOP_MODE = 0x0003                                    # 开闭环模式选择
BASE_REGISTER_CTRL_MODE_AND_CMD_SOURCE = 0x0005                     # 控制模式及指令来源设置 !!!参数无效
BASE_REGISTER_MOTOR_DIRECTION = 0x0007                              # 电机运行方向
BASE_REGISTER_MOTOR_INDUCTANCE = 0x0009                             # 电机电感值 !!!参数无效
BASE_REGISTER_MAX_TRACKING_ERROR = 0x000B                           # 跟踪误差最大值
BASE_REGISTER_FORCED_ENABLE = 0x000F                                # 强制使能
BASE_REGISTER_POSITION_LOOP_KP = 0x0051                             # 位置环 Kp
BASE_REGISTER_VELOCITY_LOOP_KI = 0x0053                             # 速度环 KI
BASE_REGISTER_VELOCITY_LOOP_KP = 0x0055                             # 速度环 Kp
BASE_REGISTER_POSITION_LOOP_KPH = 0x0065                            # 位置环 KpH
BASE_REGISTER_PULSE_FILTERING_TIME = 0x00A1                         # 指令脉冲滤波时间
BASE_REGISTER_OPEN_TO_CLOSE_VEL_THRESHOLD = 0x00A3                  # 开环切到闭环速度阀值
BASE_REGISTER_CLOSE_TO_OPEN_VEL_THRESHOLD = 0x00A5                  # 闭环切到开环速度阀值
BASE_REGISTER_OPEN_TO_CLOSE_DELAY = 0x00A7                          # 开环切到闭环延时
BASE_REGISTER_CLOSE_TO_OPEN_DELAY = 0x00A9                          # 闭环切到开环延时
BASE_REGISTER_CLOSE_TO_OPEN_FEEDBACK_VEL_THRESHOLD = 0x00A9         # 闭切到开环反馈速度阀值
BASE_REGISTER_LEAD_ANGLE_SWITCH = 0x00AD                            # 静止时超前角切换
BASE_REGISTER_DI1 = 0x145                                           # DI1 输入口 1
BASE_REGISTER_DI2 = 0x147                                           # DI2 输入口 2
BASE_REGISTER_DI3 = 0x149                                           # DI3 输入口 3
BASE_REGISTER_DI4 = 0x14B                                           # DI4 输入口 4
BASE_REGISTER_DI5 = 0x14D                                           # DI5 输入口 5
BASE_REGISTER_DI6 = 0x14F                                           # DI6 输入口 6
BASE_REGISTER_DI7 = 0x151                                           # DI7 输入口 7
BASE_REGISTER_DO1 = 0x157                                           # DO1 输出口 1
BASE_REGISTER_DO2 = 0x159                                           # DO2 输出口 2
BASE_REGISTER_DO3 = 0x15B                                           # DO3 输出口 3
BASE_REGISTER_BRAKE_RELEASE_DELAY = 0x0167                          # 抱闸松开的延时
BASE_REGISTER_BRAKE_HOLD_DELAY = 0x0169                             # 抱闸吸合的延时
BASE_REGISTER_BRAKE_HOLD_VEL_THRESHOLD = 0x016B                     # 抱闸吸合速度阀值
BASE_REGISTER_ERROR_DETECTION = 0x016D                              # 故障检测选择
BASE_REGISTER_MOTOR_COMPELETE_ERROR = 0x0171                        # 到位时位置误差设定
BASE_REGISTER_MOTOR_COMPELETE_ANTI_JITTER_DELAY = 0x0173            # 到位时位置误差软件消抖延时
BASE_REGISTER_ZERO_VEL_THRESHOLD = 0x0175                           # 零速度阀值
BASE_REGISTER_BUS_VOLTAGE = 0x0177                                  # 母线电压
BASE_REGISTER_INPUT_IO_STATUS = 0x0179                              # 输入 IO 状态(Bit0-Bit6 ：DI1-DI7)
BASE_REGISTER_OUTPUT_IO_STATUS = 0x017B                             # 输出 IO 状态(Bit0-Bit2 ：DO1-DO3)
BASE_REGISTER_DIAL_STATUS = 0x0187                                  # 拨码状态
BASE_REGISTER_MOTOR_PEAK_CURRENT = 0x0191                           # 电机峰值电流
BASE_REGISTER_CLOSE_LOOP_HOLDING_CURRENT_PERCENT = 0x193            # 闭环保持电流百分比
BASE_REGISTER_OPEN_LOOP_HOLDING_CURRENT_PERCENT = 0x195             # 开环保持电流百分比
BASE_REGISTER_LOCK_CURRENT_PERCENT = 0x197                          # 上电锁轴电流百分比
BASE_REGISTER_LOCK_HOLDING_TIME = 0x0199                            # 锁轴持续时间
BASE_REGISTER_LOCK_PHASE = 0x019B                                   # 锁轴相位
BASE_REGISTER_LOCK_RAISING_CURRENT_TIME = 0x019F                    # 上电锁轴电流上升时间
BASE_REGISTER_POWER_ON_STARTUP_TIME = 0x01A1                        # 上电起动时间
BASE_REGISTER_POWER_ON_AUTO_RUNNING = 0x01A3                        # 上电自动运行
BASE_REGISTER_BRAKE_MAX_TIME = 0x01A5                               # 停车最长时间
BASE_REGISTER_CURRENT_LOOP_AUTO_ADJUST = 0x01AB                     # 电流环上电自整定
BASE_REGISTER_485_BUADRATE = 0x01BD                                 # 485 波特率
BASE_REGISTER_485_ID = 0x01BF                                       # 485 ID(0-127)
BASE_REGISTER_485_DATA_TYPE = 0x01C1                                # 485 数据类型选择
BASE_REGISTER_485_CONTROL_WORD = 0x01C3                             # 485 控制命令字
BASE_REGISTER_485_COMM_BYTE_DELAY = 0x01C5                          # 485 通讯位延迟
BASE_REGISTER_STANDBY_TIME = 0x01D1                                 # 待机时间
BASE_REGISTER_STANDBY_CURRENT_PERCENT = 0x01D3                      # 待机电流百分比
BASE_REGISTER_TEST_RUN_VELOCITY_CMD = 0x01E1                        # 试运行（JOG）速度指令
BASE_REGISTER_TEST_RUN_INTERVAL = 0x01E3                            # 试运行（JOG）等待间隔
BASE_REGISTER_TEST_RUN_LOOP_TIMES = 0x01E5                          # 试运行循环次数
BASE_REGISTER_TEST_RUN_ACCELERATION_TIME = 0x01E7                   # 试运行（JOG）加减速时间
BASE_REGISTER_VERSION = 0x01FF                                      # 版本信息 !!!无效
BASE_REGISTER_VERSION2 = 0x0201                                     # 版本信息 !!!无效
BASE_REGISTER_MOTOR_TYPE = 0x0231                                   # 电机类型选择 !!!无效
BASE_REGISTER_ENCODER_RESOLUTION = 0x0233                           # 编码器分辨率
BASE_REGISTER_BACK_EMF_COEFFICIENT = 0x0235                         # 反电势系数
BASE_REGISTER_CURRENT_LOOP_KP = 0x0237                              # 电流环比例增益 P
BASE_REGISTER_CURRENT_LOOP_KI = 0x0239                              # 电流环积分增益 I
BASE_REGISTER_CURRENT_LOOP_GAIN = 0x023B                            # 电流环增益调整比例
BASE_REGISTER_CURRENT_LOOP_KC = 0x023D                              # 电流环 Kc
BASE_REGISTER_WEAK_MAGNETIC_COEFFICIENT0 = 0x023F                   # 弱磁系数 0 !!!无效
BASE_REGISTER_WEAK_MAGNETIC_COEFFICIENT1 = 0x0241                   # 弱磁系数 1 !!!无效
BASE_REGISTER_OVER_VOLTAGE_THRESHOLD = 0x0243                       # 过压阀值
# 状态监控参数
STATUS_REGISTER_RUNNING_STATUS = 0x1003                             # 运行状态
# 辅助功能参数
# 通过发送控制字启动相关功能，
# 通过查询状态字判断完成情况。状态字被读取后自动恢复到初态
AUXILIARY_CONTROL_WORD = 0x1801                                     # 控制字
# 保存参数状态字
# 首次上电后，没有执行过任何保存指令时，该值也是 0x1111。执行保存指令后，首次读取是0x5555，之后又变回 0x1111
AUXILIARY_STATUS_WORD = 0x1901                                      # 保存参数状态字
# 报警信息参数
ERROR_REGISTER = 0x2203                                             # 报警信息参数
# PR 功能
# 回零/回原点
PR_HOMING_MODE = 0x600A                                             # 回零模式
# 原点信号在坐标轴上的位置
PR_HOMING_ZERO_POSITION_H = 0x600B                                  # 零位位置H
PR_HOMING_ZERO_POSITION_L = 0x600C                                  # 零位位置L
# 回零后，电机移动到指定位置停止。若回零模式bit1 使能，则回零后移动到该绝对位置。
PR_HOMING_STANDBY_POSITION_H = 0x600D                               # 回零停止位置 H
PR_HOMING_STANDBY_POSITION_L = 0x600E                               # 回零停止位置 L
PR_HOMING_FIRST_VELOCITY = 0x600F                                   # 回零的第一段速度，单位rpm
PR_HOMING_SECOND_VELOCITY = 0x6010                                  # 回零的第二段速度，单位rpm
PR_HOMING_ACCELERATION = 0x6011                                     # 回零的加速度，单位ms/1000rpm
PR_HOMING_DECELERATION = 0x6012                                     # 回零的减速度，单位ms/1000rpm
PR_HOMING_TORQUE_TIME = 0x6013                                      # 力矩回零的力矩保留时间，单位ms
PR_HOMING_TORQUE_ZERO = 0x6014                                      # 力矩回零模式的力值，步进为设置的电流百分比，单位%
# 限位、JOG 和急停功能
PR_FUNCTION_CONTROL_PARAM = 0x6000                                  # PR 控制参数(Bit1：软件限位是否有效)
PR_FUNCTION_POSITIVE_LIMIT_H = 0x6006                               # 正限位 H(软件限位正向位置高位)
PR_FUNCTION_POSITIVE_LIMIT_L = 0x6007                               # 正限位 L(软件限位正向位置低位)
PR_FUNCTION_NEGATIVE_LIMIT_H = 0x6008                               # 负限位 H(软件限位反向位置高位)
PR_FUNCTION_NEGATIVE_LIMIT_L = 0x6009                               # 负限位 L(软件限位反向位置低位)
PR_FUNCTION_LIMIT_STOP_TIME = 0x6016                                # 限位急停时间(限位后的减速时间，单位：ms)
PR_FUNCTION_ESTOP_TIME = 0x6017                                     # STOP 急停时间(急停后的减速时间，单位：ms)
PR_FUNCTION_JOG_VELOCITY_2 = 0x6026                                 # JOG 速度 2(单位rpm)
PR_FUNCTION_JOG_VELOCITY = 0x6027                                   # JOG 速度(单位rpm)
PR_FUNCTION_JOG_ACCELERATION = 0x6028                               # JOG 加速时间(单位ms/1000rpm)
PR_FUNCTION_JOG_DECELERATION = 0x6029                               # JOG 减速时间(单位ms/1000rpm)
PR_FUNCTION_CMD_POSITION_H = 0x602A                                 # 命令位置 H(只读，高16 位（0-65535）)
PR_FUNCTION_CMD_POSITION_L = 0x602B                                 # 命令位置 L(只读，低16 位（0-65535）)
PR_FUNCTION_MOTOR_POSITION_H = 0x602C                               # 电机位置 H(只读，高16 位（0-65535）)
PR_FUNCTION_MOTOR_POSITION_L = 0x602D                               # 电机位置 L(只读，低16 位（0-65535）)
PR_FUNCTION_DI1 = 0x0145                                            # 输入 DI1
PR_FUNCTION_DI2 = 0x0147                                            # 输入 DI2
PR_FUNCTION_DI3 = 0x0149                                            # 输入 DI3
PR_FUNCTION_DI4 = 0x014B                                            # 输入 DI4
PR_FUNCTION_DI5 = 0x014D                                            # 输入 DI5
PR_FUNCTION_DI6 = 0x014F                                            # 输入 DI6
PR_FUNCTION_DI7 = 0x0151                                            # 输入 DI7
# 触发方式
PR_TRIGGER_REGISTER = 0x6002                                        # 触发寄存器
PR_TRIGGER_IO = 0x601A                                              # IO组合触发方式
# 触发路径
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
