########################################################################################################################
############################################### Error defination #######################################################
########################################################################################################################
XIMAGING_OK                                     = "EC-25-0000" # everything is ok(0)
XIMAGING_ERROR_TOKEN                            = "EC-25-0001" # illegal token
XIMAGING_ERROR_ILLEGAL_ARGUMENT                 = "EC-25-0002" # 错误的接口参数
XIMAGING_ERROR_FUNCTION_INVALID                 = "EC-25-0003" # 接口方法不存在

XIMAGING_ERROR_DRIVER_ASSERT                    = "EC-25-0050" # 断言错误
XIMAGING_ERROR_DRIVER_CONFIG                    = "EC-25-0051" # 驱动配置文件异常
XIMAGING_ERROR_DRIVER_INIT                      = "EC-25-0052" # 初始化异常
XIMAGING_ERROR_DRIVER_CONN                      = "EC-25-0053" # 驱动连接异常
XIMAGING_ERROR_DRIVER_COMM                      = "EC-25-0054" # 驱动通讯异常
XIMAGING_ERROR_DRIVER_ILLFUNC                   = "EC-25-0055" # 方法异常
XIMAGING_ERROR_DRIVER_ILLPARAM                  = "EC-25-0056" # 参数异常
XIMAGING_ERROR_DRIVER_EXECUTE                   = "EC-25-0057" # 指令执行异常
XIMAGING_ERROR_DRIVER_MOTION_FAULT              = "EC-25-0058" # 电机运动时报错
XIMAGING_ERROR_DRIVER_MOTION_TIMEOUT            = "EC-25-0059" # 电机运动时超时
XIMAGING_ERROR_DRIVER_MOTION_LOST_TIMING        = "EC-25-0060" # 电机运动丢步
XIMAGING_ERROR_DRIVER_CONFLICT                  = "EC-25-0061" # 运动状态冲突
XIMAGING_ERROR_DRIVER_COLLISION                 = "EC-25-0062" # 机器人出现碰撞

XIMAGING_ERROR_KINEMATIC_ASSERT                 = "EC-25-0100" # 断言错误
XIMAGING_ERROR_KINEMATIC_ILLPARAM               = "EC-25-0101" # 解算参数错误
XIMAGING_ERROR_KINEMATIC_LOAD                   = "EC-25-0102" # 解算模块加载错误
XIMAGING_ERROR_KINEMATIC_FORWARD                = "EC-25-0103" # 正解异常
XIMAGING_ERROR_KINEMATIC_INVERSE                = "EC-25-0104" # 逆解异常
XIMAGING_ERROR_KINEMATIC_NO_SOLUTION            = "EC-25-0105" # 无逆解结果
XIMAGING_ERROR_KINEMATIC_EXEC                   = "EC-25-0106" # 执行方法异常

XIMAGING_ERROR_DYNAMICS_ASSERT                  = "EC-25-0120" # 断言错误
XIMAGING_ERROR_DYNAMICS_ILLPARAM                = "EC-25-0121" # 动力学参数错误
XIMAGING_ERROR_DYNAMICS_LOAD                    = "EC-25-0122" # 动力学模块加载错误
XIMAGING_ERROR_DYNAMICS_EXEC                    = "EC-25-0123" # 执行方法异常

XIMAGING_ERROR_EOAT_ASSERT                      = "EC-25-0150" # 断言错误
XIMAGING_ERROR_EOAT_ILLPARAM                    = "EC-25-0151" # 末端工具参数错误
XIMAGING_ERROR_EOAT_LOAD                        = "EC-25-0152" # 末端工具加载错误
XIMAGING_ERROR_EOAT_EXEC                        = "EC-25-0153" # 执行方法异常
XIMAGING_ERROR_EOAT_CONFIG                      = "EC-25-0154" # 末端工具文件异常

XIMAGING_ERROR_STATELIGHT_ASSERT                = "EC-25-0200" # 断言错误
XIMAGING_ERROR_STATELIGHT_ILLPARAM              = "EC-25-0201" # 末端工具参数错误
XIMAGING_ERROR_STATELIGHT_LOAD                  = "EC-25-0202" # 末端工具加载错误
XIMAGING_ERROR_STATELIGHT_EXEC                  = "EC-25-0203" # 执行方法异常
XIMAGING_ERROR_STATELIGHT_CONFIG                = "EC-25-0204" # 末端工具文件异常

XIMAGING_ERROR_TRAJECTORY_ASSERT                = "EC-25-0250" # 断言错误
XIMAGING_ERROR_TRAJECTORY_ILLPARAM              = "EC-25-0251" # 轨迹参数错误
XIMAGING_ERROR_TRAJECTORY_LOAD                  = "EC-25-0252" # 轨迹模块加载错误
XIMAGING_ERROR_TRAJECTORY_EXEC                  = "EC-25-0254" # 执行方法异常

XIMAGING_ERROR_COLLISION_ASSERT                 = "EC-25-0300" # 断言错误
XIMAGING_ERROR_COLLISION_ILLPARAM               = "EC-25-0301" # 碰撞参数错误
XIMAGING_ERROR_COLLISION_LOAD                   = "EC-25-0302" # 碰撞模块加载错误
XIMAGING_ERROR_COLLISION_EXEC                   = "EC-25-0304" # 执行方法异常

XIMAGING_ERROR_FROZEN                           = "EC-25-1000" # 无法执行异常
XIMAGING_ERROR_EXECUTE                          = "EC-25-1001" # 执行异常
XIMAGING_ERROR_INIT                             = "EC-25-1002" # 初始化异常
XIMAGING_ERROR_NO_INIT                          = "EC-25-1003" # 未初始化
XIMAGING_ERROR_PARAMS                           = "EC-25-1004" # 参数异常
XIMAGING_ERROR_ESTOP                            = "EC-25-1005" # 机械臂急停
XIMAGING_ERROR_TYPE                             = "EC-25-1006" # 类型错误
XIMAGING_ERROR_ASSERT                           = "EC-25-1007" # 断言错误
XIMAGING_ERROR_CONFIG                           = "EC-25-1008" # 配置文件异常
XIMAGING_ERROR_CALIB                            = "EC-25-1009" # 未校准
XIMAGING_ERROR_LOAD                             = "EC-25-1010" # 未加载
XIMAGING_ERROR_UNKNOWN                          = "EC-25-9999" # 未知错误

XIMAGING_ERROR_UNIT_ADD                         = "EC-25-2000" # 加数异常
XIMAGING_ERROR_UNIT_RADD                        = "EC-25-2001" # 被加数异常
XIMAGING_ERROR_UNIT_SUB                         = "EC-25-2002" # 减数异常
XIMAGING_ERROR_UNIT_RSUB                        = "EC-25-2003" # 被减数异常
XIMAGING_ERROR_UNIT_MUL                         = "EC-25-2004" # 乘法异常
XIMAGING_ERROR_UNIT_RMUL                        = "EC-25-2005" # 被乘法异常
XIMAGING_ERROR_UNIT_FMT                         = "EC-25-2006" # 格式异常
XIMAGING_ERROR_UNIT_UM                          = "EC-25-2007" # 模式异常
XIMAGING_ERROR_UNIT_DIV                         = "EC-25-2008" # 被除法异常
XIMAGING_ERROR_UNIT_POW                         = "EC-25-2009" # 乘方异常

XIMAGING_ERROR_DH485_EXEC                       = "EC-25-5000" # 大寰485抓手执行错误
XIMAGING_ERROR_DH485_ILLPARAM                   = "EC-25-5001" # 大寰485抓手参数错误

XIMAGING_ERROR_JODELLEPGCAN_EXEC                = "EC-25-5020" # 钧舵EPG-CAN抓手执行错误
XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM            = "EC-25-5021" # 钧舵EPG-CAN抓手参数错误


########################################################################################################################
class OmniError(Exception):
    __qualname__ = 'OmniError'

    def __init__(self, message_title, message_code, message_text):
        self.message_title = message_title
        self.message_code = message_code
        self.message_text = message_text

    @property
    def message(self):
        return "%s %s: %s" % (str(self.message_title), str(self.message_code), str(self.message_text))


class ConnError(OmniError):
    __qualname__ = 'ConnError'

    def __init__(self, message_code, message_text):
        OmniError.__init__(self, 'ConnError', message_code, message_text)


class CommError(OmniError):
    __qualname__ = 'CommError'

    def __init__(self, message_code, message_text):
        OmniError.__init__(self, 'CommError', message_code, message_text)


class DllError(OmniError):
    __qualname__ = 'DllError'

    def __init__(self, message_code, message_text):
        OmniError.__init__(self, 'DllError', message_code, message_text)


class AssertError(OmniError):
    __qualname__ = 'AssertError'

    def __init__(self, message_code, message_text):
        OmniError.__init__(self, 'AssertError', message_code, message_text)


class ExecuteError(OmniError):
    __qualname__ = 'ExecuteError'

    def __init__(self, message_code, message_text):
        OmniError.__init__(self, 'ExecuteError', message_code, message_text)


class ConfigError(OmniError):
    __qualname__ = 'ConfigError'

    def __init__(self, message_code, message_text):
        OmniError.__init__(self, 'ConfigError', message_code, message_text)


class ParamError(OmniError):
    __qualname__ = 'ParamError'

    def __init__(self, message_code, message_text):
        OmniError.__init__(self, 'ParamError', message_code, message_text)


class UnitError(OmniError):
    __qualname__ = 'UnitError'

    def __init__(self, message_code, message_text):
        OmniError.__init__(self, 'UnitError', message_code, message_text)
