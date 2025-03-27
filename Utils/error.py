# -*- coding: utf-8 -*-
from Utils.defines import *

########################################################################################################################
############################################### Error defination #######################################################
########################################################################################################################
XIMAGING_OK                                     = "EC-24-0000" # everything is ok(0)
XIMAGING_ERROR_TOKEN                            = "EC-24-0001" # illegal token
XIMAGING_ERROR_ILLEGAL_ARGUMENT                 = "EC-24-0002" # 错误的接口参数
XIMAGING_ERROR_FUNCTION_INVALID                 = "EC-24-0003" # 接口方法不存在

XIMAGING_ERROR_FROZEN                           = "EC-24-1000" # 无法执行异常
XIMAGING_ERROR_EXECUTE                          = "EC-24-1001" # 执行异常
XIMAGING_ERROR_INIT                             = "EC-24-1002" # 初始化异常
XIMAGING_ERROR_PARAMS                           = "EC-24-1003" # 参数异常
XIMAGING_ERROR_ESTOP                            = "EC-24-1004" # 机械臂急停
XIMAGING_ERROR_TYPE                             = "EC-24-1005" # 类型错误
XIMAGING_ERROR_ASSERT                           = "EC-24-1006" # 断言错误
XIMAGING_ERROR_UNAVAILABLE                      = "EC-24-1007" # 当前无效
XIMAGING_ERROR_STATUS                           = "EC-24-1010" # 状态异常
XIMAGING_ERROR_TEACHING_STATUS                  = "EC-24-1011" # 状态异常
XIMAGING_ERROR_UNKNOWN                          = "EC-24-9999" # 未知错误

XIMAGING_ERROR_SCRIPT_UNKNOWN                   = "EC-24-1100" # 未知错误
XIMAGING_ERROR_SCRIPT_RUNNING                   = "EC-24-1101" # 脚本正在运行
XIMAGING_ERROR_SCRIPT_FAILED                    = "EC-24-1102" # 脚本运行错误

XIMAGING_ERROR_DB_VERSION                       = "EC-24-1200" # 数据库版本问题
XIMAGING_ERROR_DB_FAST_FOR_STORAGE              = "EC-24-1201" # 连续的命令太快，无法存储
XIMAGING_ERROR_DB_COL_NOT_EXIST                 = "EC-24-1202" # 列未存在
XIMAGING_ERROR_DB_ADD_ELEMENT                   = "EC-24-1203" # 必须定义除id之外的所有列才能添加元素
XIMAGING_ERROR_DB_NAME_EXIST                    = "EC-24-1204" # 选择的名称已存在
XIMAGING_ERROR_DB_RESERVED                      = "EC-24-1205" # 列参数保留
XIMAGING_ERROR_DB_NO_COL_TYPE                   = "EC-24-1206" # 缺少列类型

XIMAGING_ERROR_PROJ_NAME_TYPE                   = "EC-24-1220" # 脚本名称参数错误
XIMAGING_ERROR_PROJ_CONTENT_TYPE                = "EC-24-1221" # 脚本内容参数错误
XIMAGING_ERROR_PROJ_LOAD                        = "EC-24-1222" # 数据加载错误
XIMAGING_ERROR_PROJ_DUMP                        = "EC-24-1223" # 数据写入错误
XIMAGING_ERROR_PROJ_NAME_NOT_EXIST              = "EC-24-1224" # 对应名称的工程不存在
XIMAGING_ERROR_PROJ_NAME_EXIST                  = "EC-24-1225" # 对应名称的工程已存在
XIMAGING_ERROR_PROJ_READ_PARAM                  = "EC-24-1226" # 无法读取对应的配置参数
XIMAGING_ERROR_PROJ_DIR_NOT_EXIST               = "EC-24-1227" # 路径不存在
XIMAGING_ERROR_PROJ_DIR_ILLEGAL                 = "EC-24-1228" # 路径非法
XIMAGING_ERROR_PROJ_NOT_EXIST                   = "EC-24-1229" # 工程不存在

XIMAGING_ERROR_MYSQL_PARAM                      = "EC-24-1240" # MySQL数据库连接错误
XIMAGING_ERROR_MYSQL_CONN                       = "EC-24-1241" # MySQL数据库连接错误
XIMAGING_ERROR_MYSQL_COMMIT                     = "EC-24-1242" # 提交MySQL指令错误
XIMAGING_ERROR_MYSQL_FETCH                      = "EC-24-1243" # 查询MySQL指令错误
XIMAGING_ERROR_MYSQL_ACCESS                     = "EC-24-1245" # 执行MySQL指令错误

# 2023.07.10 sjhuang add
XIMAGING_ERROR_NETWORK_ILLEGAL_NETPLAN          = "EC-24-1260" # Netplan无效设置
XIMAGING_ERROR_NETWORK_ILLEGAL_NETCARD          = "EC-24-1261" # 网卡不存在
XIMAGING_ERROR_NETWORK_ILLEGAL_IP_FORMAT        = "EC-24-1262" # IP格式不正确

# 2023.10.16 sjhuang add
XIMAGING_ERROR_APP_EXEC                         = "EC-24-1280" # App执行异常

# 2024.1.5 sjhuang add
XIMAGING_ERROR_STATELIGHT_ASSERT                = "EC-24-1300" # 断言错误
XIMAGING_ERROR_STATELIGHT_ILLPARAM              = "EC-24-1301" # 末端工具参数错误
XIMAGING_ERROR_STATELIGHT_LOAD                  = "EC-24-1302" # 末端工具加载错误
XIMAGING_ERROR_STATELIGHT_EXEC                  = "EC-24-1303" # 执行方法异常
XIMAGING_ERROR_STATELIGHT_CONFIG                = "EC-24-1304" # 末端工具文件异常

# 第三方
XIMAGING_ERROR_SEER_INIT                        = "EC-24-5200" # 仙工AGV 无法初始化
XIMAGING_ERROR_SEER_INACTIVE                    = "EC-24-5205" # 仙工AGV SEER未使能
XIMAGING_ERROR_SEER_FRAME                       = "EC-24-5210" # 仙工AGV 帧错误

XIMAGING_ERROR_SEER_API_NAVI_FAILED             = "EC-24-5215" # 仙工AGV 导航失败
XIMAGING_ERROR_SEER_API_NAVI_BLOCKED            = "EC-24-5216" # 仙工AGV 导航阻挡
XIMAGING_ERROR_SEER_API_CTRL_RELOC_FAILED       = "EC-24-5217" # 仙工AGV 重定位失败
XIMAGING_ERROR_SEER_API_CTRL_RELOC_UNEXPECTED   = "EC-24-5218" # 仙工AGV 异常重定位状态

XIMAGING_ERROR_SEER_STATUS_INIT                 = "EC-24-5250" # 仙工AGV 状态接口初始化异常
XIMAGING_ERROR_SEER_STATUS_EXEC                 = "EC-24-5251" # 仙工AGV 执行状态查询指令异常
XIMAGING_ERROR_SEER_STATUS_PARAM                = "EC-24-5252" # 仙工AGV 状态查询指令参数异常
XIMAGING_ERROR_SEER_CTRL_INIT                   = "EC-24-5260" # 仙工AGV 控制接口初始化异常
XIMAGING_ERROR_SEER_CTRL_EXEC                   = "EC-24-5261" # 仙工AGV 执行控制指令异常
XIMAGING_ERROR_SEER_CTRL_PARAM                  = "EC-24-5262" # 仙工AGV 控制指令参数异常
XIMAGING_ERROR_SEER_NAVI_INIT                   = "EC-24-5270" # 仙工AGV 导航接口初始化异常
XIMAGING_ERROR_SEER_NAVI_EXEC                   = "EC-24-5271" # 仙工AGV 执行导航指令异常
XIMAGING_ERROR_SEER_NAVI_PARAM                  = "EC-24-5272" # 仙工AGV 导航指令参数异常

XIMAGING_ERROR_YASKAWA_INIT                     = "EC-24-5300" # 安川机械臂 通讯无法初始化
XIMAGING_ERROR_YASKAWA_SEND                     = "EC-24-5301" # 安川机械臂 发送失败
XIMAGING_ERROR_YASKAWA_COMM_TYPE                = "EC-24-5302" # 安川机械臂 通讯类型错误
XIMAGING_ERROR_YASKAWA_FRAME                    = "EC-24-5303" # 安川机械臂 帧错误
XIMAGING_ERROR_YASKAWA_RECV                     = "EC-24-5304" # 安川机械臂 返回值错误
XIMAGING_ERROR_YASKAWA_REQUEST                  = "EC-24-5305" # 安川机械臂 命令请求错误
XIMAGING_ERROR_YASKAWA_PARAM                    = "EC-24-5306" # 安川机械臂 参数异常
XIMAGING_ERROR_YASKAWA_DATA_LENGTH              = "EC-24-5307" # 安川机械臂 返回值长度异常

# 自研功能
XIMAGING_ERROR_LOC_UNKNOWN                      = "EC-24-5400" # 标签定位未知错误
XIMAGING_ERROR_LOC_INITIALIZE                   = "EC-24-5401" # 标签定位初始化失败
XIMAGING_ERROR_LOC_CALIBRATE                    = "EC-24-5402" # 标签定位校准
XIMAGING_ERROR_LOC_ILLEGAL_DB                   = "EC-24-5403" # 数据库异常，无法存储
XIMAGING_ERROR_LOC_ILLEGAL_LOCATION             = "EC-24-5404" # 定位点异常，获取不到定位数据
XIMAGING_ERROR_LOC_ILLEGAL_INTRIN               = "EC-24-5405" # 内参异常

XIMAGING_ERROR_RANGING_ADDRESS                  = "EC-24-5500" # 测距传感器地址参数错误
XIMAGING_ERROR_RANGING_INITIALIZE               = "EC-24-5501" # 测距传感器初始化
XIMAGING_ERROR_RANGING_SEND_MEASURE             = "EC-24-5502" # 测距传感器发送测距指令错误
XIMAGING_ERROR_RANGING_MEASURE_TIMEOUT          = "EC-24-5503" # 测距传感器测距指令超时
XIMAGING_ERROR_RANGING_UNEXCEPTED_RETURN        = "EC-24-5504" # 测距传感器异常返回
XIMAGING_ERROR_RANGING_MEASURE                  = "EC-24-5505" # 测距传感器测量异常

XIMAGING_ERROR_DH485_EXEC                       = "EC-24-5600" # 大寰485抓手执行错误
XIMAGING_ERROR_DH485_ILLPARAM                   = "EC-24-5601" # 大寰485抓手参数错误

XIMAGING_ERROR_JODELLEPG_EXEC                   = "EC-24-5700" # 钧舵EPG 485抓手执行错误
XIMAGING_ERROR_JODELLEPG_ILLPARAM               = "EC-24-5701" # 钧舵EPG 485抓手参数错误

XIMAGING_ERROR_SUCKERSTACK_INITIALIZE           = "EC-24-5800" # 自研吸盘架 初始化失败
XIMAGING_ERROR_SUCKERSTACK_OPT_SUCK             = "EC-24-5801" # 自研吸盘架 吸动作失败
XIMAGING_ERROR_SUCKERSTACK_OPT_BLOW             = "EC-24-5802" # 自研吸盘架 吹动作失败
XIMAGING_ERROR_SUCKERSTACK_EVENT                = "EC-24-5809" # 自研吸盘架 异常事件上报

XIMAGING_ERROR_HITBOTEPG_EXEC                   = "EC-24-5900" # 慧灵EPG 485抓手执行错误
XIMAGING_ERROR_HITBOTEPG_ILLPARAM               = "EC-24-5901" # 慧灵EPG 485抓手参数错误

XIMAGING_ERROR_DHTCP_EXEC                       = "EC-24-6000" # 大寰485转TCP抓手执行错误
XIMAGING_ERROR_DHTCP_ILLPARAM                   = "EC-24-6001" # 大寰485转TCP抓手参数错误


########################################################################################################################
class BaseError(Exception):
    __qualname__ = 'BaseError'

    def __init__(self, message_title, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        self.message_title = message_title
        self.message_code = message_code
        self.message_text = message_text
        self.troubleshoot = troubleshoot
        self.status = status

    @property
    def message(self):
        return str(self.message_text)
        # return "[ES: %s][TR: %s]%s %s: %s" % (str(self.status), str(self.troubleshoot),
        #                                       str(self.message_title), str(self.message_code), str(self.message_text))


class InitError(BaseError):
    __qualname__ = 'InitError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'InitError', message_code, message_text, troubleshoot, status)


class CommError(BaseError):
    __qualname__ = 'CommError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'CommError', message_code, message_text, troubleshoot, status)


class DllError(BaseError):
    __qualname__ = 'DllError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'DllError', message_code, message_text, troubleshoot, status)


class AssertError(BaseError):
    __qualname__ = 'AssertError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'AssertError', message_code, message_text, troubleshoot, status)


class ExecuteError(BaseError):
    __qualname__ = 'ExecuteError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'ExecuteError', message_code, message_text, troubleshoot, status)


class ConfigError(BaseError):
    __qualname__ = 'ConfigError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'ConfigError', message_code, message_text, troubleshoot, status)


class ValueError(BaseError):
    __qualname__ = 'ValueError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'ValueError', message_code, message_text, troubleshoot, status)


class ParamError(BaseError):
    __qualname__ = 'ParamError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'ParamError', message_code, message_text, troubleshoot, status)


class ScriptError(BaseError):
    __qualname__ = 'ScriptError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'ScriptError', message_code, message_text, troubleshoot, status)


class StorageError(BaseError):
    __qualname__ = 'StorageError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'StorageError', message_code, message_text, troubleshoot, status)


class AppError(BaseError):
    __qualname__ = 'AppError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT, status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'AppError', message_code, message_text, troubleshoot, status)


########################################################################################################################
class FAOError(BaseError):
    __qualname__ = 'FAOError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT):
        BaseError.__init__(self, 'FAOError', message_code, message_text, troubleshoot)
