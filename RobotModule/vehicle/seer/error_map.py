# -*- coding: utf-8 -*-
SEER_NO_ERROR = 0
SEER_REQ_UNAVAILABLE = 40000 # 请求不可用
SEER_PARAM_MISSING = 40001 # 必要的请求参数缺失
SEER_PARAM_TYPE_ERROR = 40002 # 请求参数类型错误
SEER_PARAM_ILLEGAL = 40003 # 请求参数不合法
SEER_MODE_ERROR = 40004 # 运行模式错误
SEER_ILLEGAL_MAP_NAME = 40005 # 非法的地图名
SEER_PROGRAMMING_DSP = 40006 # 正在烧写固件
SEER_PROGRAM_DSP_ERROR = 40007 # 烧写固件错误
SEER_ILLEGAL_FILENAME = 40008 # 文件名非法
SEER_SHUTDOWN_ERROR = 40010 # 关机指令出现错误
SEER_REBOOT_ERROR = 40011 # 重启指令出现错误
SEER_DISPATCHING = 40012 # 调度系统控制中
SEER_ROBOD_ERROR = 40013 # robod 错误
SEER_ROBOD_WARNING = 40014 # robod 警告
SEER_MANUAL_CHARGING = 40015 # 正在手动充电，不能运动
SEER_EMC_STATUS = 40016 # 急停状态中
SEER_LOCKED = 40020 # 控制权被抢占
SEER_MAP_PARSE_ERROR_ = 40050 # 地图解析出错
SEER_MAP_NOT_EXISTS = 40051 # 地图不存在
SEER_LOAD_MAP_ERROR = 40052 # 加载地图错误
SEER_LOAD_MAPOBJ_ERROR = 40053 # 重载地图错误
SEER_EMPTY_MAP = 40054 # 空地图
SEER_FILE_NOT_EXISTS = 40055 # 文件不存在
SEER_MAP_CONVERT_ERROR = 40056 # 地图转换失败
SEER_RAWMAP_NOT_EXISTS = 40057 # 当前无可用 rawmap 文件
SEER_CALIB_FILE_NOT_EXISTS = 40058 # 当前无可用 calib 文件
SEER_AUDIO_NOT_EXISTS = 40060 # 音频文件不存在
SEER_AUDIO_PLAY_ERROR = 40061 # 播放音频出错
SEER_UPLOAD_AUDIO_ERROR = 40062 # 上传音频文件失败
SEER_AUDIO_IS_PLAYING = 40063 # 音频正在播放中
SEER_MODEL_SAVE_ERROR = 40069 # 保存模型文件出错
SEER_MODEL_PARSE_ERROR = 40070 # 模型文件解析错误
SEER_CALIBRATION_PARSE_ERROR = 40071 # 标定数据解析错误
SEER_CALIBRATION_SAVE_ERROR = 40072 # 保存标定文件出错
SEER_CALIBRATION_CLEAR_ERROR = 40073 # 清除标定数据出错
SEER_REQ_TIMEOUT = 40100 # 请求执行超时
SEER_REQ_FORBIDDEN = 40101 # 请求被禁止
SEER_ROBOT_BUSY = 40102 # 机器人繁忙
SEER_ROBOT_INTERNAL_ERROR = 40199 # 内部错误
SEER_TASKLIST_PARSE_ERROR = 40200 # 解析任务链错误
SEER_ILLEGAL_TASKLIST_NAME = 40201 # 任务链名字非法
SEER_TASKLIST_NOT_EXISTS = 40202 # 任务链不存在
SEER_TASKLIST_EXECUTING = 40203 # 任务链正在执行中
SEER_SET_PARAM_TYPE_ERROR = 40300 # 设置参数类型错误
SEER_SET_PARAM_NOT_EXISTS = 40301 # 设置的参数不存在
SEER_SET_PARAM_ERROR = 40302 # 设置参数出错
SEER_SAVE_PARAM_TYPE_ERROR = 40310 # 设置并保存参数类型错误
SEER_SAVE_PARAM_NOT_EXISTS = 40311 # 设置并保存参数不存在
SEER_SAVE_PARAM_ERROR = 40312 # 设置并保存参数出错
SEER_RELOAD_PARAM_TYPE_ERROR = 40320 # 重载的参数类型错误
SEER_RELOAD_PARAM_NOT_EXISTS = 40321 # 重载的参数不存在
SEER_RELOAD_PARAM_ERROR = 40322 # 重载参数出错
SEER_SRC_REQUIRE_ERROR = 40400 # 获取控制权错误
SEER_SRC_RELEASE_ERROR = 40401 # 释放控制权错误
SEER_INIT_STATUS_ERROR = 41000 # 初始化状态错误
SEER_LOADMAP_STATUS_ERROR = 41001 # 地图载入状态错误
SEER_RELOC_STATUS_ERROR = 41002 # 重定位状态错误
SEER_RELOC_NO_ROBOT_HOME = 41003 # 找不到重定位的 robotHome
SEER_CONFIDENCE_TOO_LOW = 41004 # 置信度过低
SEER_NO_START_POS = 41100 # 找不到起点
SEER_NO_READY_POS = 41101 # 找不到准备点
SEER_NO_END_POD = 41102 # 找不到终点
SEER_NO_CHARGE_POS = 41103 # 充电点不存在
SEER_SPEED_ILLEGAL = 41200 # 速度值非法
SEER_ROLLER_CONNECT_ERROR = 42000 # 辊筒或皮带连接错误
SEER_ROLLER_TYPE_UNKNOWN = 42001 # 辊筒或皮带类型未知
SEER_ROLLER_CMD_UNSUPPORTED = 42002 # 辊筒或皮带不支持该指令
SEER_JACK_CONNECT_ERROR = 42003 # 顶升机构连接错误
SEER_JACK_TYPE_UNKNOWN = 42004 # 顶升机构类型未知
SEER_JACK_CMD_UNSUPPORTED = 42005 # 顶升机构不支持该指令
SEER_LIFT_FAILED = 43000 # redis 连接错误
SEER_REDIS_CONN_ERROR = 44000 # redis 连接错误
SEER_SUBCHANNEL_ERROR = 44001 # redis 订阅错误
SEER_ROBOT_ERROR_WTYPE_RES = 60000 # 错误的报文类型，若用户将某类型的报文发错了端口将得到这个响应
SEER_ROBOT_ERROR_UTYPE_RES = 46001 # 未知的报文类型, 报文类型号未在上文中定义
SEER_ROBOT_ERROR_DATA_RES = 46002 # 错误的数据区，当数据区无法反序列化为 JSON 对象时将得到这个响应
SEER_ROBOT_ERROR_VERSION_RES = 46003 # 协议版本错误时得到的响应
SEER_ROBOT_ERROR_HUGEDATA_RES = 46004 # 数据区过大，服务器会主动断连接，限制 200 MB

# self
SEER_SEND_TIMED_OUT = 100000 # 发送数据超时
SEER_JSON_ERROR = 100001 # 解析json异常
SEER_CMD_ERROR = 100002 # 命令返回不对应

ERRORMAP = {
    40000: {"error": "req_unavailable", "description": "请求不可用"},
    40001: {"error": "param_missing", "description": "必要的请求参数缺失"},
    40002: {"error": "param_type_error", "description": "请求参数类型错误"},
    40003: {"error": "param_illegal", "description": "请求参数不合法"},
    40004: {"error": "mode_error", "description": "运行模式错误"},
    40005: {"error": "illegal_map_name", "description": "非法的地图名"},
    40006: {"error": "programming_dsp", "description": "正在烧写固件"},
    40007: {"error": "program_dsp_error", "description": "烧写固件错误"},
    40008: {"error": "illegal_filename", "description": "文件名非法"},
    40010: {"error": "shutdown_error", "description": "关机指令出现错误"},
    40011: {"error": "reboot_error", "description": "重启指令出现错误"},
    40012: {"error": "dispatching", "description": "调度系统控制中"},
    40013: {"error": "robod_error", "description": "robod 错误"},
    40014: {"error": "robod_warning", "description": "robod 警告"},
    40015: {"error": "manual_charging", "description": "正在手动充电，不能运动"},
    40016: {"error": "emc_status", "description": "急停状态中"},
    40020: {"error": "locked", "description": "控制权被抢占"},
    40050: {"error": "map_parse_error_", "description": "地图解析出错"},
    40051: {"error": "map_not_exists", "description": "地图不存在"},
    40052: {"error": "load_map_error", "description": "加载地图错误"},
    40053: {"error": "load_mapobj_error", "description": "重载地图错误"},
    40054: {"error": "empty_map", "description": "空地图"},
    40055: {"error": "file_not_exists", "description": "文件不存在"},
    40056: {"error": "map_convert_error", "description": "地图转换失败"},
    40057: {"error": "rawmap_not_exists", "description": "当前无可用 rawmap 文件"},
    40058: {"error": "calib_file_not_exists", "description": "当前无可用 calib 文件"},
    40060: {"error": "audio_not_exists", "description": "音频文件不存在"},
    40061: {"error": "audio_play_error", "description": "播放音频出错"},
    40062: {"error": "upload_audio_error", "description": "上传音频文件失败"},
    40063: {"error": "audio_is_playing", "description": "音频正在播放中"},
    40069: {"error": "model_save_error", "description": "保存模型文件出错"},
    40070: {"error": "model_parse_error", "description": "模型文件解析错误"},
    40071: {"error": "calibration_parse_error", "description": "标定数据解析错误"},
    40072: {"error": "calibration_save_error", "description": "保存标定文件出错"},
    40073: {"error": "calibration_clear_error", "description": "清除标定数据出错"},
    40100: {"error": "req_timeout", "description": "请求执行超时"},
    40101: {"error": "req_forbidden", "description": "请求被禁止"},
    40102: {"error": "robot_busy", "description": "机器人繁忙"},
    40199: {"error": "robot_internal_error", "description": "内部错误"},
    40200: {"error": "tasklist_parse_error", "description": "解析任务链错误"},
    40201: {"error": "illegal_tasklist_name", "description": "任务链名字非法"},
    40202: {"error": "tasklist_not_exists", "description": "任务链不存在"},
    40203: {"error": "tasklist_executing", "description": "任务链正在执行中"},
    40300: {"error": "set_param_type_error", "description": "设置参数类型错误"},
    40301: {"error": "set_param_not_exists", "description": "设置的参数不存在"},
    40302: {"error": "set_param_error", "description": "设置参数出错"},
    40310: {"error": "save_param_type_error", "description": "设置并保存参数类型错误"},
    40311: {"error": "save_param_not_exists", "description": "设置并保存参数不存在"},
    40312: {"error": "save_param_error", "description": "设置并保存参数出错"},
    40320: {"error": "reload_param_type_error", "description": "重载的参数类型错误"},
    40321: {"error": "reload_param_not_exists", "description": "重载的参数不存在"},
    40322: {"error": "reload_param_error", "description": "重载参数出错"},
    40400: {"error": "src_require_error", "description": "获取控制权错误"},
    40401: {"error": "src_release_error", "description": "释放控制权错误"},
    41000: {"error": "init_status_error", "description": "初始化状态错误"},
    41001: {"error": "loadmap_status_error", "description": "地图载入状态错误"},
    41002: {"error": "reloc_status_error", "description": "重定位状态错误"},
    41003: {"error": "reloc_no_robot_home", "description": "找不到重定位的 robotHome"},
    41004: {"error": "confidence_too_low", "description": "置信度过低"},
    41100: {"error": "no_start_pos", "description": "找不到起点"},
    41101: {"error": "no_ready_pos", "description": "找不到准备点"},
    41102: {"error": "no_end_pod", "description": "找不到终点"},
    41103: {"error": "no_charge_pos", "description": "充电点不存在"},
    41200: {"error": "speed_illegal", "description": "速度值非法"},
    42000: {"error": "roller_connect_error", "description": "辊筒或皮带连接错误"},
    42001: {"error": "roller_type_unknown", "description": "辊筒或皮带类型未知"},
    42002: {"error": "roller_cmd_unsupported", "description": "辊筒或皮带不支持该指令"},
    42003: {"error": "jack_connect_error", "description": "顶升机构连接错误"},
    42004: {"error": "jack_type_unknown", "description": "顶升机构类型未知"},
    42005: {"error": "jack_cmd_unsupported", "description": "顶升机构不支持该指令"},
    43000: {"error": "lift_failed", "description": "redis 连接错误"},
    44000: {"error": "redis_conn_error", "description": "redis 连接错误"},
    44001: {"error": "subchannel_error", "description": "redis 订阅错误"},
    60000: {"error": "robot_error_wtype_res", "description": "错误的报文类型，若用户将某类型的报文发错了端口将得到这个响应"},
    46001: {"error": "robot_error_utype_res", "description": "未知的报文类型, 报文类型号未在上文中定义"},
    46002: {"error": "robot_error_data_res", "description": "错误的数据区，当数据区无法反序列化为 JSON 对象时将得到这个响应"},
    46003: {"error": "robot_error_version_res", "description": "协议版本错误时得到的响应"},
    46004: {"error": "robot_error_hugedata_res", "description": "数据区过大，服务器会主动断连接，限制 200 MB"},

    # self made
    100000: {"error": "send_timed_out", "description": "发送数据超时"},
}
