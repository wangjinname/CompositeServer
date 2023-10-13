# Thirdparty
import ctypes
import _ctypes
import os
from io import BytesIO


# /********************************************************************************************************************/
# /*************************************************      MSC LIB      ************************************************/
# /********************************************************************************************************************/
# Type defined
LPCSTR = ctypes.c_char_p
CHAR = ctypes.c_char
BYTE = ctypes.c_byte
UBYTE = ctypes.c_ubyte
DWORD = ctypes.c_ulong
WORD = ctypes.c_ushort
SHORT = ctypes.c_short
BOOL = ctypes.c_bool
INT = ctypes.c_int
UINT = ctypes.c_uint
POINTER = ctypes.c_void_p
LONG = ctypes.c_long
INT32_T = ctypes.c_int32
INT16_T = ctypes.c_int16
DOUBLE = ctypes.c_double


# Length define
MAX_GRAMMARID_LEN = 32


# Structure
class UserData(ctypes.Structure):
    _fields_ = [
        ("build_fini", INT),                        # 标识语法构建是否完成
        ("update_fini", INT),                       # 标识更新词典是否完成
        ("errcode", INT),                           # 记录语法构建或更新词典回调错误码
        ("grammar_id", UBYTE * MAX_GRAMMARID_LEN),   # 保存语法构建返回的语法ID
    ]

    @property
    def fields(self):
        return self._fields_


def struct2dict(struct):
    """
        Convert a structure to a dict
    """
    try:
        _sf = struct.fields
        _dict = {}
        for (_fn, _ft) in _sf:
            _v = struct.__getattribute__(_fn)
            if (type(_v)) != int:
                _v = str(ctypes.cast(_v, LPCSTR).value, "utf-8")
            _dict[_fn] = _v
        return _dict
    except Exception as err:
        print(err)
        return {}


# Callback
GrammarCallBack = ctypes.CFUNCTYPE(None, INT, LPCSTR, UserData)
LexiconCallBack = ctypes.CFUNCTYPE(None, INT, LPCSTR, UserData)
ivw_ntf_handler = ctypes.CFUNCTYPE(None, LPCSTR, INT, INT, INT, LPCSTR, UserData)


# DLL Handle
_MCS_LIB_Python = None


# DLL loading
def create():
    global _MCS_LIB_Python
    if _MCS_LIB_Python:
        return

    _MCS_LIB_Python = ctypes.CDLL(os.path.abspath(os.path.join(os.path.dirname(__file__), 'libs', 'libmsc.so')))


# DLL unloading
def destroy():
    global _MCS_LIB_Python
    if not _MCS_LIB_Python:
        return

    _ctypes.dlclose(_MCS_LIB_Python._handle)

    _MCS_LIB_Python = None


def convertDataToPointer(waveData):
    tmpBytes = BytesIO()
    f_size = tmpBytes.write(waveData)
    array = (BYTE * f_size)()
    tmpBytes.seek(0, 0)
    tmpBytes.readinto(array)
    return array, ctypes.sizeof(array)


# ///////////////////////////////////////////////////////////
# 通用接口
# ///////////////////////////////////////////////////////////
def MSPLogin(usr, pwd, params):
    if usr is None:
        usr = ""
    if pwd is None:
        pwd = ""
    msp_login = _MCS_LIB_Python.MSPLogin
    msp_login.argtypes = [LPCSTR, LPCSTR, LPCSTR]
    msp_login.restype = INT
    return msp_login(usr.encode("utf-8"), pwd.encode("utf-8"), params.encode("utf-8"))


# TODO 待测试
def MSPUploadData(dataName, data, dataLen, params):
    msp_upload_data = _MCS_LIB_Python.MSPUploadData
    msp_upload_data.argtypes = [LPCSTR, POINTER, UINT, LPCSTR, ctypes.POINTER(INT)]
    msp_upload_data.restype = LPCSTR
    errorCode = INT(0)
    result = msp_upload_data(dataName.encode("utf-8"), data, dataLen, params.encode("utf-8"), ctypes.pointer(errorCode))
    return result.decode("utf-8"), errorCode.value


# TODO 待测试
def MSPSetParam(paramName, paramValue):
    msp_set_param = _MCS_LIB_Python.MSPSetParam
    msp_set_param.argtypes = [LPCSTR, LPCSTR]
    msp_set_param.restype = INT
    return msp_set_param(paramName.encode("utf-8"), paramValue.encode("utf-8"))


# TODO 待测试
def MSPGetParam(paramName):
    msp_get_param = _MCS_LIB_Python.MSPGetParam
    msp_get_param.argtypes = [LPCSTR, ctypes.POINTER(LPCSTR), ctypes.POINTER(UINT)]
    msp_get_param.restype = INT
    string_buffers = [ctypes.create_string_buffer(8) for i in range(32)]
    paramValue = (LPCSTR * 32)(*map(ctypes.addressof, string_buffers))
    valueLen = UINT(0)
    result = msp_get_param(paramName.encode("utf-8"), paramValue, ctypes.pointer(valueLen))
    print(valueLen)
    print(paramValue)
    return result


def MSPGetVersion(verName):
    msp_get_version = _MCS_LIB_Python.MSPGetVersion
    msp_get_version.argtypes = [LPCSTR, ctypes.POINTER(INT)]
    msp_get_version.restype = LPCSTR
    errorCode = INT(0)
    result = msp_get_version(verName.encode("utf-8"), ctypes.pointer(errorCode))
    version = None
    if result is not None:
        version = result.decode("utf-8")
    return version, errorCode.value


def MSPLogout():
    msp_logout = _MCS_LIB_Python.MSPLogout
    msp_logout.restype = INT
    return msp_logout()


# ///////////////////////////////////////////////////////////
# 语音识别
# //////////////////////////////////////////////////////////
def QISRSessionBegin(grammarList, params):
    if grammarList is None:
        grammarList = ""
    qisr_session_begin = _MCS_LIB_Python.QISRSessionBegin
    qisr_session_begin.argtypes = [LPCSTR, LPCSTR, ctypes.POINTER(INT)]
    qisr_session_begin.restype = LPCSTR
    errorCode = INT(0)
    result = qisr_session_begin(grammarList.encode("utf-8"), params.encode("utf-8"), ctypes.pointer(errorCode))
    if result is not None:
        result = result.decode("utf-8")
    return result, errorCode.value


def QISRAudioWrite(sessionID, waveData, count, length, audioStatus):
    qisr_audio_write = _MCS_LIB_Python.QISRAudioWrite
    qisr_audio_write.argtypes = [LPCSTR, POINTER, UINT, INT, ctypes.POINTER(INT), ctypes.POINTER(INT)]
    qisr_audio_write.restype = INT
    epStatus = INT(0)
    recogStatus = INT(0)
    if waveData is not None:
        result = qisr_audio_write(sessionID.encode("utf-8"), ctypes.byref(waveData, count), length, audioStatus,
                                  ctypes.pointer(epStatus), ctypes.pointer(recogStatus))
    else:
        result = qisr_audio_write(sessionID.encode("utf-8"), None, length, audioStatus,
                                  ctypes.pointer(epStatus), ctypes.pointer(recogStatus))
    return epStatus.value, recogStatus.value, result


def QISRGetResult(sessionID, waitTime):
    qisr_get_result = _MCS_LIB_Python.QISRGetResult
    qisr_get_result.argtypes = [LPCSTR, ctypes.POINTER(INT), INT, ctypes.POINTER(INT)]
    qisr_get_result.restype = LPCSTR
    rsltStatus = INT(0)
    errorCode = INT(0)
    result = qisr_get_result(sessionID.encode("utf-8"), ctypes.pointer(rsltStatus),
                             waitTime, ctypes.pointer(errorCode))
    if result is not None:
        result = result.decode("utf-8")
    return result, rsltStatus.value, errorCode.value


def QISRSessionEnd(sessionID, hints):
    if hints is None:
        hints = ""
    qisr_session_end = _MCS_LIB_Python.QISRSessionEnd
    qisr_session_end.argtypes = [LPCSTR, LPCSTR]
    qisr_session_end.restype = INT
    result = qisr_session_end(sessionID.encode("utf-8"), hints.encode("utf-8"))
    return result


# TODO 待测试
def QISRGetParam(sessionID, paramName):
    qisr_get_param = _MCS_LIB_Python.QISRGetParam
    qisr_get_param.argtypes = [LPCSTR, LPCSTR, ctypes.POINTER(LPCSTR), ctypes.POINTER(UINT)]
    qisr_get_param.restype = INT
    string_buffers = [ctypes.create_string_buffer(8) for i in range(32)]
    paramValue = (LPCSTR * 32)(*map(ctypes.addressof, string_buffers))
    valueLen = UINT(0)
    result = qisr_get_param(sessionID.encode("utf-8"), sessionID.encode("utf-8"), paramValue, ctypes.pointer(errorCode))
    return paramValue, valueLen.value, result


def QISRBuildGrammar(grammarType, grammarContent, params, callback):
    qisr_build_grammar = _MCS_LIB_Python.QISRBuildGrammar
    qisr_build_grammar.argtypes = [LPCSTR, LPCSTR, UINT, LPCSTR, GrammarCallBack, POINTER]
    qisr_build_grammar.restype = INT
    userData = UserData()
    result = qisr_build_grammar(grammarType.encode("utf-8"),
                                grammarContent.encode("utf-8"), len(grammarContent.encode("utf-8")),
                                params.encode("utf-8"), GrammarCallBack(callback), ctypes.byref(userData))
    return struct2dict(userData), result


# TODO 待测试
def QISRUpdateLexicon(lexiconName, lexiconContent, params, callback):
    qisr_update_lexicon = _MCS_LIB_Python.QISRBuildGrammar
    qisr_update_lexicon.argtypes = [LPCSTR, LPCSTR, UINT, LPCSTR, LexiconCallBack, POINTER]
    qisr_update_lexicon.restype = INT
    userData = UserData()
    result = qisr_update_lexicon(lexiconName.encode("utf-8"),
                                 lexiconContent.encode("utf-8"), len(lexiconContent.encode("utf-8")),
                                 params.encode("utf-8"), LexiconCallBack(callback), ctypes.byref(userData))
    return struct2dict(userData), result


# ///////////////////////////////////////////////////////////
# 语音合成
# //////////////////////////////////////////////////////////
def QTTSSessionBegin(params):
    qtts_session_begin = _MCS_LIB_Python.QTTSSessionBegin
    qtts_session_begin.argtypes = [LPCSTR, ctypes.POINTER(INT)]
    qtts_session_begin.restype = LPCSTR
    errorCode = INT(0)
    result = qtts_session_begin(params.encode("utf-8"), ctypes.pointer(errorCode))
    if result is not None:
        result = result.decode("utf-8")
    return result, errorCode.value


def QTTSTextPut(sessionID, textString, params):
    if params is None:
        params = ""
    qtts_text_put = _MCS_LIB_Python.QTTSTextPut
    qtts_text_put.argtypes = [LPCSTR, LPCSTR, UINT, LPCSTR]
    qtts_text_put.restype = INT
    result = qtts_text_put(sessionID.encode("utf-8"), textString.encode("utf-8"),
                           len(textString.encode("utf-8")), params.encode("utf-8"))
    return result


def QTTSAudioGet(sessionID):
    qtts_audio_get = _MCS_LIB_Python.QTTSAudioGet
    qtts_audio_get.argtypes = [LPCSTR, ctypes.POINTER(UINT), ctypes.POINTER(INT), ctypes.POINTER(INT)]
    qtts_audio_get.restype = POINTER
    audioLen = UINT(0)
    synthStatus = INT(0)
    errorCode = INT(0)
    result = qtts_audio_get(sessionID.encode("utf-8"), ctypes.pointer(audioLen),
                            ctypes.pointer(synthStatus), ctypes.pointer(errorCode))
    return result, audioLen.value, synthStatus.value, errorCode.value


def QTTSSessionEnd(sessionID, hints):
    if hints is None:
        hints = ""
    qtts_session_end = _MCS_LIB_Python.QTTSSessionEnd
    qtts_session_end.argtypes = [LPCSTR, LPCSTR]
    qtts_session_end.restype = INT
    result = qtts_session_end(sessionID.encode("utf-8"), hints.encode("utf-8"))
    return result


# TODO 待测试
def QTTSGetParam(sessionID, paramName):
    qtts_get_param = _MCS_LIB_Python.QTTSGetParam
    qtts_get_param.argtypes = [LPCSTR, LPCSTR, ctypes.POINTER(LPCSTR), ctypes.POINTER(UINT)]
    qtts_get_param.restype = INT
    string_buffers = [ctypes.create_string_buffer(8) for i in range(32)]
    paramValue = (LPCSTR * 32)(*map(ctypes.addressof, string_buffers))
    valueLen = UINT(0)
    result = qtts_get_param(sessionID.encode("utf-8"), sessionID.encode("utf-8"), paramValue, ctypes.pointer(errorCode))
    return paramValue, valueLen.value, result


# ///////////////////////////////////////////////////////////
# 语音测评
# //////////////////////////////////////////////////////////
# TODO 待测试
def QISESessionBegin(params, userModelId):
    if userModelId is None:
        userModelId = ""
    qise_session_begin = _MCS_LIB_Python.QISESessionBegin
    qise_session_begin.argtypes = [LPCSTR, LPCSTR, ctypes.POINTER(INT)]
    qise_session_begin.restype = LPCSTR
    errorCode = INT(0)
    result = qise_session_begin(params.encode("utf-8"), userModelId.encode("utf-8"), ctypes.pointer(errorCode))
    if result is not None:
        result = result.decode("utf-8")
    return result, errorCode.value


# TODO 待测试
def QISETextPut(sessionID, textString, params):
    qise_text_put = _MCS_LIB_Python.QISETextPut
    qise_text_put.argtypes = [LPCSTR, LPCSTR, UINT, LPCSTR]
    qise_text_put.restype = LPCSTR
    result = qise_text_put(sessionID.encode("utf-8"), textString.encode("utf-8"),
                           len(textString.encode("utf-8")), params.encode("utf-8"))
    if result is not None:
        result = result.decode("utf-8")
    return result


# TODO 待测试
def QISEAudioWrite(sessionID, waveData, count, length, audioStatus):
    qise_audio_write = _MCS_LIB_Python.QISEAudioWrite
    qise_audio_write.argtypes = [LPCSTR, POINTER, UINT, INT, ctypes.POINTER(INT), ctypes.POINTER(INT)]
    qise_audio_write.restype = INT
    epStatus = INT(0)
    Status = INT(0)
    if waveData is not None:
        result = qise_audio_write(sessionID.encode("utf-8"), ctypes.byref(waveData, count), length, audioStatus,
                                  ctypes.pointer(epStatus), ctypes.pointer(Status))
    else:
        result = qise_audio_write(sessionID.encode("utf-8"), None, length, audioStatus,
                                  ctypes.pointer(epStatus), ctypes.pointer(Status))
    return epStatus.value, Status.value, result


# TODO 待测试
def QISEGetResult(sessionID):
    qise_get_result = _MCS_LIB_Python.QISEGetResult
    qise_get_result.argtypes = [LPCSTR, ctypes.POINTER(UINT), ctypes.POINTER(INT), INT, ctypes.POINTER(INT)]
    qise_get_result.restype = LPCSTR
    rsltLen = UINT(0)
    rsltStatus = INT(0)
    errorCode = INT(0)
    result = qise_get_result(sessionID.encode("utf-8"), ctypes.pointer(rsltLen),
                             ctypes.pointer(rsltStatus), ctypes.pointer(errorCode))
    if result is not None:
        result = result.decode("utf-8")
    return result, rsltLen.value, rsltStatus.value, errorCode.value


# ///////////////////////////////////////////////////////////
# 语音唤醒 （使用AIUI模块，无需唤醒接口）
# //////////////////////////////////////////////////////////
# TODO 待测试
def QIVWSessionBegin(grammarList, params):
    if grammarList is None:
        grammarList = ""
    qivw_session_begin = _MCS_LIB_Python.QIVWSessionBegin
    qivw_session_begin.argtypes = [LPCSTR, LPCSTR, ctypes.POINTER(INT)]
    qivw_session_begin.restype = LPCSTR
    errorCode = INT(0)
    result = qivw_session_begin(grammarList.encode("utf-8"), params.encode("utf-8"), ctypes.pointer(errorCode))
    if result is not None:
        result = result.decode("utf-8")
    return result, errorCode.value


# TODO 待测试
def QIVWSessionEnd(sessionID, hints):
    if hints is None:
        hints = ""
    qivw_session_end = _MCS_LIB_Python.QIVWSessionEnd
    qivw_session_end.argtypes = [LPCSTR, LPCSTR]
    qivw_session_end.restype = INT
    result = qivw_session_end(sessionID.encode("utf-8"), hints.encode("utf-8"))
    return result


# TODO 待测试
def QIVWAudioWrite(sessionID, audioData, count, length, audioStatus):
    qivw_audio_write = _MCS_LIB_Python.QIVWAudioWrite
    qivw_audio_write.argtypes = [LPCSTR, POINTER, UINT, INT]
    qivw_audio_write.restype = INT
    if audioData is not None:
        result = qivw_audio_write(sessionID.encode("utf-8"), ctypes.byref(audioData, count), length, audioStatus)
    else:
        result = qivw_audio_write(sessionID.encode("utf-8"), None, length, audioStatus)
    return result


# TODO 待测试
def QIVWRegisterNotify(sessionID, callback):
    qivw_register_notify = _MCS_LIB_Python.QIVWRegisterNotify
    qivw_register_notify.argtypes = [LPCSTR, ivw_ntf_handler, POINTER]
    qivw_register_notify.restype = INT
    userData = UserData()
    result = qivw_register_notify(sessionID.encode("utf-8"), ivw_ntf_handler(callback), ctypes.byref(userData))
    return struct2dict(userData), result





