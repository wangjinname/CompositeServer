import ctypes
import os
import time
import subprocess
import wave
import sounddevice as sd
import soundfile as sf
from io import BytesIO

from . import MSC_LIB_Python as libmsc

from .aiui_r818 import AIUIR818Communication
from .defines import *


# /********************************************************************************************************************/
# /*****************************************      Mobile Speech Platform      *****************************************/
# /********************************************************************************************************************/
# Global variable for build grammar
user_data = {'build_fini': 0, 'update_fini': 0, 'errcode': 0, 'grammar_id': ''}


def _is_login(func):
    """
        初始化检查修饰器
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], MobileSpeechPlatformInterface):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement'
            raise Exception(error_message)

        _self = args[0]
        if not _self.is_login:
            error_message = "Mobile Speech Platform is not login"
            raise Exception(error_message)

        ans = func(*args, **kwargs)
        return ans

    return _wrapped_func


# QISRBuildGrammar callback
def build_grm_cb(ecode, info, udata):
    global user_data
    if udata is not None:
        user_data = libmsc.struct2dict(udata)
        user_data["build_fini"] = 1
        user_data["errcode"] = ecode

    if ecode == MSP_SUCCESS and info is not None:
        print("语法构建成功，语法ID：%s" % info)
        if udata is not None:
            user_data["grammar_id"] = info.decode("utf-8")


class MobileSpeechPlatformInterface(object):
    def __init__(self):
        # DLL loading
        libmsc.create()
        # AIUI R818 Comm handle
        self.__r818_comm = None
        # Comm parameters
        self.__port = "/dev/ttyUSB0"
        self.__baudrate = 115200
        self.__timeout = 3
        # MSCLIBS variable
        self.__login_config = "appid = b86848b6"
        # Login status
        self.__is_login = False

    def __del__(self):
        # DLL unloading
        libmsc.destroy()

    @property
    def is_login(self):
        return self.__is_login

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def convert_data_to_pointer(wave_data):
        """
            Convert .wav file data to pointer
        """
        return libmsc.convertDataToPointer(wave_data)

    @staticmethod
    def get_all_output_device():
        devices_list = sd.query_devices()
        output_devices = dict()
        for index, device_msg_dict in enumerate(devices_list):
            if device_msg_dict["max_output_channels"] > 0:
                output_devices[index] = device_msg_dict
            else:
                raise Exception("Can not find any output device")

    @staticmethod
    def get_output_device_id_by_name(device):
        devices_list = sd.query_devices()
        for index, device_msg_dict in enumerate(devices_list):
            if device == device_msg_dict["name"] and device_msg_dict["max_output_channels"] > 0:
                return index
            else:
                raise Exception("Can not find output device %s" % channel_name)

    @staticmethod
    def playsound(wav, volume=100, device=None, blocking=True):
        if device is not None:
            device = MobileSpeechPlatformInterface.get_output_device_id_by_name(device)
        p = subprocess.Popen('sudo aplay -D plughw:1,0 %s' % wav,
                             shell=True,
                             stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT,
                             encoding='utf-8')
        if blocking:
            p.wait()
            result = p.communicate()[0]
            print(result)

    def register(self, callback):
        """
            Register function, this function will be call when AIUI R818 is awaken.

            :param callback: Callback function

            :return:
        """
        if self.__r818_comm is None:
            raise Exception("AIUI R818 is not initialized")

        self.__r818_comm.register(callback)

    def unregister_all(self):
        """
            Clear all regsiter function.

            :return:
        """
        if self.__r818_comm is None:
            raise Exception("AIUI R818 is not initialized")

        self.__r818_comm.unregister_all()

    def initialize(self, port, baudrate, timeout):
        """
            Initialize Mobile Speech Platform, build AIUI R818 communication.

            :return:
        """
        if self.__r818_comm is None:
            self.__port = port
            self.__baudrate = baudrate
            self.__timeout = timeout
            self.__r818_comm = AIUIR818Communication(self.__port, self.__baudrate, self.__timeout)

        ret = self.MSPLogin(None, None, self.__login_config)
        if MSP_SUCCESS != ret:
            raise Exception("MSP Login falied: %d" % ret)
        print("MSP Login succeed: %d" % ret)
        time.sleep(1)

    def finalize(self):
        """
            Finalize Mobile Speech Platform, destory AIUI R818 communication.

            :return:
        """
        self.MSPLogout()
        print("MSP Logout succeed")

        if self.__r818_comm is not None:
            self.__r818_comm.shutdown()
            self.__r818_comm = None

    def change_wakeup_keywords(self, keyword, threshold):
        """
            Change wakeup keywords.

            :param keyword: Keyword string
            :param threshold: Wakeup threshold

            :return:
        """
        if self.__r818_comm is not None:
            self.__r818_comm.change_wakeup_keywords(keyword, threshold)

    def build_grammar(self, bnf=None):
        """
            Build grammar

            :param bnf: Recognizer with bnf file

            :return:
        """
        if bnf is not None:
            # build grammar
            global user_data
            user_data = {'build_fini': 0, 'update_fini': 0, 'errcode': 0, 'grammar_id': ''}

            GRM_FILE = bnf
            ASR_RES_PATH = "fo|res/asr/common.jet"
            GRM_BUILD_PATH = "res/asr/GrmBuilld"

            grm_build_params = "engine_type = local, asr_res_path = %s, " \
                               "sample_rate = %d, grm_build_path = %s," \
                               % (ASR_RES_PATH, SAMPLE_RATE_16K, GRM_BUILD_PATH)
            with open(os.path.join(os.path.dirname(__file__), "bnf", GRM_FILE), "r", encoding="utf-8") as file:
                grm_content = file.read()
            grm_content = grm_content
            print("Construct offline recognition grammar")
            udata, ret = self.QISRBuildGrammar("bnf", grm_content, grm_build_params, build_grm_cb)
            if ret != MSP_SUCCESS:
                raise Exception("Failed to build gammar %s" % ret)
            print("Build Grammar succeed: %d" % ret)
            while user_data["build_fini"] != 1:
                time.sleep(0.1)
            if user_data["errcode"] != MSP_SUCCESS:
                raise Exception("Failed to build gammar %s" % user_data["errcode"])
            print("Offline recognition grammar construction completed")
        else:
            raise Exception("Illegal bnf file: %s" % bnf)

    def qivw(self, timeout=None):
        """
            Speech Voice Wakeup

            :param timeout: Wakeup timeout。

            :return: Speech voice wakeup keyword data
        """
        if self.__r818_comm is None:
            raise Exception("AIUI R818 is not initialized")

        self.__r818_comm.reset_awaken()
        start = time.monotonic()
        while True:
            if timeout is not None:
                if time.monotonic() - start > timeout:
                    raise Exception("Mobile Speech Platform qivw timed out")
            if self.__r818_comm.check_awaken():
                return self.__r818_comm.get_awaken_data()
            time.sleep(0.5)

    def qisr(self, src=None, duration=5, online=False, welcome=None):
        """
            Speech Recognizer

            :param src: Recognizer resource
            :param duration: Speech duration, invaild if src is wav file
            :param online: Recognizer with online engine
            :param welcome: Welcome words (.wav)

            :return: Speech Recognizer result
        """
        if self.__r818_comm is None:
            raise Exception("AIUI R818 is not initialized")

        arecord = False
        if src is not None:
            # qisr with wav file
            asr_src = os.path.abspath(src)
        else:
            # qisr with arecord
            asr_src = os.path.abspath(os.path.join(os.path.dirname(__file__), 'wav', 'irecode.wav'))
            arecord = True

        if not online:
            # build grammar
            global user_data

            ASR_RES_PATH = "fo|res/asr/common.jet"
            GRM_BUILD_PATH = "res/asr/GrmBuilld"

            asr_params = "engine_type = local, asr_res_path = %s, sample_rate = %d, " \
                         "grm_build_path = %s, local_grammar = %s, result_type = plain, result_encoding = utf8" \
                         % (ASR_RES_PATH, SAMPLE_RATE_16K, GRM_BUILD_PATH, user_data['grammar_id'])
        else:
            asr_params = "sub = iat, domain = iat, language = zh_cn, accent = mandarin, " \
                         "sample_rate = %s, result_type = plain, result_encoding = utf8" \
                         % SAMPLE_RATE_16K

        if arecord:
            if not self.__r818_comm.check_awaken():
                print("Please voice wakeup firstly")
                ivw_result = self.qivw()
                time.sleep(1)
                print("Voice wakeup with: %s" % ivw_result)
            else:
                print("Voice wakeup with: %s" % self.__r818_comm.get_awaken_data())
            # arecord录制文件
            if welcome is not None:
                self.playsound(welcome)
            else:
                self.playsound(os.path.abspath(os.path.join(os.path.dirname(__file__), 'wav', 'please.wav')))
            print("Detecting speech, automatically stopping in %s seconds" % duration)
            time.sleep(1)
            p = subprocess.Popen("sudo arecord -D hw:3,0 -r %s -f s16_LE -d %s -t wav %s"
                                 % (SAMPLE_RATE_16K, int(duration), asr_src),
                                 shell=True,
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT,
                                 encoding='utf-8')
            # 等待录音完成
            p.wait()
            result = p.communicate()[0]
            print(result)
            if "arecord" in result:
                raise Exception(result)

        if not os.path.exists(asr_src):
            raise Exception("Can not find wav file in %s" % asr_src)

        with open(asr_src, "rb") as file:
            pcm_data = file.read()
        pcm_data, pcm_size = self.convert_data_to_pointer(pcm_data)
        session_id, ret = self.QISRSessionBegin(None, asr_params)
        if ret != MSP_SUCCESS:
            raise Exception("Failed to start recognizing")

        asr_result = ""
        try:
            print("Start recognizing, file size: %s" % pcm_size)
            last_audio = 0
            pcm_count = 0
            while True:
                length = 6400
                if pcm_size < 12800:
                    length = pcm_size
                    last_audio = 1
                if length <= 0:
                    break

                aud_stat = MSP_AUDIO_SAMPLE_CONTINUE
                if pcm_count == 0:
                    aud_stat = MSP_AUDIO_SAMPLE_FIRST
                ep_status, recog_status, ret = self.QISRAudioWrite(session_id, pcm_data, pcm_count, length, aud_stat)
                if ret != MSP_SUCCESS:
                    raise Exception("Failed to write wav file")
                pcm_count += length
                pcm_size -= length
                if MSP_EP_AFTER_SPEECH == ep_status:
                    break
                time.sleep(0.15)
            ep_status, recog_status, ret = self.QISRAudioWrite(session_id, None,
                                                               pcm_count, length, MSP_AUDIO_SAMPLE_LAST)
            print("Get result from recognizer...")
            while True:
                rec_rslt, rss_status, ret = self.QISRGetResult(session_id, 0)
                if rec_rslt is not None:
                    asr_result += rec_rslt
                if rss_status == MSP_REC_STATUS_COMPLETE and ret == MSP_SUCCESS:
                    break
                time.sleep(0.15)

            if bnf is not None:
                sections = asr_result.split(' ')
                result = dict()
                for section in sections:
                    if '=' in section:
                        key, value = section.split('=')
                        result[key] = value
                if 'input' in result.keys():
                    asr_result = result['input']
        except Exception as err:
            raise err
        finally:
            self.QISRSessionEnd(session_id, None)
            print("Stop recognizer")
            return asr_result

    def qtts(self, text, des=None, voice_name='xiaoyan', speed=50, volume=50, pitch=50, speed_increase=1, effect=0):
        """
            Speech Synthesizer

            :param text: The text need to synthesize
            :param des: Destination wav file location
            :param voice_name: Voice name, default xiaoyan
            :param speed: Voice speed, default 50, range [0, 100], higher and faster
            :param volume: Voice volume, default 50, range [0, 100], higher and louder
            :param pitch: Voice pitch, default 50, range [0, 100], higher and higher the tone
            :param speed_increase: Voice speed increase, default 1, 1 normanl, 2 2x speed, 4 2x speed
            :param effect: Voice effect, default 0, 0 normal, 1 from far to near,
                                                    2 echo, 3 robot, 4 chorus 5 under water,
                                                    6 reverberation, 7 enigmatic

            :return: Speech Synthesizer result
        """
        if self.__r818_comm is None:
            raise Exception("AIUI R818 is not initialized")

        tts_params = "engine_type = local, " \
                     "text_encoding = UTF8, " \
                     "tts_res_path = fo|res/tts/%s.jet;fo|res/tts/common.jet, " \
                     "voice_name=%s, sample_rate = %s, " \
                     "speed = %s, volume = %s, pitch = %s, speed_increase = %s, effect = %s, " \
                     "rdn = 2" \
                     % (voice_name, voice_name, SAMPLE_RATE_16K, speed, volume, pitch, speed_increase, effect)

        if des is None:
            tts_des = os.path.abspath(os.path.join(os.path.dirname(__file__), 'wav', 'itscode.wav'))
        else:
            tts_des = os.path.abspath(des)

        if not os.path.isdir(os.path.dirname(tts_des)):
            raise Exception("Can not find wav file destination in %s" % os.path.dirname(asr_src))

        session_id, ret = self.QTTSSessionBegin(tts_params)
        if ret != MSP_SUCCESS:
            raise Exception("Failed to start synthesizing")

        try:
            print("Start synthesizing, text: %s" % text)
            ret = self.QTTSTextPut(session_id, text, None)
            if ret != MSP_SUCCESS:
                raise Exception("Failed to put text into synthesizer")

            raw_data = BytesIO()
            frame_nums = 0
            while True:
                audio, audio_len, synth_status, ret = self.QTTSAudioGet(session_id)
                if ret != MSP_SUCCESS:
                    raise Exception("Failed to read wav file")
                if audio is not None:
                    buf = (libmsc.CHAR * audio_len).from_address(audio)
                    raw_data.write(buf)
                    frame_nums += audio_len
                if synth_status == MSP_TTS_FLAG_DATA_END:
                    with wave.open(tts_des, 'w') as audio_file:
                        audio_file.setparams((1, 2, SAMPLE_RATE_16K, frame_nums, 'NONE', 'not compressed'))
                        audio_file.writeframesraw(raw_data.getvalue())
                    break
        except Exception as err:
            raise err
        finally:
            self.QTTSSessionEnd(session_id, None)
            print("Stop synthesizer")
            return tts_des

    def qise(self):
        # TODO
        pass

    # ///////////////////////////////////////////////////////////
    # 通用接口
    # ///////////////////////////////////////////////////////////
    def MSPLogin(self, usr, pwd, params):
        """
            初始化msc，用户登录。
            int MSPAPI = MSPLogin(const char *usr, const char *pwd, const char *params)
            使用其他接口前必须先调用MSPLogin，可以在应用程序启动时调用。

            params说明:
            在线/离线业务	     参数	    名称	            说明
              通用	        appid	    应用ID	        SDK申请成功后获取到的appid。申请SDK请前往讯飞开放平台，此参数必须传入
              离线	    engine_start	离线引擎启动	    启动离线引擎，支持参数，ivw：唤醒，asr：识别
              离线     [xxx]_res_path    离线引擎资源路径   设置ivw、asr引擎离线资源路径

            :param usr: 此参数保留，传入NULL即可。
            :param pwd: 此参数保留，传入NULL即可。
            :param params: 每个参数和参数值通过key=value的形式组成参数对；
                           如果有多个参数对，再用逗号进行拼接，如：key_1=value_1,key_2=value_2

            :return: 成功返回MSP_SUCCESS，否则返回错误代码
        """
        ret = libmsc.MSPLogin(usr, pwd, params)
        self.__is_login = True
        return ret

    def MSPLogout(self):
        """
            退出登录。
            int MSPAPI MSPLogout()
            本接口和MSPLogin配合使用。确保其他接口调用结束之后调用MSPLogout，否则结果不可预期。

            :return: 成功返回MSP_SUCCESS，否则返回错误代码
        """
        ret = libmsc.MSPLogout()
        self.__is_login = False
        return ret

    @_is_login
    def MSPUploadData(self, data_name, data, params):
        """
            用户数据上传。
            const char* MSPAPI MSPUploadData (const char * 	dataName,
                                              void *        data,
                                              unsigned int 	dataLen,
                                              const char * 	params,
                                              int *         errorCode
                                             )

            params说明:
            在线/离线业务  参数	                    功能         应用业务  文件编码
            在线         "sub = uup,dtt = userword"  上传用户词表  iat      UTF-8
            在线         "sub = uup,dtt = contact"   上传联系人    iat      UTF-8

            :param data_name: 数据名称字符串
            :param data: 待上传的数据
            :param params: 目前支持以下四种

            :return: 返回上传结果及错误代码
        """
        return libmsc.MSPUploadData(data_name, data, len(data), params)

    @_is_login
    def MSPSetParam(self, param_name, param_value):
        """
            参数设置接口、离线引擎初始化接口。
            int MSPAPI MSPSetParam(const char * paramName,
                                   const char * paramValue
                                  )

            param_name说明:
            在线/离线业务  参数             名称                       说明
            离线         engine_start    engine_start启动离线引擎     启动引擎
                                                                   设置paramName为engine_start
                                                                   paramValue为engine_start=asr、ivw离线业务
                                                                   之后加资源所在路径
                                                                   例如engine_start=asr,
                                                                   asr_res_path=fo|file_path|[offset]|[length]
            离线         engine_destroy  销毁离线引擎	               销毁引擎
                                                                   设置paramName 为engine_destroy
                                                                   paramValue 为asr 、tts 、ivw
                                                                   （如engine_destroy=tts）离线业务

            :param param_name: 参数名
            :param param_value: 参数值

            :return: 成功返回MSP_SUCCESS，否则返回错误代码
        """
        return libmsc.MSPSetParam(param_name, param_value)

    @_is_login
    def MSPGetParam(self, param_name):
        """
            获取MSC的设置信息。
            int MSPAPI MSPGetParam (const char * 	paramName,
                                    char *          paramValue,
                                    unsigned int * 	valueLen
                                   )

            param_name说明:
            在线/离线业务    参数        描述
            在线            upflow    上行数据量
            在线            downflow  下行数据量

            :param param_name: 参数名

            :return: 获取到的信息及错误代码
        """
        return libmsc.MSPGetParam(param_name)

    @_is_login
    def MSPGetVersion(self, ver_name):
        """
            获取MSC或本地引擎版本信息。
            const char* MSPAPI MSPGetVersion (const char * 	verName,
                                              int *         errorCode
                                             )

            ver_name说明:
            在线/离线业务     参数      描述
            离线            ver_msc   MSC版本号
            离线            ver_asr   离线识别版本号，目前不支持
            离线            ver_tts   离线合成版本号
            离线            ver_ivw   离线唤醒版本号

            :param ver_name: 参数名

            :return: 获取到的信息及错误代码
        """
        return libmsc.MSPGetVersion(ver_name)

    # ///////////////////////////////////////////////////////////
    # 语音识别
    # //////////////////////////////////////////////////////////
    @_is_login
    def QISRSessionBegin(self, grammar_list, params):
        """
            开始一次语音识别。
            const char* MSPAPI QISRSessionBegin (const char *   grammarList,
                                                 const char *   params,
                                                 int *          errorCode
                                                )

            params说明:
            格式说明：每个参数和参数值通过key=value的形式组成参数对；如果有多个参数对，再用逗号进行拼接，如：key_1=value_1,key_2=value_2
            注意：每个参数(key)和参数值(value)均不得含有逗号(,)和等号(=)，否则会被截断
            在线/离线业务       参数                  名称                        说明
            通用              engine_type          引擎类型                     可取值：
                                                                              cloud：在线引擎
                                                                              local：离线引擎
                                                                              默认值：cloud
            在线              sub                 本次识别请求的类型              iat:语音听写
                                                                              asr:命令词识别。
                                                                              默认为iat
            在线              language             语言                         可取值：
                                                                              zh_cn：简体中文
                                                                              en_us：英文
                                                                              默认值：zh_cn
            在线              domain               领域                         iat：语音听写（默认值）
            在线              accent               语言区域                     可取值：
                                                                              mandarin：普通话(默认值)
                                                                              其他方言请前往讯飞开放平台控制台查看
            通用              sample_rate          音频采样率                    可取值：16000，8000
                                                                              默认值：16000
                                                                              离线识别不支持8000采样率音频
            离线              asr_threshold        识别门限                     离线语法识别结果门限值，
                                                                              设置只返回置信度得分大于此门限值的结果
                                                                              可取值：0~100，默认值：0
            离线              asr_denoise          是否开启降噪功能               可取值：
                                                                              0：不开启，1：开启
                                                                              默认不开启
            离线              asr_res_path         离线识别资源路径               离线识别资源所在路径，对应格式如下：
                                                                              access_type1|file_info1|
                                                                              [offset1]|[length1];
                                                                              access_type2|file_info2|
                                                                              [offset2]|[length2]
                                                                              各字段含义如下：
                                                                              access_type：文件访问方式，
                                                                              支持路径方式（fo）和文件描述符方式（fd）；
                                                                              file_info：此字段和access_type 对应，
                                                                              文件路径对应fo，文件描述符对应fd，
            离线              grm_build_path       离线语法生成路径               构建离线语法所生成数据的保存路径（文件夹）
            通用              result_type          结果格式                     可取值：plain，json
                                                                              默认值：plain
            通用              text_encoding        文本编码格式                  表示参数中携带的文本编码格式
            离线              local_grammar        离线语法id                   构建离线语法后获得的语法ID
            通用              ptt                  添加标点符号(仅sub=iat时有效)   0:无标点符号;1:有标点符号。默认为1
            在线              aue                  音频编码格式和压缩等级          编码算法：raw；speex；speex-wb；ico
                                                                              编码等级：raw：不进行压缩。speex系列：0-10；
                                                                              默认为speex-wb;7
                                                                              speex对应sample_rate=8000
                                                                              speex-wb对应sample_rate=16000
                                                                              ico对应sample_rate=16000
            通用              result_encoding      识别结果字符串所用编码格式       GB2312;UTF-8;UNICODE
                                                                              不同的格式支持不同的编码：
                                                                              plain:UTF-8,GB2312 json:UTF-8
            通用              vad_enable           VAD功能开关                  是否启用VAD 默认为开启VAD 0（或false）为关闭
            通用              vad_bos              允许头部静音的最长时间
                                                  (目前未开启该功能)             0-10000毫秒。默认为10000
                                                                              如果静音时长超过了此值，则认为用户此次无有效音频输入。
                                                                              此参数仅在打开VAD功能时有效。
            通用              vad_eos              允许尾部静音的最长时间          0-10000毫秒。默认为2000
                                                                              如果尾部静音时长超过了此值，则认为用户音频已经结束，
                                                                              此参数仅在打开VAD功能时有效。

            :param grammar_list: 此参数保留，传入NULL即可。
            :param params: 参数值

            :return: session_id及错误代码
        """
        return libmsc.QISRSessionBegin(grammar_list, params)

    @_is_login
    def QISRAudioWrite(self, session_id, wave_data, count, length, audio_status):
        """
            写入本次识别的音频。
            本接口需不断调用，直到音频全部写入为止。上传音频时，需更新audioStatus的值。具体来说:
            当写入首块音频时,将audio_status置为MSP_AUDIO_SAMPLE_FIRST
            当写入最后一块音频时,将audio_status置为MSP_AUDIO_SAMPLE_LAST
            其余情况下,将audio_status置为MSP_AUDIO_SAMPLE_CONTINUE
            同时，需定时检查两个变量：ep_status和recog_status。具体来说:
            当ep_status显示已检测到后端点时，MSC已不再接收音频，应及时停止音频写入
            当recog_status显示有识别结果返回时，即可从MSC缓存中获取结果
            int MSPAPI QISRAudioWrite (const char *     sessionID,
                                       const void *     waveData,
                                       unsigned int     waveLen,
                                       int              audioStatus,
                                       int *            epStatus,
                                       int *            recogStatus
                                     )

            ep_status: 端点检测（End-point detected）器所处的状态。
                     MSP_EP_LOOKING_FOR_SPEECH = 0  识别器返回的状态，提醒用户及时开始/停止获取识别结果
                     MSP_EP_IN_SPEECH = 1           已经检测到了音频前端点，正在进行正常的音频处理。
                     MSP_EP_AFTER_SPEECH = 3        检测到音频的后端点，后继的音频会被MSC忽略。
                     MSP_EP_TIMEOUT = 4             超时
                     MSP_EP_ERROR = 5               出现错误
                     MSP_EP_MAX_SPEECH = 6          音频过大
            recog_status: 识别器返回的状态，提醒用户及时开始/停止获取识别结果
                     MSP_REC_STATUS_SUCCESS = 0     识别成功，此时用户可以调用QISRGetResult来获取（部分）结果。
                     MSP_REC_STATUS_NO_MATCH = 1    识别结束，没有识别结果。
                     MSP_REC_STATUS_INCOMPLETE = 2  正在识别中。
                     MSP_REC_STATUS_COMPLETE = 5    识别结束。

            :param session_id: 由QISRSessionBegin返回的句柄
            :param wave_data: 音频数据
            :param count: 切片偏移
            :param length: 写入长度
            :param wave_data: 音频数据
            :param audio_status: 用来告知MSC音频发送是否完成
                                 MSP_AUDIO_SAMPLE_FIRST = 1     第一块音频
                                 MSP_AUDIO_SAMPLE_CONTINUE = 2  还有后继音频
                                 MSP_AUDIO_SAMPLE_LAST = 4      最后一块音频

            :return: 获取ep_status, recog_status状态及错误代码
        """
        return libmsc.QISRAudioWrite(session_id, wave_data, count, length, audio_status)

    @_is_login
    def QISRGetResult(self, session_id, wait_time):
        """
            获取识别结果。
            当写入音频过程中已经有部分识别结果返回时，可以获取结果。
            在音频写入完毕后，用户需反复调用此接口，直到识别结果获取完毕（rlstStatus值为5）或返回错误码。
            注意：如果某次成功调用后暂未获得识别结果，请将当前线程sleep一段时间，以防频繁调用浪费CPU资源。
            const char* MSPAPI QISRGetResult (const char * 	sessionID,
                                              int *         rsltStatus,
                                              int           waitTime,
                                              int *         errorCode
                                             )

            rsltStatus: 识别器返回的状态，提醒用户及时开始/停止获取识别结果
                MSP_REC_STATUS_SUCCESS = 0     识别成功，此时用户可以调用QISRGetResult来获取（部分）结果。
                MSP_REC_STATUS_NO_MATCH = 1    识别结束，没有识别结果。
                MSP_REC_STATUS_INCOMPLETE = 2  正在识别中。
                MSP_REC_STATUS_COMPLETE = 5    识别结束。

            :param session_id: 由QISRSessionBegin返回的句柄
            :param wait_time: 此参数做保留用

            :return: 获取rsltStatus状态及错误代码

        """
        return libmsc.QISRGetResult(session_id, wait_time)

    @_is_login
    def QISRSessionEnd(self, session_id, hints):
        """
            结束本次语音识别。
            本接口和QISRSessionBegin对应,调用此接口后，该句柄对应的相关资源（参数、语法、音频、实例等）都会被释放，用户不应再使用该句柄。
            int MSPAPI QISRSessionEnd(const char * 	sessionID,
                                      const char * 	hints
                                     )

            :param session_id: 由QISRSessionBegin返回的句柄
            :param hints:

            :return: 错误代码
        """
        return libmsc.QISRSessionEnd(session_id, hints)

    @_is_login
    def QISRGetParam(self, session_id, param_name):
        """
            获取当次语音识别信息，如上行流量、下行流量等。
            以查询上行流量为例，获取到的是本次识别当前累计的上行流量。下行流量查询与此相似。
            int MSPAPI QISRGetParam (const char * 	sessionID,
                                     const char * 	paramName,
                                     char *         paramValue,
                                     unsigned int * valueLen
                                    )

            paramName说明：
            在线/离线业务    参数        描述
            在线           sid        服务端会话ID，长度为32字节
            在线           upflow     上行数据量
            在线           downflow   下行数据量
            通用           volume     最近一次写入的音频的音量

            :param session_id: 由QISRSessionBegin返回的句柄
            :param param_name: 参数名

            :return: 当次语音识别信息及错误代码
        """
        return libmsc.QISRGetParam(session_id, param_name)

    @_is_login
    def QISRBuildGrammar(self, grammar_type, grammar_content, params, callback):
        """
            构建语法，生成语法ID。
            int MSPAPI QISRBuildGrammar (const char *       grammarType,
                                         const char *       grammarContent,
                                         unsigned int       grammarLength,
                                         const char *       params,
                                         GrammarCallBack    callback,
                                         void *             userData
                                        )

            callback说明：
            typedef int ( GrammarCallBack)( int errorCode, const char info, void* userData);

            params说明：
            格式说明：每个参数和参数值通过key=value的形式组成参数对；如果有多个参数对，再用逗号进行拼接，如：key_1=value_1,key_2=value_2
            注意：每个参数(key)和参数值(value)均不得含有逗号(,)和等号(=)，否则会被截断
            在线/离线业务  参数            名称           说明
            通用         engine_type    引擎类型	      可取值：
                                                      local：离线引擎
            通用         sample_rate    音频采样率	      可取值：16000,8000,
                                                      默认值：16000
            离线         asr_res_path   离线识别资源路径  离线识别资源所在路径，对应格式如下：
                                                      access_type1|file_info1|[offset1]|[length1];
                                                      access_type2|file_info2|[offset2]|[length2]
                                                      各字段含义如下：
                                                      access_type：文件访问方式，支持路径方式（fo）和文件描述符方式（fd）；
                                                      file_info：此字段和access_type 对应，文件路径对应fo，文件描述符对应fd，
                                                      其中文件路径必须是包含文件名的完整路径；
                                                      offset：资源文件在此传入文件中的偏移；
                                                      length：资源文件大小。
            离线         grm_build_path 离线语法生成路径  构建离线语法所生成数据的保存路径（文件夹）

            :param grammar_type: 语法类型，离线识别采用bnf 格式语法
            :param grammar_content: 语法内容
            :param params: 参数
            :param callback: 构建语法回调接口

            :return: 用户数据及错误代码
        """
        return libmsc.QISRBuildGrammar(grammar_type, grammar_content, params, callback)

    @_is_login
    def QISRUpdateLexicon(self, lexicon_name, lexicon_content, params, callback):
        """
            更新本地语法词典。
            int MSPAPI QISRUpdateLexicon(const char *       lexiconName,
                                         const char *       lexiconContent,
                                         unsigned int       lexiconLength,
                                         const char *       params,
                                         LexiconCallBack    callback,
                                         void *             userData
                                        )

            callback说明：
            typedef int (LexiconCallBack)(int errorCode, const char info, void* userData);

            params说明：
            格式说明：每个参数和参数值通过key=value的形式组成参数对；如果有多个参数对，再用逗号进行拼接，如：key_1=value_1,key_2=value_2
            注意：每个参数(key)和参数值(value)均不得含有逗号(,)和等号(=)，否则会被截断
            在线/离线业务            参数            名称            说明
            通用                   engine_type    引擎类型         可取值：
                                                                 cloud：在线引擎,
                                                                 local：离线引擎,
                                                                 默认值：cloud
            在线                   subject        业务类型          必须由用户指定，更新云端词典设置为uup
            在线                   data_type      数据类型          必须由用户指定。
                                                                 更新云端联系人：contact
                                                                 更新云端个性化词表：userword
            通用                   text_encoding  文本编码格式      表示参数中携带的文本编码格式
                                                                 可取值：GB2312,GBK,UTF-8,UTF-16LE,UTF-16BE
            通用                   sample_rate    音频采样率        可取值：16000,8000,
            默认值：16000
            离线                   asr_res_path   离线识别资源路径   离线识别资源所在路径，对应格式如下：
                                                                 access_type1|file_info1|[offset1]|[length1];
                                                                 access_type2|file_info2|[offset2]|[length2]
                                                                 各字段含义如下：
                                                                 access_type：文件访问方式，
                                                                 支持路径方式（fo）和文件描述符方式（fd）；
                                                                 file_info：此字段和access_type 对应，文件路径对应fo，
                                                                 文件描述符对应fd， 其中文件路径必须是包含文件名的完整路径；
                                                                 offset：资源文件在此传入文件中的偏移；
                                                                 length：资源文件大小。
            离线                   grm_build_path 离线语法生成路径   构建离线语法所生成数据的保存路径（文件夹）
            离线                   grammar_list   语法id列表       指定需要更新的离线语法id 列表，支持一次性更新多个语法，
                                                                 格式如下：id1;id2

            :param lexicon_name: 词典名称。更新本地语法词典：传递语法中需要更新的词典槽名称
            :param lexicon_content: 词典内容。本地语法词典：词典内容为换行符分割的字符串列表,如："词条1\n 词条2\n 词条3\n 词条4"
            :param params: 参数
            :param callback: 更新词典回调接口

            :return: 用户数据及错误代码
        """
        return libmsc.QISRUpdateLexicon(lexicon_name, lexicon_content, params, callback)

    # ///////////////////////////////////////////////////////////
    # 语音合成
    # //////////////////////////////////////////////////////////
    @_is_login
    def QTTSSessionBegin(self, params):
        """
            开始一次语音合成，分配语音合成资源。
            const char* MSPAPI QTTSSessionBegin(const char * params,
                                                int *        errorCode
                                                )

            params说明：
            格式说明：每个参数和参数值通过key=value的形式组成参数对；如果有多个参数对，再用逗号进行拼接，如：key_1=value_1,key_2=value_2
            注意：每个参数(key)和参数值(value)均不得含有逗号(,)和等号(=)，否则会被截断
            在线/离线业务             参数            名称             说明
            通用                    engine_type     引擎类型         可取值：
                                                                   cloud：在线引擎
                                                                   local：离线引擎，默认为cloud
            通用                    voice_name      发音人           不同的发音人代表了不同的音色，
                                                                   如男声、女声、童声等，具体参数值请到控制台-发音人授权管理 确认
            通用                    speed           语速             合成音频对应的语速，
                                                                   取值范围：[0,100]，数值越大语速越快。
                                                                   默认值：50
            通用                    volume          音量             合成音频的音量，
                                                                   取值范围：[0,100]，数值越大音量越大。
                                                                   默认值：50
            通用                    pitch           语调             合成音频的音调，
                                                                   取值范围：[0,100]，数值越大音调越高。
                                                                   默认值：50
            离线                    tts_res_path    合成资源路径      合成资源所在路径，支持fo方式参数设置，对应格式如下：
                                                                   fo|[file_info]|[offset]|[length]
                                                                  （1）若是合并资源，则只需传入一个资源路径，
                                                                   如：fo| combined.jet|0|1024
                                                                  （2）若是分离资源，则需传两个资源路径，
                                                                   如：fo|common.jet|0|1024;fo| xiaoyan.jet|0|1024
            通用                    rdn             数字发音         合成音频数字发音，支持参数，
                                                                   0 数值优先,
                                                                   1 完全数值,
                                                                   2 完全字符串，
                                                                   3 字符串优先，
                                                                   默认值：0
            离线                    rcn             1的中文发音       支持参数：
                                                                   0：表示发音为yao
                                                                   1：表示发音为yi
                                                                   默认值：0
            通用                    text_encoding  文本编码格式（必传） 合成文本编码格式，
                                                                   支持参数，GB2312，GBK，BIG5，UNICODE，GB18030，UTF8
            通用                    sample_rate    合成音频采样率      合成音频采样率，支持参数，16000，8000（离线高品质合成暂不支持），
                                                                   默认为16000
            在线                    background_sound 背景音          合成音频中的背景音，支持参数，
                                                                   0：无背景音乐，
                                                                   1：有背景音乐
            在线                    aue         音频编码格式和压缩等级  码算法：raw；speex；speex-wb；ico
                                                                   编码等级：raw：不进行解压缩 speex系列：0-10；
                                                                   默认为speex-wb;7
                                                                   speex对应sample_rate=8000
                                                                   speex-wb对应sample_rate=16000
                                                                   ico对应sample_rate=16000
            在线                    ttp            文本类型           合成文本类型，支持参数，
                                                                   text: 普通格式文本
                                                                   cssml：cssml 格式文本
                                                                   默认值：text
            离线                    speed_increase 语速增强          通过设置此参数控制合成音频语速基数，取值范围，
                                                                   1：正常 2：2 倍语速 4：4 倍语速
            离线                    effect         合成音效          合成音频的音效，取值范围，
                                                                   0 无音效，1 忽远忽近，2 回声，3 机器人，
                                                                   4 合唱，5 水下，6 混响，7 阴阳怪气

            :param params: 传入的参数列表

            :return: 错误代码
        """
        return libmsc.QTTSSessionBegin(params)

    @_is_login
    def QTTSTextPut(self, session_id, text_string, params):
        """
            写入要合成的文本。
            本接口不支持连续被调用。调用本接口写入合成文本后，用户需要反复调用QTTSAudioGet 接口来获取音频。
            int MSPAPI QTTSTextPut	(const char *   sessionID,
                                     const char * 	textString,
                                     unsigned int 	textLen,
                                     const char * 	params
                                    )

            :param session_id: 由QTTSSessionBegin返回的句柄。
            :param text_string: 字符串指针。指向待合成的文本字符串。最大支持8192个字节（不含’\0’）
            :param params: 本次合成所用的参数，只对本次合成的文本有效。目前为空。

            :return: 成功返回MSP_SUCCESS，否则返回错误代码
        """
        return libmsc.QTTSTextPut(session_id, text_string, params)

    @_is_login
    def QTTSAudioGet(self, session_id):
        """
            获取合成音频。
            用户需要反复获取音频，直到音频获取完毕或函数调用失败。
            在重复获取音频时，如果暂未获得音频数据，需要将当前线程sleep一段时间，以防频繁调用浪费CPU资源。
            const void* MSPAPI QTTSAudioGet	(const char * 	sessionID,
                                             unsigned int * audioLen,
                                             int * 	        synthStatus,
                                             int * 	        errorCode
                                            )

            synth_status说明：
            MSP_TTS_FLAG_STILL_HAVE_DATA = 1   音频还没取完，还有后继的音频
            MSP_TTS_FLAG_DATA_END = 2          音频已经取完

            :param session_id: 由QTTSSessionBegin返回的句柄。

            :return: 返回合成音频长度audio_len、合成音频状态synth_status及错误代码
        """
        return libmsc.QTTSAudioGet(session_id)

    @_is_login
    def QTTSSessionEnd(self, session_id, hints):
        """
            结束本次语音合成。
            本接口和QTTSSessionBegin对应，调用此接口后，该句柄对应的相关资源（参数，合成文本，实例等）都会被释放，用户不应再使用该句柄。
            int MSPAPI QTTSSessionEnd(const char * 	sessionID,
                                      const char * 	hints
                                     )

            :param session_id: 由QTTSSessionBegin返回的句柄
            :param hints: 结束本次语音合成的原因描述，为用户自定义内容。

            :return: 错误代码
        """
        return libmsc.QTTSSessionEnd(session_id, hints)

    @_is_login
    def QTTSGetParam(self, session_id, param_name):
        """
            获取当前语音合成信息，如当前合成音频对应文本结束位置、上行流量、下行流量等。
            以查询上行流量为例，获取到的是本次合成当前累计的上行流量。下行流量查询与此相似。
            int MSPAPI QTTSGetParam	(const char * 	sessionID,
                                     const char * 	paramName,
                                     char *     	paramValue,
                                     unsigned int * valueLen
                                    )

            param_name说明：
            在线/离线业务    参数名称         意义
            在线            sid           服务端会话ID，长度为32字节
            在线            upflow        上行数据量。
            在线            downflow      下行数据量
            通用            ced           当前合成音频对应文本结束位置

            :param session_id: 由QTTSSessionBegin返回的句柄，如果为NULL，获取MSC的设置信息
            :param param_name: 参数名，一次调用只支持查询一个参数

            :return: 获取到的信息及错误代码
        """
        return libmsc.QTTSGetParam(session_id, param_name)

    # ///////////////////////////////////////////////////////////
    # 语音测评
    # //////////////////////////////////////////////////////////
    @_is_login
    def QISESessionBegin(self, params, user_model_id):
        return libmsc.QISESessionBegin(params, user_model_id)

    @_is_login
    def QISETextPut(self, session_id, text_string, params):
        return libmsc.QISETextPut(session_id, text_string, params)

    @_is_login
    def QISEAudioWrite(self, session_id, wave_data, count, length, audio_status):
        return libmsc.QISEAudioWrite(session_id, wave_data, count, length, audio_status)

    @_is_login
    def QISEGetResult(self, session_id):
        return libmsc.QISEGetResult(session_id)

    # ///////////////////////////////////////////////////////////
    # 语音唤醒 （使用AIUI模块，无需唤醒接口）
    # //////////////////////////////////////////////////////////
    @_is_login
    def QIVWSessionBegin(self, grammar_list, params):
        return libmsc.QIVWSessionBegin(grammar_list, params)

    @_is_login
    def QIVWSessionEnd(self, session_id, hints):
        return libmsc.QIVWSessionEnd(session_id, hints)

    @_is_login
    def QIVWAudioWrite(self, session_id, audio_data, count, length, audio_status):
        return libmsc.QIVWAudioWrite(session_id, audio_data, count, length, audio_status)

    @_is_login
    def QIVWRegisterNotify(self, session_id, callback):
        return libmsc.QIVWRegisterNotify(session_id, callback)


if __name__ == "__main__":
    pass





