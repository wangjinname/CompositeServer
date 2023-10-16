import configparser
import os
import threading
import time
import requests
import http.server

from .mobile_speech_platform_interface import *


# /********************************************************************************************************************/
# /**********************************************      Confiure Loader      *******************************************/
# /********************************************************************************************************************/
class MyConfigParser(configparser.ConfigParser):
    def __init__(self, *args):
        configparser.ConfigParser.__init__(self, *args)

    def optionxform(self, optionstr):
        return optionstr


class ConfigureLoader(object):
    def __init__(self):
        self.__path = os.path.abspath(os.path.join(os.path.dirname(__file__), 'config', 'config.ini'))
        self.__configure_file = MyConfigParser()
        self.__configure_file.read(self.__path)

    @staticmethod
    def __read_parameter(config_type, config_parameter, config_file):
        if config_type not in config_file:
            error_message = "Section '%s' could not be read." % str(config_type)
            raise Exception(error_message)
        if config_parameter not in config_file[config_type]:
            error_message = "Parameter '%s' in ['%s'] could not be read." % (str(config_parameter), str(config_type))
            raise Exception(error_message)
        return config_file[config_type][config_parameter]

    @staticmethod
    def __check_parameter(config_type, config_parameter, config_file):
        if config_type not in config_file:
            return False
        if config_parameter is not None:
            if config_parameter not in config_file[config_type]:
                return False
        return True

    @staticmethod
    def __write_parameter(config_type, config_parameter, config_value, config_file):
        if not config_file.has_section(config_type):
            config_file.add_section(config_type)
        config_file.set(config_type, config_parameter, config_value)

    def get_config(self, section, key):
        try:
            return self.__read_parameter(section, key, self.__configure_file)
        except configparser.DuplicateOptionError:
            error_message = 'Two parameters have the same name.'
            raise Exception(error_message)
        except configparser.DuplicateSectionError:
            error_message = 'Two parameter sections have the same name.'
            raise Exception(error_message)
        except configparser.MissingSectionHeaderError:
            error_message = 'A section is missing.'
            raise Exception(error_message)

    def check_config(self, section, key=None):
        try:
            return self.__check_parameter(section, key, self.__configure_file)
        except configparser.DuplicateOptionError:
            error_message = 'Two parameters have the same name.'
            raise Exception(error_message)
        except configparser.DuplicateSectionError:
            error_message = 'Two parameter sections have the same name.'
            raise Exception(error_message)
        except configparser.MissingSectionHeaderError:
            error_message = 'A section is missing.'
            raise Exception(error_message)

    def set_config(self, section, key, value):
        try:
            self.__write_parameter(section, key, str(value), self.__configure_file)
            with open(self.__path, "w") as file:
                self.__configure_file.write(file)
        except configparser.DuplicateOptionError:
            error_message = 'Two parameters have the same name.'
            raise Exception(error_message)
        except configparser.DuplicateSectionError:
            error_message = 'Two parameter sections have the same name.'
            raise Exception(error_message)
        except configparser.MissingSectionHeaderError:
            error_message = 'A section is missing.'
            raise Exception(error_message)


# /********************************************************************************************************************/
# /************************************      Mobile Speech Platform Application      **********************************/
# /********************************************************************************************************************/
# class RequestHander(http.server.BaseHTTPRequestHandler):
#     def do_POST(self):
#         self.send_response(200)
#         self.send_header('Content-type', 'text/plain;charset=UTF-8')
#         self.end_headers()
#         self.wfile.write()


class Application(object):
    def __init__(self):
        # 加载配置文件
        configureloader = ConfigureLoader()
        # MSP配置
        self.__msp_port = configureloader.get_config("MSP", "port")
        self.__msp_baudrate = int(configureloader.get_config("MSP", "baudrate"))
        self.__msp_timeout = int(configureloader.get_config("MSP", "timeout"))
        # 实验相关配置
        # 动作相关配置
        self.__experiment_address = configureloader.get_config("EXPERIMENT", "address")
        self.__work_address = configureloader.get_config("WORK", "address")
        # 启动语音模块
        self.__msp = MobileSpeechPlatformInterface()
        self.__msp.initialize(self.__msp_port, self.__msp_baudrate, self.__msp_timeout)

    def loop(self, interface):
        # Application manager will execute this function in 100ms
        # Do not block this function for a long time
        print("Mobile Speech Platform loop")
        # 清除唤醒状态并等待唤醒
        print("清除唤醒状态并等待唤醒")
        self.__msp.qivw()
        self.__msp.playsound("/home/ximaging/ximaging/Applications/MobileSpeechPlatform/wav/please.wav")
        # 开始识别
        print("开始识别")
        isr = self.__msp.qisr(duration=5, bnf="command.bnf")
        print(isr)
        # isr = "查询正在运行的实验"
        # 请求实验接口，获取数据
        try:
            payload = {'command': isr}
            response = requests.post(self.__experiment_address, data=payload, timeout=0.5)
            result = response.text
        except Exception as err:
            result = "当前实验接口有异常"
            print(result)
        # 请求中控语音接口
        try:
            payload = {'agvName': 'AMB-01', 'text': isr}
            headers = {'Content-Type': 'application/json'}
            response = requests.post('http://192.168.10.181:8075/scheduleApp/api/audio/acceptText',
                                     headers=headers, data=json.dumps(payload), timeout=0.5)
        except Exception as err:
            result = "中控语音接口有异常"
            print(result)
        # 语音播报
        print("语音播报")
        wav = self.__msp.qtts(result)
        self.__msp.playsound(wav)
        time.sleep(1)
        return


