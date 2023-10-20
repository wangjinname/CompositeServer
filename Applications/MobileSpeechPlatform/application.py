import configparser
import os
import threading
import time
import requests
import json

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
        self.__msp_bnf = configureloader.get_config("MSP", "bnf")
        # 实验相关配置
        # 动作相关配置
        self.__experiment_address = configureloader.get_config("EXPERIMENT", "address")
        self.__work_address = configureloader.get_config("WORK", "address")
        # 启动语音模块
        self.__msp = MobileSpeechPlatformInterface()
        self.__msp.initialize(self.__msp_port, self.__msp_baudrate, self.__msp_timeout)
        self.__command_maps = {"中控语音接口有异常": "http_error.wav",
                               "抱歉，我没有听清，请重说一遍": "respeech.wav",
                               "没有找到您想要的": "no_match.wav",
                               "未找到此AGV": "can_not_find_robots.wav",
                               "此AGV无相关地图信息": "no_map.wav",
                               "用户未登录,请登录后重试": "no_login.wav",
                               "未匹配到目的地信息": "no_destination.wav",
                               "无节点信息": "no_node.wav",
                               "生成agv订单失败": "order_failed.wav",
                               "下单成功": "order_succeed.wav"}

    def loop(self, interface):
        # Application manager will execute this function in 100ms
        # Do not block this function for a long time
        print("Mobile Speech Platform loop")
        # 清除唤醒状态并等待唤醒
        print("清除唤醒状态并等待唤醒")
        self.__msp.qivw()
        # 开始识别
        try:
            interface.VehicleSetPosition(155, 10, 20)
            interface.VehicleSetPosition(165, 10, 20)
        except Exception as err:
            print(err)
        print("开始识别")
        isr = self.__msp.qisr(duration=5, bnf=self.__msp_bnf)
        print(isr)
        result = "抱歉，我没有听清，请重说一遍"
        if isr:
            if "实验" in isr:
                # 请求实验接口，获取数据
                try:
                    payload = {'command': isr}
                    response = requests.post(self.__experiment_address, data=payload, timeout=1)
                    result = response.text
                except Exception as err:
                    print(err)
                    result = "中控语音接口有异常"
            else:
                # 请求中控语音接口
                try:
                    payload = {'agvName': 'AMB-01', 'text': isr}
                    headers = {'Content-Type': 'application/json'}
                    response = requests.post('http://192.168.10.181:8075/scheduleApp/api/audio/acceptText',
                                             headers=headers, data=json.dumps(payload), timeout=1)
                except Exception as err:
                    print(err)
                    result = "中控语音接口有异常"
        # 语音播报
        print("语音播报")
        print(result)
        if result in self.__command_maps.keys():
            self.__msp.playsound(os.path.abspath(os.path.join(os.path.dirname(__file__),
                                                              'wav', self.__command_maps[result])))
        else:
            wav = self.__msp.qtts(result)
            self.__msp.playsound(wav)
        time.sleep(1)
        return


