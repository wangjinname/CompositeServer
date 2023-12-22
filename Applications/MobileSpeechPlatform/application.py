import configparser
import os
import threading
import time
import requests
import json
import math
import random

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

class Test(threading.Thread):
    interval = 0.01

    def __init__(self, interface):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        self.interface = interface
        self.testing = False

    def run(self) -> None:
        time.sleep(10)
        self.testing = True

        Safe_Base = self.interface.ScriptGetPose("SAFE", "Base")

        Point1_Base = self.interface.ScriptGetPose("Point1_01", "Base")
        Point1_Prepare = self.interface.ScriptGetPose("Point1_01", "Prepare")
        Point1_On = self.interface.ScriptGetPose("Point1_01", "On")

        Point2_Base = self.interface.ScriptGetPose("Point2_01", "Base")
        Point2_Prepare = self.interface.ScriptGetPose("Point2_01", "Prepare")
        Point2_On = self.interface.ScriptGetPose("Point2_01", "On")

        Point3_Base = self.interface.ScriptGetPose("Point3_01", "Base")
        Point3_Prepare = self.interface.ScriptGetPose("Point3_01", "Prepare")
        Point3_On = self.interface.ScriptGetPose("Point3_01", "On")

        while self.testing:
            for i in range(10):
                vel = random.uniform(10.0, 80.0)
                acc = vel * 1.5
                joints = [random.uniform(-45.0, 0.0), random.uniform(200.0, 400.0) / 1000,
                          random.uniform(-45.0, 45.0), random.uniform(-100.0, 100.0), 0.0]
                joints[4] = -(joints[2] + joints[3])

                waypoints = {'joint': joints, 'pose': [0.0, 0.0, 0.0, [0.0, 0.0, 0.0, 0.0]]}
                self.interface.ScriptMove(waypoints, 'JMove', vel, acc)
                time.sleep(1)

            self.interface.ScriptMove(Safe_Base, 'JMove', 40, 60, True)

            self.interface.ScriptMove(Point1_Base, 'JMove', 40, 60)
            self.interface.ScriptMove(Point1_Prepare, 'JMove', 40, 60, True)
            self.interface.ScriptMove(Point1_On, 'JMove', 20, 40, True)
            time.sleep(2)
            self.interface.ScriptMove(Point1_Prepare, 'JMove', 40, 60, True)
            self.interface.ScriptMove(Point1_Base, 'JMove', 40, 60, True)

            self.interface.ScriptMove(Point2_Base, 'JMove', 40, 60)
            self.interface.ScriptMove(Point2_Prepare, 'JMove', 40, 60, True)
            self.interface.ScriptMove(Point2_On, 'JMove', 20, 40, True)
            time.sleep(2)
            self.interface.ScriptMove(Point2_Prepare, 'JMove', 40, 60, True)
            self.interface.ScriptMove(Point2_Base, 'JMove', 40, 60, True)

            self.interface.ScriptMove(Point3_Base, 'JMove', 40, 60)
            self.interface.ScriptMove(Point3_Prepare, 'JMove', 40, 60, True)
            self.interface.ScriptMove(Point3_On, 'JMove', 1, 10, True)
            time.sleep(2)
            self.interface.ScriptMove(Point3_Prepare, 'JMove', 40, 60, True)
            self.interface.ScriptMove(Point3_Base, 'JMove', 40, 60, True)

            self.interface.ScriptMove(Safe_Base, 'JMove', 20, 20, True)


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
        self.__msp.build_grammar(bnf="command.bnf")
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

        self.testing = None

    def loop(self, interface):
        # Application manager will execute this function in 100ms
        # Do not block this function for a long time
        print("Mobile Speech Platform loop")
        # 清除唤醒状态并等待唤醒
        print("清除唤醒状态并等待唤醒")
        self.__msp.qivw()
        # 开始识别
        print("开始识别")
        # welcome = self.__msp.qtts("我在，欢迎来到华测水质智慧实验室")
        isr = self.__msp.qisr(duration=3)
        print(isr)
        result = "抱歉，我没有听清，请重说一遍"
        if isr:
            # if "开始测试" in isr:
            #     if self.testing is None:
            #         self.testing = Test(interface)
            #         self.testing.start()
            #         result = "测试开始，要动作了，请小心"
            #     else:
            #         result = "测试已经开始"
            # if "停止测试" in isr:
            #     if self.testing is not None:
            #         self.testing.testing = False
            #         self.testing.join()
            #         self.testing = None
            #         result = "测试停止，已经复位"
            #     else:
            #         result = "测试未开始"
            # if "开始今天的实验" in isr:
            #     t = threading.Thread(target=self.working, args=(interface,))
            #     t.start()
            #     result = "好的"
            if "请帮我拿一个96孔板" in isr:
                t = threading.Thread(target=self.working, args=(interface,))
                t.start()
                result = "好的，请稍等"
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

    def working(self, interface):
        print("开始")
        # PCR_01_Base = interface.ScriptGetPose("PCR_01", "Base")
        # PCR_01_Out = interface.ScriptGetPose("PCR_01", "Out")
        # PCR_01_Prepare = interface.ScriptGetPose("PCR_01", "Prepare")
        # PCR_01_On = interface.ScriptGetPose("PCR_01", "On")
        #
        # interface.ScriptMove(PCR_01_Base, 'JMove', 40, 60, True)
        # interface.ScriptMoveTo("LM7", 0, 0)
        # interface.ScriptMove(PCR_01_Out, 'JMove', 40, 60, True)
        # interface.ScriptMove(PCR_01_Prepare, 'LMove', 40, 60, True)
        # interface.ScriptMove(PCR_01_On, 'LMove', 40, 60, True)
        # time.sleep(2)
        # interface.ScriptMove(PCR_01_Prepare, 'LMove', 40, 60, True)
        # interface.ScriptMove(PCR_01_Out, 'LMove', 40, 60, True)
        # interface.ScriptMove(PCR_01_Base, 'JMove', 40, 60, True)
        # interface.ScriptMoveTo("LM2", 0, 0)
        interface.Transfer("HX_Stack02_R1C1D1", "固定点_01")
        print("结束")
