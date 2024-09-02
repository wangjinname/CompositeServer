# -*- coding: utf-8 -*-
import datetime
import time
import json
import threading
import requests
import hashlib
import socket
from queue import Queue

from XimagingApp.kernel.FAO import *
from .clientmanager import ClientManager, TERMINATOR
from ..utils.configureloader import ConfigureLoader
from XimagingApp.views.utils.network import Network

from Utils.defines import *
from Utils.error import *
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('BiosenServer.taskmanager')

# Get equipment info from config file
configureloader = ConfigureLoader()
# Get IP and Port
try:
    EQUIP_IP = configureloader.get_config("NETWORK", "ip")
    if EQUIP_IP == "0.0.0.0":
        EQUIP_IP = ""
        netcards = Network.netcards()
        if netcards is not None:
            for key in netcards.keys():
                info = netcards[key]['info']
                dhcp = info['dhcp4']
                if not dhcp:
                    addresses = info['addresses'][0]
                    ip, mask = addresses.split('/')
                    if ip not in EQUIP_IP:
                        if EQUIP_IP == "":
                            EQUIP_IP += "%s" % ip
                        else:
                            EQUIP_IP += ";%s" % ip
                else:
                    ip = '127.0.0.1'
                    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    try:
                        s.connect(('8.8.8.8', 80))
                        ip = s.getsockname()[0]
                    finally:
                        s.close()
                    if ip not in EQUIP_IP:
                        if EQUIP_IP == "":
                            EQUIP_IP += "%s" % ip
                        else:
                            EQUIP_IP += ";%s" % ip
    EQUIP_PORT = int(configureloader.get_config("NETWORK", "port"))
except Exception as err:
    logger.warning("Get Network setting failed: %s" % repr(err))
    EQUIP_IP = ""
    EQUIP_PORT = 0
# Get equipment_name
EQUIP_NAME = ""
if configureloader.check_config("DEVICE", "equipment_name"):
    EQUIP_NAME = configureloader.get_config("DEVICE", "equipment_name")
# Get equipment_manufacturer
EQUIP_MANUFACTURER = ""
if configureloader.check_config("DEVICE", "equipment_manufacturer"):
    EQUIP_MANUFACTURER = configureloader.get_config("DEVICE", "equipment_manufacturer")
# Get equipment_model
EQUIP_MODEL = ""
if configureloader.check_config("DEVICE", "equipment_model"):
    EQUIP_MODEL = configureloader.get_config("DEVICE", "equipment_model")
# Get equipment_type
EQUIP_TYPE = ""
if configureloader.check_config("DEVICE", "equipment_type"):
    EQUIP_TYPE = configureloader.get_config("DEVICE", "equipment_type")


class GatewayHeatBeat(object):
    def __init__(self):
        """
            网关心跳类
        """
        self.message_id = ""
        self.message_type = MT_GATEWAY_HEART_BEAT
        self.equipment_id = ""
        self.timestamp = ""

    def dumps(self):
        """
            转化称消息字符串

            :return: 消息字符串
        """
        return json.dumps({"message_id": self.message_id, "message_type": self.message_type,
                           "equipment_id": self.equipment_id, "timestamp": self.timestamp}, ensure_ascii=False)


class HeatBeat(object):
    def __init__(self):
        """
            设备心跳类
        """
        self.message_id = ""
        self.message_type = MT_HEART_BEAT
        self.equipment_id = ""
        self.workflow_id = ""
        self.equipment_status = EQUIP_STATUS_READY
        self.actual_device_status = ACTUAL_DEVICE_STATUS_CONNECT
        self.timestamp = ""
        self.connected = 0

    def dumps(self):
        """
            转化称消息字符串

            :return: 消息字符串
        """
        return json.dumps({"message_id": self.message_id, "message_type": self.message_type,
                           "equipment_id": self.equipment_id, "workflow_id": self.workflow_id,
                           "equipment_status": self.equipment_status,
                           "actual_device_status": self.actual_device_status,
                           "connected": self.connected, "timestamp": self.timestamp}, ensure_ascii=False)


class Ack(object):
    def __init__(self):
        """
            Biosen驱动服务ACK消息类
        """
        self.message_id = ""
        self.message_type = MT_ACK
        self.method = ""
        self.equipment_id = ""
        self.workflow_id = ""
        self.experiment_id = "Unknown"
        self.process_info = ""
        self.timestamp = ""

    def dumps(self):
        """
            转化称消息字符串

            :return: 消息字符串
        """
        return json.dumps({"message_id": self.message_id, "message_type": self.message_type,
                           "method": self.method, "equipment_id": self.equipment_id,
                           "workflow_id": self.workflow_id, "experiment_id": self.experiment_id,
                           "process_info": self.process_info, "timestamp": self.timestamp}, ensure_ascii=False)


class Res(object):
    def __init__(self):
        """
            Biosen驱动服务返回消息类
        """
        self.isErr = False

        self.message_id = ""
        self.message_type = MT_HEART_BEAT
        self.method = ""
        self.equipment_id = ""
        self.workflow_id = ""
        self.experiment_id = "Unknown"
        self.data = {}
        self.method_status = MS_COMPLETED
        self.process_info = {}
        self.error = {"error_code": "", "error_text": "", "troubleshoot": TS_NO_PROCESSING}
        self.timestamp = ""

    def dumps(self):
        """
            转化称消息字符串

            :return: 消息字符串
        """
        return json.dumps({"message_id": self.message_id, "message_type": self.message_type,
                           "method": self.method, "equipment_id": self.equipment_id,
                           "workflow_id": self.workflow_id, "experiment_id": self.experiment_id,
                           "data": self.data, "method_status": self.method_status,
                           "process_info": self.process_info, "error": self.error, "timestamp": self.timestamp},
                          ensure_ascii=False)


class PostError(object):
    def __init__(self):
        """
            错误消息推送类
        """
        self.message_id = ""
        self.message_type = "error"
        self.method = ""
        self.equipment_id = ""
        self.workflow_id = ""
        self.experiment_id = "Unknown"
        self.method_message_id = ""
        self.error = {"error_code": "", "error_text": "", "troubleshoot": TS_IGNORE_OR_RETRY_OR_ABORT}
        self.timestamp = ""

    def dumps(self):
        """
            转化称消息字符串

            :return: 消息字符串
        """
        return json.dumps({"message_id": self.message_id, "message_type": self.message_type,
                           "method": self.method, "equipment_id": self.equipment_id,
                           "workflow_id": self.workflow_id, "experiment_id": self.experiment_id,
                           "method_message_id": self.method_message_id, "error": self.error,
                           "timestamp": self.timestamp}, ensure_ascii=False)


class ITask(object):
    def __init__(self, addr, server, raw=""):
        """
            错误消息推送类
        """
        # 句柄
        self.__addr = addr
        self.__server = server
        self.__clientmanager = ClientManager()
        self.__configureloader = ConfigureLoader()
        self.__fao = FAO()
        # 相关状态及标志
        self.block = False
        self.empty = True
        # 任务数据
        self.raw_message = raw
        self.message_id = ""
        self.message_type = MT_HEART_BEAT
        self.method = ""
        self.equipment_id = ""
        self.workflow_id = ""
        self.experiment_id = "Unknown"
        self.parameters = {}
        self.process_info = {}
        self.estimate_time = ""
        self.timeout = ""
        self.description = ""
        self.timestamp = ""

        self.troubleshoot = TS_IGNORE_OR_RETRY_OR_ABORT

        # Get IP and Port
        self.equip_ip = EQUIP_IP
        self.equip_port = EQUIP_PORT
        # Get equipment_name
        self.equip_name = EQUIP_NAME
        # Get equipment_manufacturer
        self.equip_manufacturer = EQUIP_MANUFACTURER
        # Get equipment_model
        self.equip_model = EQUIP_MODEL
        # Get equipment_type
        self.equip_type = EQUIP_TYPE

    def loads(self):
        """
            加载任务

            :return:
        """
        self.empty = False

        if self.raw_message != "":
            dict_msg = json.loads(self.raw_message, strict=False)
            if isinstance(dict_msg["message_id"], str):
                self.message_id = dict_msg["message_id"]
            else:
                raise Exception("Wrong 'message_id'")

            if isinstance(dict_msg["message_type"], int):
                self.message_type = dict_msg["message_type"]
            else:
                raise Exception("Wrong 'message_type'")

            if isinstance(dict_msg["equipment_id"], str):
                self.equipment_id = dict_msg["equipment_id"]
            else:
                raise Exception("Wrong 'equipment_id'")

            # 验证设备ID
            if self.message_type != MT_GATEWAY_HEART_BEAT:
                EQUIPMENT_ID = self.__configureloader.get_config("DEVICE", "equipment_id")
                if self.equipment_id != EQUIPMENT_ID:
                    raise Exception("Wrong 'equipment id'")

            if isinstance(dict_msg["timestamp"], str):
                self.timestamp = dict_msg["timestamp"]
            else:
                raise Exception("Wrong 'timestamp'")

            # 心跳包
            if self.message_type == MT_HEART_BEAT:
                res = HeatBeat()
                res.message_id = self.message_id
                res.equipment_id = self.equipment_id
                res.equipment_status = self.__fao.equip_status
                res.workflow_id = self.__fao.workflow_id
                res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                res.connected = 1
                self.__clientmanager.send(self.__addr, res.dumps(), self.__server)
            # 网关心跳包
            elif self.message_type == MT_GATEWAY_HEART_BEAT:
                res = GatewayHeatBeat()
                res.message_id = self.message_id
                res.equipment_id = self.equipment_id
                res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                self.__clientmanager.send(self.__addr, res.dumps(), self.__server)
            # 错误处理指令
            elif self.message_type == MT_TROUBLESHOOT:
                if isinstance(dict_msg["method"], str):
                    self.method = dict_msg["method"]
                else:
                    raise Exception("Wrong 'method'")

                if isinstance(dict_msg["workflow_id"], str):
                    self.workflow_id = dict_msg["workflow_id"]

                if "experiment_id" in dict_msg.keys():
                    if isinstance(dict_msg["experiment_id"], str):
                        self.experiment_id = dict_msg["experiment_id"]

                if isinstance(dict_msg["troubleshoot"], int):
                    self.troubleshoot = dict_msg["troubleshoot"]
                else:
                    raise Exception("Wrong 'troubleshoot'")

                if isinstance(dict_msg["description"], str):
                    self.description = dict_msg["description"]
                else:
                    raise Exception("Wrong 'description'")
                logger.info("%s receive error handle: %s" % (self.__server, self.raw_message))
            # 普通指令
            elif self.message_type == MT_TASK or self.message_type == MT_QUERY:
                if isinstance(dict_msg["method"], str):
                    self.method = dict_msg["method"]
                else:
                    raise Exception("Wrong 'method'")

                if isinstance(dict_msg["workflow_id"], str):
                    self.workflow_id = dict_msg["workflow_id"]
                else:
                    raise Exception("Wrong 'workflow_id'")

                if "experiment_id" in dict_msg.keys():
                    if isinstance(dict_msg["experiment_id"], str):
                        self.experiment_id = dict_msg["experiment_id"]

                if isinstance(dict_msg["parameters"], dict):
                    self.parameters = dict_msg["parameters"]
                else:
                    raise Exception("Wrong 'parameters'")

                if "process_info" in dict_msg.keys():
                    if isinstance(dict_msg["process_info"], dict):
                        self.process_info = dict_msg["process_info"]
                    else:
                        raise Exception("Wrong 'process_info'")

                if "estimate_time" in dict_msg.keys():
                    if isinstance(dict_msg["estimate_time"], int):
                        self.estimate_time = dict_msg["estimate_time"]
                    else:
                        raise Exception("Wrong 'estimate_time'")

                if "timeout" in dict_msg.keys():
                    if isinstance(dict_msg["timeout"], int):
                        self.timeout = dict_msg["timeout"]
                    else:
                        raise Exception("Wrong 'timeout'")

                if isinstance(dict_msg["description"], str):
                    self.description = dict_msg["description"]
                else:
                    raise Exception("Wrong 'description'")

                logger.info("%s receive: %s" % (self.__server, self.raw_message))
                # ACK
                res = Ack()
                res.message_id = self.message_id
                res.method = self.method
                res.equipment_id = self.equipment_id
                res.workflow_id = self.workflow_id
                res.process_info = self.process_info
                res.experiment_id = self.experiment_id
                res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                self.__clientmanager.send(self.__addr, res.dumps(), self.__server)
                logger.info("ACK: %s." % res.dumps())
        else:
            self.empty = True
        return True

    def execute(self):
        """
            执行任务

            :return:
        """
        if self.empty:
            try:
                self.__fao.status_recover()
            except FAOError:
                pass
        else:
            if self.message_type == MT_TASK or self.message_type == MT_QUERY or self.message_type == MT_TROUBLESHOOT:
                logger.info("The task is going to access %s@%s(%s) function with param: %s"
                            % (self.method, self.message_id, self.message_type, str(self.parameters)))
            # 任务执行
            res = Res()
            res.message_id = self.message_id
            res.message_type = MT_FINISH
            res.method = self.method
            res.equipment_id = self.equipment_id
            res.workflow_id = self.workflow_id
            res.experiment_id = self.experiment_id
            res.process_info = self.process_info
            res.data = {}
            if self.message_type == MT_TASK or self.message_type == MT_QUERY or self.message_type == MT_TROUBLESHOOT:
                # 获取设备状态的默认方法
                if self.method == "GetEquipStatus":
                    res.data = {"status": self.__fao.equip_status}
                    res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                    res.method_status = MS_COMPLETED
                    self.PostEquipStatus(self.__fao.equip_status)
                else:
                    # 接口方法调用
                    if hasattr(self.__fao, self.method):
                        try:
                            if self.method in self.__fao.block_function:
                                self.__fao.workflow_id = self.workflow_id
                            self.parameters["response"] = self.response
                            self.parameters["equip_status"] = self.PostEquipStatus
                            func = getattr(self.__fao, self.method)
                            _ret = func(**self.parameters)
                            if _ret is not None:
                                res.data = _ret
                            res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                            res.method_status = MS_COMPLETED
                        # 可控运行错误
                        except BaseError as error:
                            res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                            res.method_status = MS_FAILED
                            res.error["error_code"] = error.message_code
                            res.error["troubleshoot"] = error.troubleshoot
                            res.error["error_text"] = error.message_text
                            logger.info("%s: %s" % (self.__server, res.dumps()))
                            self.__clientmanager.send(self.__addr, res.dumps(), self.__server)
                            time.sleep(0.1)
                            self.__fao.equip_status = error.status
                            self.PostEquipStatus(self.__fao.equip_status)
                            logger.error("Access %s@%s function error: %s." % (
                                res.method, res.message_id, res.error["error_text"]))
                            return
                        except Exception as error:
                            # 参数错误
                            if self.method + "() got an unexpected keyword argument" in str(error):
                                res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                                res.method_status = MS_FAILED
                                res.error["error_code"] = XIMAGING_ERROR_ILLEGAL_ARGUMENT
                                res.error["troubleshoot"] = TS_IGNORE_OR_RETRY_OR_ABORT
                                res.error["error_text"] = str(error)
                                logger.info("%s: %s" % (self.__server, res.dumps()))
                                self.__clientmanager.send(self.__addr, res.dumps(), self.__server)
                                time.sleep(0.1)
                                self.__fao.equip_status = EQUIP_STATUS_READY
                                self.PostEquipStatus(self.__fao.equip_status)
                                logger.error("Access %s@%s function error: %s." % (
                                    res.method, res.message_id, res.error["error_text"]))
                                return
                            # 未知错误
                            res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                            res.method_status = MS_FAILED
                            res.error["error_code"] = XIMAGING_ERROR_UNKNOWN
                            res.error["troubleshoot"] = TS_IGNORE_OR_RETRY_OR_ABORT
                            res.error["error_text"] = str(error)
                            logger.info("%s: %s" % (self.__server, res.dumps()))
                            self.__clientmanager.send(self.__addr, res.dumps(), self.__server)
                            time.sleep(0.1)
                            self.__fao.equip_status = EQUIP_STATUS_READY
                            self.PostEquipStatus(self.__fao.equip_status)
                            logger.error("Access %s@%s function error: %s." % (
                                res.method, res.message_id, res.error["error_text"]))
                            return
                        finally:
                            if self.method in self.__fao.block_function:
                                self.__fao.workflow_id = ""
                    else:
                        # 接口不存在
                        res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                        res.method_status = MS_FAILED
                        res.error["error_code"] = XIMAGING_ERROR_FUNCTION_INVALID
                        res.error["troubleshoot"] = TS_IGNORE_OR_RETRY_OR_ABORT
                        res.error["error_text"] = "%s function is not exist" % self.method
                        logger.info("%s: %s" % (self.__server, res.dumps()))
                        self.__clientmanager.send(self.__addr, res.dumps(), self.__server)
                        time.sleep(0.1)
                        self.__fao.equip_status = EQUIP_STATUS_READY
                        self.PostEquipStatus(self.__fao.equip_status)
                        logger.error("Access %s@%s function error: %s." % (
                            res.method, res.message_id, res.error["error_text"]))
                        return

                logger.info("%s: %s" % (self.__server, res.dumps()))
                self.__clientmanager.send(self.__addr, res.dumps(), self.__server)
                time.sleep(0.1)
                self.__fao.equip_status = EQUIP_STATUS_READY
                self.PostEquipStatus(self.__fao.equip_status)
                logger.info("Access %s@%s function successfully with data: %s."
                            % (res.method, res.message_id, str(res.data)))

    def response(self, error=None, data=None):
        """
            接口返回消息推送

            :param error: 错误消息
            :param data: 数据消息
            :return:
        """
        if error is not None:
            try:
                post_error = PostError()
                post_error.message_id = self.message_id
                post_error.message_type = "error"
                post_error.equipment_id = self.equipment_id
                post_error.workflow_id = self.workflow_id
                post_error.experiment_id = self.experiment_id
                post_error.method_message_id = ""
                post_error.method = self.method
                post_error.error["error_code"] = str(error.error_code)
                post_error.error["troubleshoot"] = error.troubleshoot
                post_error.error["error_text"] = error.error_text
                post_error.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                params = {'name': hashlib.md5((post_error.dumps() + TERMINATOR).encode("utf-8")).hexdigest()}
                headers = {'Content-Type': 'application/json'}
                URL = self.__configureloader.get_config("DEVICE", "http_uri")
                post_timeout = float(self.__configureloader.get_config("DEVICE", "post_timeout"))
                self.__post(url=URL, data=post_error.dumps(), params=params, headers=headers, timeout=post_timeout)
                logger.error("Post %s@%s function error: %s." % (
                    post_error.method, post_error.message_id, post_error.error["error_text"]))
            except Exception as err:
                if "timed out" in str(err):
                    logger.info("Error Post timed out.")
                else:
                    logger.error("Error Post execute error: %s." % str(err))
        if data is not None:
            try:
                if isinstance(data, PostTrySyncAreas):
                    data.message_id = self.message_id
                    data.method = self.method
                    data.equipment_id = self.equipment_id
                    data.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                    data.data["equipment_id"] = self.equipment_id
                    params = {'name': hashlib.md5((data.dumps() + TERMINATOR).encode("utf-8")).hexdigest()}
                    headers = {'Content-Type': 'application/json'}
                    URL = self.__configureloader.get_config("DEVICE", "http_uri")
                    post_timeout = float(self.__configureloader.get_config("DEVICE", "post_timeout"))
                    self.__post(url=URL, data=data.dumps(), params=params, headers=headers, timeout=post_timeout)
            except Exception as err:
                if "timed out" in str(err):
                    logger.info("TrySyncAreas Post timed out.")
                else:
                    logger.error("TrySyncAreas Post execute error: %s." % str(err))

    def PostEquipStatus(self, status, data_type=DATA_TYPE_STATUS):
        """
            设备状态推送

            :param status: 设备状态
            :param data_type: 数据类型

            :return:
        """
        try:
            equip_id = self.__configureloader.get_config("DEVICE", "equipment_id")
            url = self.__configureloader.get_config("DEVICE", "http_uri")
            post_timeout = float(self.__configureloader.get_config("DEVICE", "post_timeout"))
            data = {"equipment_id": equip_id,
                    "equipment_ip": self.equip_ip,
                    "equipment_port": self.equip_port,
                    "equipment_name": self.equip_name,
                    "equipment_manufacturer": self.equip_manufacturer,
                    "equipment_model": self.equip_model,
                    "equipment_type": self.equip_type,
                    "data_type": data_type,
                    "status": status}
            params = {'name':
                          hashlib.md5((json.dumps(data, ensure_ascii=False) + TERMINATOR).encode("utf-8")).hexdigest()}
            headers = {'Content-Type': 'application/json'}
            self.__post(url=url, data=json.dumps(data, ensure_ascii=False),
                        params=params, headers=headers, timeout=post_timeout)
        except Exception as err:
            if "timed out" in str(err):
                logger.info("EquipStatus Post timed out.")
            else:
                logger.error("EquipStatus Post execute error: %s." % str(err))

    def __post(self, url, data, params, headers, timeout):
        """
            消息推送

            :param url: 推送地址
            :param data: 推送数据
            :param params: 推送参数
            :param headers: 头数据
            :param timeout: 推送超时
            :return:
        """
        try:
            start = time.monotonic()
            while True:
                if timeout == 0:
                    break
                elif (time.monotonic() - start > timeout) and timeout != 0:
                    raise Exception("Can not Post")
                else:
                    try:
                        requests.post(url=url, data=data, params=params, headers=headers, timeout=1)
                        break
                    except Exception as err:
                        if "timed out" in str(err):
                            logger.info("Post timed out.")
                            time.sleep(0.1)
                            continue
                        else:
                            raise err
        except Exception as err:
            logger.error("Post execute error: %s." % repr(err))


class UploadError(threading.Thread):
    __running = False

    def __init__(self, server):
        super().__init__()
        self.setDaemon(True)
        self.__fao = FAO()
        self.__configureloader = ConfigureLoader()
        self.__server = server

    def run(self):
        """
            主线程
        """
        if self.__configureloader.check_config("DEVICE", "error_uri"):
            self.__running = True
            equip_id = self.__configureloader.get_config("DEVICE", "equipment_id")
            url = self.__configureloader.get_config("DEVICE", "error_uri")
            headers = {'Content-Type': 'application/json'}
            while self.__running:
                try:
                    if len(list(self.__fao.events.keys())) > 0:
                        cur_events = self.__fao.events
                        msgList = []
                        for timestamp in cur_events.keys():
                            msgList.append(json.loads(str(cur_events[timestamp])))
                        post_timeout = float(self.__configureloader.get_config("DEVICE", "post_timeout"))
                        data = {"equipmentCode": equip_id,
                                "errorCode": "POSTERROR",
                                "message": str(msgList),
                                "timestamp": int(time.time() * 1000),
                                }
                        params = {'name': hashlib.md5((json.dumps(data, ensure_ascii=False) + TERMINATOR).encode("utf-8")).hexdigest()}

                        self.__post(url=url, data=json.dumps(data, ensure_ascii=False),
                                    params=params, headers=headers, timeout=post_timeout)
                        time.sleep(1)
                    else:
                        post_timeout = float(self.__configureloader.get_config("DEVICE", "post_timeout"))
                        data = {"equipmentCode": equip_id,
                                "errorCode": "",
                                "message": '{}',
                                "timestamp": int(time.time() * 1000),
                                }
                        params = {'name': hashlib.md5((json.dumps(data, ensure_ascii=False) + TERMINATOR).encode("utf-8")).hexdigest()}
                        self.__post(url=url, data=json.dumps(data, ensure_ascii=False),
                                    params=params, headers=headers, timeout=post_timeout)
                        time.sleep(1)
                except Exception as err:
                    logger.error("UploadErrorPost execute error: %s." % repr(err))

    def shutdown(self):
        """
            关闭任务队列

            :return:
        """
        _instance = ITask(None, self.__server)
        self.add(_instance)
        self.join()

    def __post(self, url, data, params, headers, timeout):
        """
            消息推送

            :param url: 推送地址
            :param data: 推送数据
            :param params: 推送参数
            :param headers: 头数据
            :param timeout: 推送超时
            :return:
        """
        try:
            start = time.monotonic()
            while True:
                if time.monotonic() - start > timeout:
                    raise Exception("Can not UploadErrorPost")
                else:
                    try:
                        requests.post(url=url, data=data, params=params, headers=headers, timeout=1)
                        break
                    except Exception as err:
                        if "timed out" in str(err):
                            logger.info("UploadErrorPost timed out.")
                            time.sleep(0.1)
                            continue
                        else:
                            raise err
        except Exception as err:
            logger.error("UploadErrorPost execute error: %s." % repr(err))


class TaskManager(threading.Thread):
    __running = False

    # 线程池区分
    __block_function = FAO.block_function

    def __init__(self, server):
        """
            任务管理器

            :param server: 注册的服务类别
        """
        super().__init__()
        self.setDaemon(True)
        # 句柄
        self.__server = server
        self.__tasks = Queue()
        self.__records = list()
        # 非阻塞队列执行器和阻塞队列执行器
        self.__executor = Executor(self.__server)
        self.__block_executor = BlockExecutor(self.__server)
        self.__upload_error = UploadError(self.__server)

    def run(self):
        """
            主线程

            :return:
        """
        logger.info("Taskmanager setup succeed.")
        self.__running = True
        # 启动队列
        self.__executor.start()
        self.__block_executor.start()
        self.__upload_error.start()
        # 开始执行
        while self.__running:
            # 获取任务
            task = self.__tasks.get()
            try:
                result = task.loads()
                if result:
                    # 队列过滤
                    if task.message_id not in self.__records or task.message_id == "T0000":
                        if task.message_id != "T0000":
                            self.__records.append(task.message_id)
                            if len(self.__records) > 100:
                                self.__records.pop(0)
                        # 空任务，关闭执行器
                        if task.empty:
                            self.__block_executor.clear()
                            self.__block_executor.shutdown()

                            self.__executor.clear()
                            self.__executor.shutdown()

                            self.__running = False

                            task.execute()
                        else:
                            # 添加到执行队列
                            if task.method in self.__block_function:
                                task.block = True
                                self.__block_executor.add(task)
                            else:
                                self.__executor.add(task)
                    else:
                        logger.warning("Load same task: %s" % task.raw_message)
            except Exception as err:
                logger.warning(repr(err))
            time.sleep(0.001)
        logger.info("Taskmanager shutdown succeed.")

    def add_task_message(self, addr, msg):
        """
            添加任务消息

            :param addr: 客户端地址
            :param msg: 任务消息

            :return:
        """
        task = ITask(addr, self.__server, msg)
        try:
            self.__tasks.put(task)
        except Exception as err:
            logger.info("Load task error: " + str(err))

    def shutdown(self):
        """
            关闭任务管理器

            :return:
        """
        self.__tasks.queue.clear()
        self.__tasks.put(ITask(None, self.__server))
        self.join()


class Executor(threading.Thread):
    __running = False

    def __init__(self, server):
        """
            非阻塞队列

            :param server: 注册的服务类别
        """
        super().__init__()
        self.setDaemon(True)
        self.__server = server
        self.__tasks_queue = Queue()

    def run(self):
        """
            主线程

            :return:
        """
        self.__running = True
        while self.__running:
            task = self.__tasks_queue.get()
            if not task.empty:
                task.execute()
                time.sleep(0.001)
            else:
                self.__running = False
                break
        logger.info("Executor shutdown succeed.")

    def add(self, task):
        """
            添加任务

            :param task: 任务
            :return:
        """
        self.__tasks_queue.put(task)

    def clear(self):
        """
            清除任务队列

            :return:
        """
        self.__tasks_queue.queue.clear()

    def shutdown(self):
        """
            关闭任务队列

            :return:
        """
        _instance = ITask(None, self.__server)
        self.add(_instance)
        self.join()


class BlockExecutor(threading.Thread):
    __running = False

    def __init__(self, server):
        """
            阻塞队列

            :param server: 注册的服务类别
        """
        super().__init__()
        self.setDaemon(True)
        self.__server = server
        self.__tasks_queue = Queue()

    def run(self):
        """
            主线程

            :return:
        """
        self.__running = True
        while self.__running:
            task = self.__tasks_queue.get()
            if not task.empty:
                task.execute()
                time.sleep(0.001)
            else:
                self.__running = False
                break
        logger.info("BlockExecutor shutdown succeed.")

    def add(self, task):
        """
            添加任务

            :param task: 任务
            :return:
        """
        self.__tasks_queue.put(task)

    def clear(self):
        """
            清除任务队列

            :return:
        """
        self.__tasks_queue.queue.clear()

    def shutdown(self):
        """
            关闭任务队列

            :return:
        """
        _instance = ITask(None, self.__server)
        self.add(_instance)
        self.join()
