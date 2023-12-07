import copy
import queue
import threading
import time

import serial
import json


# /********************************************************************************************************************/
# /************************************************      AIUI R818      ***********************************************/
# /********************************************************************************************************************/
# 通讯定义
SYNC_HEAD = b'\xa5'
USER_ID = b'\x01'
STATIC_CONTENT = b'\xa5\x00\x00\x00'


# 消息类型
class MessageType(object):
    HAND_SHAKE = b'\x01'
    DEVICE_MESSAGE = b'\x04'
    CONTROLLER_MESSAGE = b'\x05'
    CONFIRM = b'\xff'


# 主控消息类型
class ControllerMessageType(object):
    WAKEUP_KEYWORDS = "wakeup_keywords"
    MANUAL_WAKEUP = "manual_wakeup"
    SWITCH_MIC = "switch_mic"
    SETTING = "setting"
    VERSION = "version"


# 主控消息类型
class DeviceMessageType(object):
    AIUI_EVENT = "aiui_event"


# 消息定义
class ControllerMessage(object):
    def __init__(self, message_id=None, message_type=None, message_content=None):
        self.message_id = message_id
        self.message_type = message_type
        self.message_content = message_content

    # 转化成字符串
    def to_bytes(self):
        if self.message_content is not None:
            return json.dumps({"type": self.message_type, "content": self.message_content}).encode("utf-8")
        else:
            return json.dumps({"type": self.message_type}).encode("utf-8")


# 接收线程
class Receiving(threading.Thread):
    __buffer_lock = False

    def __init__(self, serial):
        super().__init__()
        self.setDaemon(True)
        self.__serial = serial
        self.__buffer = b""
        self.__isAlive = True
        # 控制命令消息池
        self.__dpool = dict()
        self.start()

    def __lock_buffer(self):
        self.__buffer_lock = True

    def __unlock_buffer(self):
        self.__buffer_lock = False

    def __buffer_is_locked(self):
        return self.__buffer_lock

    def run(self):
        while self.__isAlive:
            try:
                buf = self.__serial.read()
            except Exception as err:
                buf = b''
            if buf != b'':
                self.__buffer += buf
                # 查找包头
                if len(self.__buffer) > 2:
                    if self.__buffer.startswith(SYNC_HEAD + USER_ID):
                        # 获取数据长度
                        first_header = self.__buffer.find(SYNC_HEAD + USER_ID)
                        # 获取消息类型
                        message_type_index = first_header + len(SYNC_HEAD + USER_ID)
                        message_type = self.__buffer[message_type_index: message_type_index + 1]
                        # 获取消息长度
                        length_index = first_header + len(SYNC_HEAD + USER_ID) + 1
                        if len(self.__buffer) < length_index + 1:
                            continue
                        length = self.__buffer[length_index: length_index + 2]
                        length = int().from_bytes(length, byteorder='little', signed=False)
                        # 获取消息ID
                        msg_id_index = first_header + len(SYNC_HEAD + USER_ID) + 3
                        if len(self.__buffer) < msg_id_index + 1:
                            continue
                        message_id = self.__buffer[msg_id_index: msg_id_index + 2]
                        message_id = int().from_bytes(message_id, byteorder='little', signed=False)
                        # 获取数据
                        data_index = first_header + len(SYNC_HEAD + USER_ID) + 5
                        if len(self.__buffer) < data_index + 1:
                            continue
                        data = self.__buffer[data_index: data_index + length]
                        # 获取校验码
                        checkcode_index = first_header + len(SYNC_HEAD + USER_ID) + 5 + length
                        if len(self.__buffer) < checkcode_index + 1:
                            continue
                        checkcode = self.__buffer[checkcode_index: checkcode_index + 1]
                        # 加入消息池
                        self.__lock_buffer()
                        self.__dpool[message_id] = {"message_type": message_type,
                                                    "length": length,
                                                    "message_id": message_id,
                                                    "data": data,
                                                    "checkcode": checkcode}
                        self.__unlock_buffer()
                        self.__buffer = self.__buffer[checkcode_index + 1:]
                    else:
                        # 剔除包头前异常数据
                        first_header = self.__buffer.find(SYNC_HEAD + USER_ID)
                        if first_header == -1:
                            self.__buffer = b""
                        else:
                            self.__buffer = self.__buffer[first_header:]
            time.sleep(0.01)

    def get_dpool(self):
        self.__lock_buffer()
        dpool = copy.deepcopy(self.__dpool)
        self.__unlock_buffer()
        return dpool

    def pop_dpool(self, key):
        self.__lock_buffer()
        self.__dpool.pop(key)
        self.__unlock_buffer()

    def shutdown(self):
        self.__isAlive = False
        self.join()


class AIUIR818Communication(threading.Thread):
    __buffer_lock = False

    MAX_MESSAGE_ID = 65536
    MESSAGE_ID = 0

    TIMEOUT = 0.05

    def __init__(self, port, baudrate, timeout):
        super().__init__()
        self.setDaemon(True)
        # 接收队列
        self.__send_queue = queue.Queue()
        # 数据池
        self.__recv_pool = dict()
        # 回调方法
        self.__callbacks = list()
        # 串口通讯句柄
        self.__serial = serial.Serial(port, baudrate, bytesize=8, parity='N', stopbits=1, timeout=timeout)
        # 接收线程
        self.__receiving = Receiving(self.__serial)
        # 是否唤醒标志
        self.__is_awaken = False
        self.__awaken_data = None
        # 运行状态标志
        self.__isAlive = False
        self.start()

    def __lock_buffer(self):
        self.__buffer_lock = True

    def __unlock_buffer(self):
        self.__buffer_lock = False

    def __buffer_is_locked(self):
        return self.__buffer_lock

    # ///////////////////////////////////////////////////////////
    # Transmit function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def checksum(target):
        """
            Checksum.

            :param target: Target message

            :return: Checksum number
        """
        checkcode = 0
        for byte in target:
            checkcode += byte
        checkcode = ~checkcode % 0x100 + 1
        return checkcode

    def __get_message_id(self):
        """
            Get message id, automatic cycle from 0 to 65535.

            :return: Message id
        """
        self.MESSAGE_ID += 1
        return self.MESSAGE_ID % self.MAX_MESSAGE_ID

    def __transmit(self, message_type, content):
        """
            Transmit message.

            :param message_type: Message type
            :param value: parameter value

            :return: Value of object dictionary
        """
        # 生成消息
        message_id = self.__get_message_id()
        message = ControllerMessage(message_id=message_id,
                                    message_type=message_type,
                                    message_content=content)
        # 加入队列
        self.__send_queue.put(message)
        # 等待返回
        response = None
        while self.__isAlive:
            if message_id in self.__recv_pool.keys():
                # 获取数据
                recv = copy.deepcopy(self.__recv_pool[message_id])
                self.__lock_buffer()
                self.__recv_pool.pop(message_id)
                self.__unlock_buffer()
                return recv
            time.sleep(0.01)

    def run(self) -> None:
        """
            Main loop

            :return:
        """
        try:
            self.__isAlive = True
            while self.__isAlive:
                # 从队列中获取数据
                try:
                    msg = self.__send_queue.get_nowait()
                except queue.Empty as err:
                    dpool = self.__receiving.get_dpool()
                    for key in dpool.keys():
                        message = dpool[key]
                        if message['message_type'] == MessageType.HAND_SHAKE:
                            # 生成确认消息
                            head = SYNC_HEAD + USER_ID + MessageType.CONFIRM
                            length = len(STATIC_CONTENT).to_bytes(2, 'little')
                            message_id = key.to_bytes(2, 'little')
                            target = head + length + message_id + STATIC_CONTENT
                            checkcode = self.checksum(target).to_bytes(1, 'little')
                            # 发送数据
                            self.__serial.write(target + checkcode)
                            self.__receiving.pop_dpool(key)
                        if message["message_type"] == MessageType.DEVICE_MESSAGE:
                            data = message["data"]
                            data = json.loads(data.decode("utf-8"))
                            if data["type"] == DeviceMessageType.AIUI_EVENT:
                                for callback in self.__callbacks:
                                    if callable(callback):
                                        callback(data)
                                self.__is_awaken = True
                                self.__awaken_data = data
                            self.__receiving.pop_dpool(key)
                else:
                    assert isinstance(msg, ControllerMessage)
                    try:
                        # 生成数据
                        head = SYNC_HEAD + USER_ID + MessageType.CONTROLLER_MESSAGE
                        length = len(msg.to_bytes()).to_bytes(2, 'little')
                        message_id = msg.message_id.to_bytes(2, 'little')
                        target = head + length + message_id + msg.to_bytes()
                        checkcode = self.checksum(target).to_bytes(1, 'little')
                        # 发送数据并检查返回
                        self.__serial.write(target + checkcode)
                        # 等待返回
                        while self.__isAlive:
                            dpool = self.__receiving.get_dpool()
                            for key in list(dpool.keys()):
                                message = dpool[key]
                                if message['message_type'] == MessageType.CONFIRM:
                                    self.__receiving.pop_dpool(key)
                                if message["message_type"] == MessageType.DEVICE_MESSAGE:
                                    data = message["data"]
                                    data = json.loads(data.decode("utf-8"))
                                    if data["type"] == msg.message_type:
                                        self.__lock_buffer()
                                        self.__recv_pool[msg.message_id] = data
                                        self.__unlock_buffer()
                                        # 生成确认消息
                                        head = SYNC_HEAD + USER_ID + MessageType.CONFIRM
                                        length = len(STATIC_CONTENT).to_bytes(2, 'little')
                                        message_id = msg.message_id.to_bytes(2, 'little')
                                        target = head + length + message_id + STATIC_CONTENT
                                        checkcode = self.checksum(target).to_bytes(1, 'little')
                                        # 发送数据
                                        self.__serial.write(target + checkcode)
                                        self.__receiving.pop_dpool(key)
                            if msg.message_id in list(self.__recv_pool.keys()):
                                break
                    except Exception as err:
                        print(repr(err))
                finally:
                    time.sleep(0.01)
        except Exception as err:
            self.__isAlive = False
            raise err

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def register(self, callback):
        """
            Register function, this function will be call when AIUI R818 is awaken.

            :param callback: Callback function

            :return:
        """
        self.__callbacks.append(callback)

    def unregister_all(self):
        """
            Clear all regsiter function.

            :return:
        """
        self.__callbacks = list()

    def check_awaken(self):
        """
            Check AIUI R818 is awaken or not.

            :return: AIUI R818 is awaken or not
        """
        return self.__is_awaken

    def get_awaken_data(self):
        """
            Get AIUI R818 awaken data, about keyword, score and so on.

            :return: AIUI R818 awaken data
        """
        return self.__awaken_data

    def reset_awaken(self):
        """
            Reset AIUI R818 awaken state

            :return:
        """
        self.__is_awaken = False
        self.__awaken_data = None

    def get_version(self):
        """
            Get AIUI R818 version.

            :return: AIUI R818 version
        """
        return self.__transmit(ControllerMessageType.VERSION, None)

    def change_wakeup_keywords(self, keyword, threshold):
        """
            Change wakeup keywords.

            :param keyword: Keyword string
            :param threshold: Wakeup threshold

            :return:
        """
        content = {"keyword": str(keyword), "threshold": str(threshold)}
        # TODO 判断模块重启
        return self.__transmit(ControllerMessageType.WAKEUP_KEYWORDS, content)

    def manual_wakeup(self, beam):
        """
            Wakeup AIUI R818 manually.

            :param beam: Beam number

            :return:
        """
        content = {"beam": beam}
        return self.__transmit(ControllerMessageType.MANUAL_WAKEUP, content)

    def switch_mic(self, mic):
        """
            Switch mic.

            :param mic: Mic type, [mic4, mic6, mic6_circle]

            :return:
        """
        content = {"mic": str(mic)}
        return self.__transmit(ControllerMessageType.SWITCH_MIC, content)

    def setting(self, group, key, value):
        """
            Change setting.
            This operation carries risks.

            :param group: Section in ini config file
            :param key: key base section in ini config file
            :param value: Value of key

            :return:
        """
        content = {"group": str(group), "key": str(key), "value": str(value)}
        return self.__transmit(ControllerMessageType.SETTING, content)

    def shutdown(self):
        """
            Shutdown connection.

            :return:
        """
        self.__isAlive = False
        if self.__serial is not None:
            self.__serial.close()
        self.join()


if __name__ == "__main__":
    comm = AIUIR818Communication("/dev/ttyUSB0", 115200, 3)
    print(comm.get_version())
    print(comm.get_version())
    comm.shutdown()
