import binascii
import queue
import threading
import time
from enum import Enum
from time import sleep

import serial
from Utils.error import XIMAGING_ERROR_FROZEN, AssertError
from Utils.defines import OFFLINE, ONLINE


class InkjetE800tCommunication(threading.Thread):
    def __init__(self, data_queuer, port, baudrate=115200):
        super().__init__()
        self.__buffer = ""
        self.__port = port
        self.__baudrate = baudrate
        self.__isAlive = False
        self.__serial = None
        self.__last_time = None
        self.__data_queuer = data_queuer

    def open(self):
        if not self.__isAlive:
            try:
                self.queuer_clean()
                self.__serial = serial.Serial(self.__port, self.__baudrate, bytesize=8, parity='N',
                                              stopbits=1, timeout=0)
                self.__isAlive = True
                self.start()
            except Exception as err:
                print("InkjetE800tCommunication open error: ", str(err))
                raise AssertError(XIMAGING_ERROR_FROZEN, err)

    def close(self):
        """
            关闭

            :return:
        """
        self.queuer_clean()
        self.__isAlive = False
        self.__serial.close()

    def queuer_clean(self):
        while not self.__data_queuer.empty():
            self.__data_queuer.get()

    def send(self, command):
        if self.__isAlive:
            try:
                self.queuer_clean()
                print("InkjetE800tCommunication send command: ", command)
                self.__serial.write(bytes.fromhex(command))
                print("InkjetE800tCommunication send ok")
            except serial.PortNotOpenError:
                error_message = 'InkjetE800tCommunication Serial Port not open error raise in barcode scanner when send'
                print(error_message)
                raise AssertError(XIMAGING_ERROR_FROZEN, error_message)
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "InkjetE800tCommunication Serial is not alive")

    def run(self):
        while self.__isAlive:
            try:
                buf = self.__serial.read()
            except serial.PortNotOpenError:
                error_message = 'Serial Port not open error raise in barcode scanner when recv'
                print(error_message)
                self.__isAlive = False
                break
            except Exception as err:
                buf = b''
                print("error: ", str(err))
            if buf != b'':
                self.__last_time = time.time()
                # if len(self.__buffer) == 0:
                #     pass
                buf = str(binascii.b2a_hex(buf))[2:-1]
                self.__buffer += buf
            else:
                if len(self.__buffer) > 0:
                    if (time.time() - self.__last_time) * 1000 > 1000:
                        self.__data_queuer.put(self.__buffer)
                        print("__buffer: ", self.__buffer)
                        self.__buffer = ""
            time.sleep(0.01)


class InkjetE800t(object):
    def __init__(self, port, baudrate=115200):
        self.__is_comm = False
        self.__mode = OFFLINE
        self.port = port
        self.baudrate = baudrate
        self.comm = None
        # 错误记录
        self.last_error = None
        self.callback_model = None
        self.callback = None
        self.get_data_queuer = queue.Queue()

    def initialize(self, enable=ONLINE):
        """喷码机初始化"""
        print("InkjetE800t initialize.")
        if enable == ONLINE:
            self.__mode = ONLINE
            if not self.__is_comm:
                self.open()
                time.sleep(1)
            self.get_device_status()
            self.get_error_info()
            return True
        else:
            self.__mode = OFFLINE

    def open(self):
        self.comm = InkjetE800tCommunication(self.get_data_queuer, port=self.port, baudrate=self.baudrate)
        self.comm.open()
        self.__is_comm = True

    def get_device_status(self):
        """获取喷码机状态"""
        print("InkjetE800t get_device_status.")
        if self.__is_comm:
            self.comm.send("5AA58000060000000000000000000000000000000000000000000000000000000000000000AAAA")
            try:
                # 接收的数据是字符串格式，如"9655aa8100020602aaaa"
                rev_data_str = self.get_data_queuer.get(block=True, timeout=5)
                print("获取喷码机状态rev_data_str", rev_data_str)

                if rev_data_str:
                    # 关键修复：将十六进制字符串转换为字节列表
                    # 例如 "9655aa" 转换为 [0x96, 0x55, 0xAA]
                    rev_data = []
                    for i in range(0, len(rev_data_str), 2):
                        hex_str = rev_data_str[i:i+2]
                        rev_data.append(int(hex_str, 16))

                    # 现在可以正确解析字节列表了
                    print("转换后的字节列表:", [hex(b) for b in rev_data])

                    # 检查帧头是否正确 (96 55 AA 81)
                    if len(rev_data) >= 4 and rev_data[:4] == [0x96, 0x55, 0xAA, 0x81]:
                        # 状态码在第8个位置（索引7），对应值0x02
                        if len(rev_data) >= 8:
                            status_code = rev_data[7]
                            print(f"解析到状态码: 0x{status_code:02X}")

                            # 状态映射表
                            status_map = {
                                0x00: "墨线关闭了",
                                0x01: "墨线关闭中",
                                0x02: "墨线已开启但喷印未打开",  # 这就是你期望的状态
                                0x03: "墨线开启中",
                                0x04: "墨线已开启且喷印打开"
                            }

                            print("喷码机状态:", status_map.get(status_code, f"未知状态 (0x{status_code:02X})"))
                            return status_code
                        else:
                            print("数据长度不足，无法提取状态码")
                    else:
                        print("帧头不匹配，无法解析")
                else:
                    print("未收到有效数据")

            except Exception as e:
                print(f"获取状态时发生错误: {str(e)}")
            return None
        else:
            raise AssertError("Device not connected")



    def get_error_info(self):
        """获取喷码机异常信息"""
        print("InkjetE800t get_error_info.")
        if self.__is_comm:
            self.comm.send("5AA58000050000000000000000000000000000000000000000000000000000000000000000AAAA")
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            print("获取喷码机异常信息rev_data", rev_data)
            if len(rev_data) > 0:
                if rev_data[0] == 0x96 and rev_data[1] == 0x55 and rev_data[2] == 0xAA and rev_data[3] == 0x81 and \
                        rev_data[6] == 0x05:
                    if rev_data[7] == 0x00:
                        print("喷码机无异常")
                    else:
                        print("喷码机异常 code: ", rev_data[7])
                        raise AssertError(XIMAGING_ERROR_FROZEN, "喷码机异常 code: %s" % rev_data[7])
            else:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data is none")
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def open_print(self):
        """开启喷印"""
        print("InkjetE800t open_print.")
        if self.__is_comm:
            self.comm.send("5AA58000070000000000000000000000000000000000000000000000000000000000000000AAAA")
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            print("开启喷印rev_data",rev_data)
            sleep(0.5)
            if len(rev_data) > 0:
                if rev_data.index("96") != 0:
                    raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
                else:
                    return True
            else:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data is none")
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def close_print(self):
        """关闭喷印"""
        print("InkjetE800t close_print.")

        if self.__is_comm:
            self.comm.send("5AA58000080000000000000000000000000000000000000000000000000000000000000000AAAA")
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            print("关闭喷印rev_data", rev_data)
            if len(rev_data) > 0:
                if rev_data.index("96") != 0:
                    raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
                else:
                    return True
            else:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data is none")
        else:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def clean_open_ink(self):
        """开启墨线（循环等待，查询到墨线开启后结束）"""
        print("InkjetE800t open_ink.")
        if not self.__is_comm:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

        status = self.get_device_status()
        if status in [0x02, 0x04]:
            print(f"清洗开墨线跳过：墨线已处于开启状态")
            return True

        cmd = "5AA58000030000000000000000000000000000000000000000000000000000000000000000AAAA"
        self.comm.send(cmd)

        max_wait = 300  # 最大等待300秒（避免无限阻塞）
        start_time = time.time()
        while True:
            if time.time() - start_time > max_wait:
                raise AssertError(
                    XIMAGING_ERROR_FROZEN,
                    "Open ink timeout (300s)：未查询到墨线开启状态"
                )

            status = self.get_device_status()
            print("status", status)

            if status == 0x03:
                print("Ink opening... Wait 1s（当前为开启中，未稳定）")
                time.sleep(1)
            elif status in [0x02, 0x04]:
                print(f"Ink opened successfully：当前状态已开启")
                break
        return True

    def clean_close_ink(self):
        """关闭墨线（循环等待，查询到墨线关闭后结束）"""
        print("InkjetE800t close_ink.")
        if not self.__is_comm:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

        status = self.get_device_status()
        if status in [0x00]:
            print(f"清洗开墨线跳过：墨线已处于关闭状态")
            return True

        cmd = "5AA58000040000000000000000000000000000000000000000000000000000000000000000AAAA"
        self.comm.send(cmd)

        max_wait = 300  # 最大等待300秒（与开墨线保持一致超时逻辑）
        start_time = time.time()
        while True:
            # 超时保护：超过300秒未关闭则抛出异常
            if time.time() - start_time > max_wait:
                raise AssertError(
                    XIMAGING_ERROR_FROZEN,
                    "Close ink timeout (300s)：未查询到墨线关闭状态"
                )

            status = self.get_device_status()

            if status == 0x01:
                # 协议“附2”状态0x01：墨线关闭中（未稳定，继续等待）
                print("Ink closing... Wait 1s（当前为关闭中，未稳定）")
                time.sleep(1)
            elif status == 0x00:
                # 协议“附2”状态0x00：墨线关闭了（稳定状态，结束循环）
                print(f"Ink closed successfully：当前状态：墨线已关闭")
                break

        return True

    def open_ink(self):
        """开启墨线（循环等待，查询到墨线开启后结束）"""
        if not self.__is_comm:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

        status = self.get_device_status()
        if status in [0x02, 0x04]:
            print(f"清洗开墨线跳过：墨线已处于开启状态")
            return True

        cmd = "5AA58000010000000000000000000000000000000000000000000000000000000000000000AAAA"
        self.comm.send(cmd)

        max_wait = 300  # 最大等待300秒（避免无限阻塞）
        start_time = time.time()
        while True:
            if time.time() - start_time > max_wait:
                raise AssertError(
                    XIMAGING_ERROR_FROZEN,
                    "Open ink timeout (300s)：未查询到墨线开启状态"
                )

            status = self.get_device_status()
            print("status", status)

            if status == 0x03:
                print("Ink opening... Wait 1s（当前为开启中，未稳定）")
                time.sleep(1)
            elif status in [0x02, 0x04]:
                print(f"Ink opened successfully：当前状态已开启")
                break

        return True

    def close_ink(self):
        """关闭墨线（循环等待，查询到墨线关闭后结束）"""
        print("InkjetE800t close_ink.")
        if not self.__is_comm:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

        status = self.get_device_status()
        if status in [0x00]:
            print(f"清洗开墨线跳过：墨线已处于关闭状态")
            return True

        cmd = "5AA58000020000000000000000000000000000000000000000000000000000000000000000AAAA"
        self.comm.send(cmd)

        max_wait = 300  # 最大等待300秒（与开墨线保持一致超时逻辑）
        start_time = time.time()
        while True:
            # 超时保护：超过300秒未关闭则抛出异常
            if time.time() - start_time > max_wait:
                raise AssertError(
                    XIMAGING_ERROR_FROZEN,
                    "Close ink timeout (300s)：未查询到墨线关闭状态"
                )

            status = self.get_device_status()

            if status == 0x01:
                print("Ink closing... Wait 1s（当前为关闭中，未稳定）")
                time.sleep(1)
            elif status == 0x00:
                print(f"Ink closed successfully：当前状态：墨线已关闭")
                break

        return True

    def print_txt(self, content):
        """Inkjek_e800t
            打印文字

            :param content: 文字内容
            :return: 操作是否成功
        """
        print("InkjetE800t print_txt.")
        if not self.__is_comm:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

        try:
            content_hex = content.encode('utf-16-be').hex()
            data_length = len(content_hex) // 2
            data_length_hex = f"{data_length:04x}"
            frame_number = "0005010000010000000001010000010000000000000000000000000000000000"
            command = f"5AA501{frame_number}{data_length_hex}{content_hex}AAAA"
            # command ="5AA5010005010000010000000001010000010000000000000000000000000000000000000400300032AAAA"
            print("打印文字命令",command)

            self.comm.send(command)
            rev_data = self.get_data_queuer.get(block=True, timeout=5)
            print("打印文字rev_data", rev_data)

            if len(rev_data) > 0:
                print("rev_data index :", rev_data.index("96"))
                if rev_data.index("96") != 0:
                    raise AssertError(XIMAGING_ERROR_FROZEN, "Received data format is abnormal")
                else:
                    return True
            else:
                raise AssertError(XIMAGING_ERROR_FROZEN, "Received data is none")
        except queue.Empty:
            raise AssertError(XIMAGING_ERROR_FROZEN, "Device not connected")

    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        pass
