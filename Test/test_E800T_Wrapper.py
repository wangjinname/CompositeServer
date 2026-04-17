import binascii
import queue
import threading
import time

import serial

get_data_queuer = queue.Queue()

class Communication(threading.Thread):

    def __init__(self, port, baudrate=115200):
        super().__init__()
        self.__buffer = ""
        self.__recvMsgs = dict()
        self.__port = port
        self.__baudrate = baudrate
        self.__serial = serial.Serial(port, baudrate,
                                      bytesize=8, parity='N', stopbits=1, timeout=0.1)
        self.__isAlive = True
        self.__last_time = None
        self.start()
        print("连接ok")

    def open(self):
        try:
            self.__serial = serial.Serial(self.__port, self.__baudrate, bytesize=8, parity='N', stopbits=1, timeout=10)
            self.__isAlive = True
            self.start()
        except Exception as err:
            print(str(err))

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
                    if (time.time() - self.__last_time) * 1000 > 10:
                        get_data_queuer.put(self.__buffer)
                        self.__buffer = ""
            time.sleep(0.01)

    def send(self, command):
        if self.__isAlive:
            try:
                print("发送数据: ", bytes.fromhex(command))
                self.__serial.write(bytes.fromhex(command))
            except serial.PortNotOpenError:
                error_message = 'Serial Port not open error raise in barcode scanner when send'
                print(error_message)
                self.__isAlive = False
        else:
            raise Exception('Serial is not alive when send')

    def stop(self):
        """
            关闭

            :return:
        """
        self.__isAlive = False
        self.__serial.close()

comm = Communication("COM17")
time.sleep(1)
comm.send("5AA58000060000000000000000000000000000000000000000000000000000000000000000AAAA")
data = get_data_queuer.get()
print("data: ", data)
comm.stop()






