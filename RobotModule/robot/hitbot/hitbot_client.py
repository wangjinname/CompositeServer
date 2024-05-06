import datetime
import socket
import threading
import time
import copy
import json

from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('hitbot_client')


BASE_START = "{"
BASE_STOP = "}"
TERMINATOR = "#!HxSEP!#"
IDENTIFIER = "@"

IT_HEART_BEAT = 0
IT_TASK = 1
IT_QUERY = 2
IT_ERROR_HANDLE = 3

RT_SOURCE = 0
RT_ACK = 1
RT_FINISH = 2
RT_ERROR = 3

TS_NO_PROCESSING = 0
TS_IGNORE = 1
TS_RETRY = 2
TS_IGNORE_OR_RETRY = 3
TS_ABORT = 4
TS_IGNORE_OR_ABORT = 5
TS_RETRY_OR_ABORT = 6
TS_IGNORE_OR_RETRY_OR_ABORT = 7

TKS_SCHEDULED = 0
TKS_IN_PROGRESS = 1
TKS_COMPLETED = 2
TKS_FAILED = 3
TKS_CANCELED = 4


class Res(object):
    def __init__(self):
        self.is_err = False

        self.timestamp = ""
        self.instruction_id = ""
        self.instruction = ""
        self.response_type = ""
        self.data = {}
        self.task_status = TKS_COMPLETED
        self.checksum = 0

    @staticmethod
    def loads(dict_msg):
        res = Res()
        if isinstance(dict_msg["timestamp"], str):
            res.timestamp = dict_msg["timestamp"]
        else:
            raise Exception("Wrong 'timestamp'")

        if isinstance(dict_msg["instruction_id"], str):
            res.instruction_id = dict_msg["instruction_id"]
        else:
            raise Exception("Wrong 'instruction_id'")

        if isinstance(dict_msg["instruction"], str):
            res.instruction = dict_msg["instruction"]
        else:
            raise Exception("Wrong 'instruction'")

        if isinstance(dict_msg["response_type"], int):
            res.response_type = dict_msg["response_type"]
        else:
            raise Exception("Wrong 'response_type'")

        if isinstance(dict_msg["data"], dict):
            res.data = dict_msg["data"]
        else:
            raise Exception("Wrong 'data'")

        if isinstance(dict_msg["task_status"], int):
            res.task_status = dict_msg["task_status"]
        else:
            raise Exception("Wrong 'task_status'")

        if isinstance(dict_msg["checksum"], int):
            res.checksum = dict_msg["checksum"]
        else:
            raise Exception("Wrong 'checksum'")
        return res


class Source(object):
    def __init__(self):
        self.timestamp = ""
        self.instruction_id = ""
        self.instruction = ""
        self.response_type = ""
        self.data = {}
        self.checksum = 0

    @staticmethod
    def loads(dict_msg):
        source = Source()
        if isinstance(dict_msg["timestamp"], str):
            source.timestamp = dict_msg["timestamp"]
        else:
            raise Exception("Wrong 'timestamp'")

        if isinstance(dict_msg["instruction_id"], str):
            source.instruction_id = dict_msg["instruction_id"]
        else:
            raise Exception("Wrong 'instruction_id'")

        if isinstance(dict_msg["instruction"], str):
            source.instruction = dict_msg["instruction"]
        else:
            raise Exception("Wrong 'instruction'")

        if isinstance(dict_msg["response_type"], int):
            source.response_type = dict_msg["response_type"]
        else:
            raise Exception("Wrong 'response_type'")

        if isinstance(dict_msg["data"], dict):
            source.data = dict_msg["data"]
        else:
            raise Exception("Wrong 'data'")

        if isinstance(dict_msg["checksum"], int):
            source.checksum = dict_msg["checksum"]
        else:
            raise Exception("Wrong 'checksum'")
        return source


class Err(object):
    def __init__(self):
        self.error = {"code": 0, "troubleshooting": TS_NO_PROCESSING, "message": ""}
        self.timestamp = ""
        self.instruction_id = ""
        self.instruction = ""
        self.response_type = RT_ERROR
        self.data = {}
        self.checksum = 0

    @staticmethod
    def loads(dict_msg):
        err = Err()
        if isinstance(dict_msg["timestamp"], str):
            err.timestamp = dict_msg["timestamp"]
        else:
            raise Exception("Wrong 'timestamp'")

        if isinstance(dict_msg["instruction_id"], str):
            err.instruction_id = dict_msg["instruction_id"]
        else:
            raise Exception("Wrong 'instruction_id'")

        if isinstance(dict_msg["instruction"], str):
            err.instruction = dict_msg["instruction"]
        else:
            raise Exception("Wrong 'instruction'")

        if isinstance(dict_msg["response_type"], int):
            err.response_type = dict_msg["response_type"]
        else:
            raise Exception("Wrong 'response_type'")

        if isinstance(dict_msg["data"], dict):
            err.data = dict_msg["data"]
        else:
            raise Exception("Wrong 'data'")

        if isinstance(dict_msg["error"], dict):
            err.error = dict_msg["error"]
        else:
            raise Exception("Wrong 'error'")

        if isinstance(dict_msg["checksum"], int):
            err.checksum = dict_msg["checksum"]
        else:
            raise Exception("Wrong 'checksum'")
        return err


class Client(threading.Thread):
    __MAX_IDCNT = 127

    def __init__(self):
        super().__init__()
        self.setDaemon(True)

        self.__socket = None
        self.__heart = None

        self.__IPADDR = "127.0.0.1"
        self.__PORT = 7000
        self.__BUFSIZE = 1024
        self.__DEFAULT_TIMEOUT = 10
        self.__ISHEART = 1
        self.__HEART = 10
        self.__TASK_TIMEOUT = 20

        self.__buffer = ""
        self.__responses = {}
        self.__ack = {}
        self.__source = {}
        self.__error = {}

        self.__idcnt = 0

        self.__isAlive = False

    @property
    def alive(self):
        return self.__isAlive

    @property
    def source(self):
        return self.__source

    def initialize(self):
        if self.__socket is None:
            logger.info("Start to connect socket.")
            connect_times = 0
            while True:
                try:
                    self.__socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    self.__socket.settimeout(self.__DEFAULT_TIMEOUT)
                    self.__socket.connect((self.__IPADDR, self.__PORT))
                    self.__buffer = ""
                    if self.__ISHEART:
                        self.__heart = Heart(self, self.__HEART)
                    self.start()
                    break
                except Exception as err:
                    if "Connection refused" in str(err):
                        connect_times += 1
                        if connect_times > 10:
                            raise Exception("Driver Service Connection refused.")
                        continue
            logger.info("Socket connected.")

    def finalize(self):
        if self.__ISHEART:
            if self.__heart is not None:
                self.__heart.shutdown()
        if self.__socket is not None:
            try:
                self.__socket.shutdown(2)
                self.__socket.close()
            except Exception as err:
                print(err)
            finally:
                self.__socket = None

    def shutdown(self):
        self.finalize()
        self.__isAlive = False
        self.join()

    def run(self):
        self.__isAlive = True
        while self.__isAlive:
            if self.__socket is not None:
                try:
                    msg = self.__socket.recv(self.__BUFSIZE)
                    msg = msg.decode('utf-8')
                    if msg == '':
                        raise Exception('Receive empty msg.')
                    else:
                        self.__buffer = self.__buffer + msg
                        while not self.__buffer == "":
                            if self.__buffer.startswith(BASE_START):
                                first_tail = self.__buffer.find(TERMINATOR)
                                if first_tail == -1:
                                    break
                                else:
                                    msg = self.__buffer[:first_tail]
                                    self.__buffer = self.__buffer[first_tail + len(TERMINATOR):]
                                    if msg.count(BASE_START) == msg.count(BASE_STOP):
                                        try:
                                            dict_msg = json.loads(msg)
                                            if dict_msg["response_type"] == RT_SOURCE:
                                                source = Source.loads(dict_msg)
                                                index = source.instruction + IDENTIFIER + source.instruction_id
                                                self.__source[index] = source
                                            elif dict_msg["response_type"] == RT_ERROR:
                                                error = Err.loads(dict_msg)
                                                index = error.instruction + IDENTIFIER + error.instruction_id
                                                self.__error[index] = error
                                                if index in self.__responses.keys():
                                                    self.__responses[index].is_err = True
                                            elif dict_msg["response_type"] == RT_ACK:
                                                ack = Res.loads(dict_msg)
                                                index = ack.instruction + IDENTIFIER + ack.instruction_id
                                                self.__ack[index] = ack
                                            else:
                                                res = Res.loads(dict_msg)
                                                index = res.instruction + IDENTIFIER + res.instruction_id
                                                if index in self.__error.keys():
                                                    res.is_err = True
                                                self.__responses[index] = res
                                        except Exception as err:
                                            logger.info("Get exception err: " + str(err))
                            else:
                                first_header = self.__buffer.find(BASE_START)
                                if first_header == -1:
                                    self.__buffer = ""
                                else:
                                    self.__buffer = self.__buffer[first_header:]
                except Exception as err:
                    if str(err) == "timed out":
                        pass
                    else:
                        self.finalize()
            else:
                time.sleep(0.1)

    def send_task(self, instruction, param, timeout=None):
        if self.__socket is not None:
            instruction_id = str(instruction) + str(self.__get_idcnt())
            json_string = json.dumps({"timestamp": datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
                                      "instruction_id": instruction_id,
                                      "instruction": instruction,
                                      "instruction_type": IT_TASK,
                                      "parameters": param})
            json_string += TERMINATOR
            self.__socket.send(json_string.encode('utf-8'))
            index = str(instruction) + IDENTIFIER + str(instruction_id)
            start = time.time()
            while self.__isAlive:
                if index in self.__ack.keys():
                    copy.deepcopy(self.__ack[index])
                    self.__ack.pop(index)
                    break
                time.sleep(0.05)
                timeout = timeout if timeout is not None else self.__TASK_TIMEOUT
                if time.time() - start > timeout:
                    raise Exception("Send task failed with error: ACK timeout.")
            return index
        else:
            raise Exception("Client is not initialized.")

    def send_query(self, instruction, param):
        if self.__socket is not None:
            instruction_id = str(instruction) + str(self.__get_idcnt())
            json_string = json.dumps({"timestamp": datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
                                      "instruction_id": instruction_id,
                                      "instruction": instruction,
                                      "instruction_type": IT_QUERY,
                                      "parameters": param})
            json_string += TERMINATOR
            self.__socket.send(json_string.encode('utf-8'))
            return str(instruction) + IDENTIFIER + str(instruction_id)
        else:
            raise Exception("Client is not initialized.")

    def send_error_handle(self, instruction, troubleshooting):
        if self.__socket is not None:
            instruction_id = str(instruction) + str(self.__get_idcnt())
            json_string = json.dumps({"timestamp": datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
                                      "instruction_id": instruction_id,
                                      "instruction": instruction,
                                      "instruction_type": IT_ERROR_HANDLE,
                                      "parameters": {"troubleshooting": troubleshooting}})
            json_string += TERMINATOR
            self.__socket.send(json_string.encode('utf-8'))
            return str(instruction) + IDENTIFIER + str(instruction_id)
        else:
            raise Exception("Client is not initialized.")

    def get_res(self, index):
        if index in self.__responses.keys():
            res = copy.deepcopy(self.__responses[index])
            self.__responses.pop(index)
            return res
        else:
            return None

    def get_error(self, index):
        if index in self.__error.keys():
            error = copy.deepcopy(self.__error[index])
            self.__error.pop(index)
            return error
        else:
            return None

    def __get_idcnt(self):
        self.__idcnt += 1
        self.__idcnt &= self.__MAX_IDCNT
        return self.__idcnt


class Heart(threading.Thread):
    def __init__(self, interface, timeout):
        super().__init__()
        self.setDaemon(True)
        self.__interface = interface
        self.__timeout = timeout
        self.__isRunning = False
        self.start()

    def run(self):
        logger.info("Client starts sending heartbeat.")
        self.__isRunning = True
        start = time.time()
        while self.__isRunning:
            if time.time() - start >= self.__timeout:
                start = time.time()
                try:
                    self.__interface.send_query("heart", {}, "heartbeat")
                except Exception as err:
                    pass
            time.sleep(0.1)
        logger.info("Heartbeat stopped.")

    def shutdown(self):
        logger.info("Client stops sending heartbeat.")
        self.__isRunning = False
        self.join()

