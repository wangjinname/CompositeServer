# -*- coding: utf-8 -*-
import datetime
import time
import json
import threading
from queue import Queue

from .clientmanager import clientmanager

from ..hitbot.hitbot import hitbot
from ..hitbot.defines import *

from ..utils.logger import LoggerManager

logger = LoggerManager().getLogger('hitbot_task')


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
        self.isErr = False

        self.timestamp = ""
        self.instruction_id = ""
        self.instruction = ""
        self.response_type = ""
        self.data = {}
        self.task_status = TKS_COMPLETED
        self.checksum = 0

    def dumps(self):
        return json.dumps({"instruction_id": self.instruction_id, "instruction": self.instruction,
                           "response_type": self.response_type, "data": self.data,
                           "task_status": self.task_status, "checksum": self.checksum, "timestamp": self.timestamp})


class Err(object):
    def __init__(self):
        self.error = {"code": 0, "troubleshooting": TS_NO_PROCESSING, "message": ""}
        self.timestamp = ""
        self.instruction_id = ""
        self.instruction = ""
        self.response_type = RT_ERROR
        self.data = {}
        self.checksum = 0

    def dumps(self):
        return json.dumps({"instruction_id": self.instruction_id, "instruction": self.instruction,
                           "response_type": self.response_type, "data": self.data,
                           "error": self.error, "checksum": self.checksum, "timestamp": self.timestamp})


class ITask(object):
    def __init__(self):
        self.block = False
        self.empty = True

        self.__timestamp = ""
        self.__instruction_id = ""
        self.__instruction = ""
        self.__instruction_type = 0
        self.__param = {}

    @property
    def function(self):
        return self.__instruction

    @property
    def function_type(self):
        return self.__instruction_type

    def loads(self, msg):
        if msg != "":
            dict_msg = json.loads(msg)
            if isinstance(dict_msg["timestamp"], str):
                self.__timestamp = dict_msg["timestamp"]
            else:
                raise Exception("Wrong 'timestamp'")

            if isinstance(dict_msg["instruction_id"], str):
                self.__instruction_id = dict_msg["instruction_id"]
            else:
                raise Exception("Wrong 'instruction_id'")

            if isinstance(dict_msg["instruction"], str):
                self.__instruction = dict_msg["instruction"]
            else:
                raise Exception("Wrong 'instruction'")

            if isinstance(dict_msg["instruction_type"], int):
                self.__instruction_type = dict_msg["instruction_type"]
            else:
                raise Exception("Wrong 'instruction_type'")

            if isinstance(dict_msg["parameters"], dict):
                self.__param = dict_msg["parameters"]
            else:
                raise Exception("Wrong 'parameters'")

            self.empty = False
            if self.__instruction_type == IT_TASK:
                # ACK
                res = Res()
                res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                res.instruction_id = self.__instruction_id
                res.instruction = self.__instruction
                res.response_type = RT_ACK
                res.task_status = TKS_SCHEDULED
                clientmanager.send(res.dumps())
                if self.__instruction.find("heart") == -1 and self.__instruction.find("get") == -1:
                    logger.info("Access %s@%s function ACK." % (self.__instruction, self.__instruction_id))
        else:
            self.empty = True

    def execute(self):
        if not self.empty:
            if self.__instruction.find("heart") == -1 and self.__instruction.find("get") == -1:
                logger.info("The task is going to access %s@%s(%s) function with param: %s"
                            % (self.__instruction, self.__instruction_id, self.__instruction_type, str(self.__param)))
            # EXE
            res = Res()
            res.instruction_id = self.__instruction_id
            res.instruction = self.__instruction
            if self.__instruction == "heart":
                res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                res.response_type = RT_FINISH
                res.task_status = TKS_COMPLETED
            else:
                if hasattr(hitbot, self.__instruction):
                    if self.block and self.__instruction_type == IT_QUERY:
                        err = Err()
                        err.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                        err.instruction_id = self.__instruction_id
                        err.instruction = self.__instruction
                        err.response_type = RT_ERROR
                        err.error["code"] = 1
                        err.error["troubleshooting"] = TS_NO_PROCESSING
                        err.error["message"] = "%s function is not work in 'Query'" % self.__instruction
                        clientmanager.send(err.dumps())
                        logger.error("Access %s@%s function error: %s." % (
                            self.__instruction, self.__instruction_id, err.error["message"]))
                        res.isErr = True
                    else:
                        try:
                            func = getattr(hitbot, self.__instruction)
                            _ret = func(**self.__param)
                            if _ret is not None:
                                if isinstance(_ret, tuple):
                                    for i in range(len(_ret)):
                                        _index = 'result' + str((i + 1))
                                        res.data[_index] = _ret[i]
                                else:
                                    res.data['result1'] = _ret
                            res.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                            res.response_type = RT_FINISH
                            res.task_status = TKS_COMPLETED
                            res.checksum = 0
                        except RobotError as error:
                            err = Err()
                            err.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                            err.instruction_id = self.__instruction_id
                            err.instruction = self.__instruction
                            err.response_type = RT_ERROR
                            err.error["code"] = error.error_code
                            err.error["troubleshooting"] = TS_NO_PROCESSING
                            err.error["message"] = error.error_msg
                            clientmanager.send(err.dumps())
                            logger.error("Access %s@%s function error: %s." % (
                                self.__instruction, self.__instruction_id, err.error["message"]))
                            res.isErr = True
                        except Exception as error:
                            err = Err()
                            err.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                            err.instruction_id = self.__instruction_id
                            err.instruction = self.__instruction
                            err.response_type = RT_ERROR
                            err.error["code"] = 1
                            err.error["troubleshooting"] = TS_NO_PROCESSING
                            err.error["message"] = str(error)
                            clientmanager.send(err.dumps())
                            logger.error("Access %s@%s function error: %s." % (
                                self.__instruction, self.__instruction_id, err.error["message"]))
                            res.isErr = True
                else:
                    err = Err()
                    err.timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                    err.instruction_id = self.__instruction_id
                    err.instruction = self.__instruction
                    err.response_type = RT_ERROR
                    err.error["code"] = 1
                    err.error["troubleshooting"] = TS_NO_PROCESSING
                    err.error["message"] = "%s function is not exist" % self.__instruction
                    clientmanager.send(err.dumps())
                    logger.error("Access %s@%s function error: %s." % (
                        self.__instruction, self.__instruction_id, err.error["message"]))
                    res.isErr = True

                if res.isErr:
                    res.response_type = RT_FINISH
                    res.task_status = TKS_FAILED
                    res.checksum = 0
                clientmanager.send(res.dumps())
                if self.__instruction.find("heart") == -1 and self.__instruction.find("get") == -1:
                    logger.info("Access %s@%s function successfully." % (self.__instruction, self.__instruction_id))


class TaskManager(threading.Thread):
    __running = False

    # 线程池区分
    __block_function = ["initialize", "uninitialize", "connect", "disconnect",
                        "robot_startup", "robot_shutdown",
                        "reset_event", "move_joint", "move_line",
                        "set_coordinate"]

    def __init__(self):
        super().__init__()
        self.setDaemon(True)
        self.__tasks = Queue()

        self.__executor = Executor()
        self.__block_executor = BlockExecutor()

    def run(self):
        logger.info("Taskmanager setup succeed.")
        self.__running = True
        self.__executor.start()
        self.__block_executor.start()

        while self.__running:
            task = self.__tasks.get()
            if task.empty:
                self.__block_executor.clear()
                self.__block_executor.shutdown()

                self.__executor.clear()
                self.__executor.shutdown()

                self.__running = False

                task.execute()
            else:
                if task.function in self.__block_function:
                    task.block = True
                    self.__block_executor.add(task)
                else:
                    self.__executor.add(task)
            time.sleep(0.001)
        logger.info("Taskmanager shutdown succeed.")

    def add_task_message(self, msg):
        task = ITask()
        try:
            task.loads(msg)
            self.__tasks.put(task)
        except Exception as err:
            logger.info("Load task error: " + str(err))

    def shutdown(self):
        self.__tasks.queue.clear()
        self.__tasks.put(ITask())
        self.join()


class Executor(threading.Thread):
    __running = False

    def __init__(self):
        super().__init__()
        self.setDaemon(True)
        self.__tasks_queue = Queue()

    def run(self):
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
        self.__tasks_queue.put(task)

    def clear(self):
        self.__tasks_queue.queue.clear()

    def shutdown(self):
        _instance = ITask()
        self.add(_instance)
        self.join()


class BlockExecutor(threading.Thread):
    __running = False

    def __init__(self):
        super().__init__()
        self.setDaemon(True)
        self.__tasks_queue = Queue()

    def run(self):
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
        self.__tasks_queue.put(task)

    def clear(self):
        self.__tasks_queue.queue.clear()

    def shutdown(self):
        _instance = ITask()
        self.add(_instance)
        self.join()
