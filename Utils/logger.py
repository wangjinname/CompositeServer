# -*- coding: utf-8 -*-
import os
import threading
import time
from loguru import logger
import resources


FILENAME_FORMAT = '%Y-%m-%d'


def custom_sink(message):
    sink = Sink()
    if callable(sink.callback):
        sink.callback(message)


class LogSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(LogSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class LoggerManager(object, metaclass=LogSingleton):
    tail = None

    def __init__(self, *args, **kwargs):
        # 属性录入(弃用文件记录)
        # path = os.path.join(resources.LOG_PATH, time.strftime(FILENAME_FORMAT, time.localtime()) + '.txt')
        logger.add(
            custom_sink,
            # 具有使日志记录调用非阻塞的优点
            enqueue=True,
            # 格式
            format='<green>{time}</green> '
                   '| <level>{level: <8}</level> '
                   '| <cyan>{name}</cyan>'
                   ':<cyan>{function}</cyan>'
                   ':<cyan>{line}</cyan> - <level>{message}</level>'
        )
        # # 日志追溯(文本记录相关)(弃用文件记录)
        # self.tail = Tail(path)
        # threading.Thread(target=self.tail.follow, args=(0.1, )).start()

    @staticmethod
    def getLogger(name="default"):
        return logger


class SinkSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(SinkSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class Sink(object, metaclass=SinkSingleton):
    callback = None

    def __init__(self, *args, **kwargs):
        pass

    def register_callback(self, func):
        """
            注册回调函数
        """
        self.callback = func


# class Tail(object):
#     """
#         python-tail can be used to monitor changes to a file.
#     """
#     def __init__(self, tailed_file):
#         self.tailed_file = tailed_file
#         self.callback = None
#         self.content = dict()
#
#         self.try_count = 0
#         try:
#             while True:
#                 if os.path.exists(self.tailed_file):
#                     break
#                 time.sleep(3)
#             self.file_ = open(self.tailed_file, "r")
#             self.size = os.path.getsize(self.tailed_file)
#             # Go to the end of file
#             self.file_.seek(0, 2)
#         except Exception as err:
#             raise err
#
#     @staticmethod
#     def format(line):
#         """
#             格式化解析
#         """
#         timestamp, level, content = line.split(' | ')
#         anchor, message = content.split(' - ')
#         return {"timestamp": timestamp.strip(), "level": level.strip(),
#                 "anchor": anchor.strip(), "message": message.strip()}
#
#     def reload_tailed_file(self):
#         """
#             重载文件
#         """
#         try:
#             self.file_ = open(self.tailed_file, "r")
#             self.size = os.path.getsize(self.tailed_file)
#             # Go to the head of file
#             self.file_.seek(0, 1)
#             return True
#         except Exception as err:
#             raise err
#
#     def follow(self, s=0.1):
#         """
#             文件内容跟踪
#
#             :param s: 频率
#             :return:
#         """
#         while True:
#             if not os.path.exists(self.tailed_file):
#                 print("os.path.exists: ", os.path.exists(self.tailed_file))
#                 time.sleep(3)
#                 continue
#             _size = os.path.getsize(self.tailed_file)
#             if _size < self.size:
#                 while self.try_count < 10:
#                     if not self.reload_tailed_file():
#                         self.try_count += 1
#                     else:
#                         self.try_count = 0
#                         self.size = os.path.getsize(self.tailed_file)
#                         break
#                     time.sleep(0.1)
#
#                 if self.try_count == 10:
#                     raise Exception("Open %s failed after try 10 times" % self.tailed_file)
#             else:
#                 self.size = _size
#
#             curr_position = self.file_.tell()
#             line = self.file_.readline()
#             if not line:
#                 self.file_.seek(curr_position)
#             elif not line.endswith("\n"):
#                 self.file_.seed(curr_position)
#             else:
#                 # 数据推送
#                 for uid in self.content.keys():
#                     self.content[uid].append(self.format(str(line)))
#                 # 数据回调
#                 if self.callback is not None:
#                     self.callback(self.format(str(line)))
#             time.sleep(s)
#
#     def register_callback(self, func):
#         """
#             注册回调函数
#         """
#         self.callback = func
#
#     def register(self, uid):
#         """
#             注册用户
#
#             :param uid: 身份标识
#             :return:
#         """
#         self.content[uid] = list()
#
#     def unregister(self, uid):
#         """
#             注销用户
#
#             :param uid: 身份标识
#             :return:
#         """
#         self.content[uid].pop(uid)
#
#     def seek(self, uid):
#         """
#             检索当前日志
#
#             :param uid: 身份标识
#             :return:
#         """
#         if uid in self.content.keys():
#             if self.content[uid]:
#                 message = self.content[uid][0]
#                 self.content[uid].pop(0)
#                 return message
#             else:
#                 return None
#         else:
#             return None
