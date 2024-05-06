# -*- coding: utf-8 -*-
from loguru import logger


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

