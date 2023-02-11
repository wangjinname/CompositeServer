# -*- coding: utf-8 *-*
import os
import time
from loguru import logger

import resources


FILENAME_FORMAT = '%Y-%m-%d_%H-%M-%S'


class LogSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(LogSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class LoggerManager(object, metaclass=LogSingleton):
    _loggers = {}

    def __init__(self, *args, **kwargs):
        logger.add(
            # 水槽，分流器，可以用来输入路径
            sink=os.path.join(resources.LOG_PATH, time.strftime(FILENAME_FORMAT, time.localtime()) + '.txt'),
            # 日志创建周期
            rotation='00:00',
            # 保存
            retention='1 year',
            # 文件的压缩格式
            compression='zip',
            # 编码格式
            encoding="utf-8",
            # 具有使日志记录调用非阻塞的优点
            enqueue=True
        )

    @staticmethod
    def getLogger(name="default"):
        return logger
