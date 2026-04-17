# -*- coding: utf-8 -*-
from ..utils.defines import *

from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('Cache')


class Cache(object):
    def __init__(self, sql):
        self.__sql = sql

    # region t_cache交互
    # 更新缓存
    def __set_cache(self, cache):
        """
            更新缓存

            :param cache: 字典或字符串
            :return:
        """
        if isinstance(cache, dict):
            frame = ""
            for key in cache.keys():
                frame += "%s='%s'," % (key, cache[key])
            if frame != "" and frame[-1] == ",":
                frame = frame[:-1]
            self.__sql.commit("UPDATE t_cache SET %s;" % frame)
        else:
            error_message = "wrong key type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    def __get_cache(self, key):
        """
            获取缓存

            :param key: 缓存对应字段
            :return:
        """
        if isinstance(key, list):
            cache = self.__sql.fetch_one("SELECT * FROM t_cache")
            if cache is None:
                error_message = "Unable to fetch cache data in t_cache"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

            return {k: v for k, v in cache.items() if k in key}
        elif isinstance(key, str):
            cache = self.__sql.fetch_one("SELECT * FROM t_cache")
            if cache is None:
                error_message = "Unable to fetch cache data in t_cache"
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
            return cache[key]
        else:
            error_message = "wrong key type"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)

    def get_cache_by_num(self):
        cache = self.__sql.fetch_one("SELECT a.AreaId AreaId, c.ProcessType ProcessType, c.ProcessId ProcessId FROM t_cache AS c INNER JOIN t_areas AS a ON c.Area = a.AreaName")
        if cache is None:
            error_message = "Unable to fetch cache data in t_cache"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        if cache['ProcessType'] == 'Pick':
            cache['ProcessType'] = 1
        elif cache['ProcessType'] == 'Place':
            cache['ProcessType'] = 2
        elif cache['ProcessType'] == 'Work':
            cache['ProcessType'] = 3
        elif cache['ProcessType'] == 'Safe':
            cache['ProcessType'] = 4
        else:
            error_message = "Unable ProcessType data in t_cache"
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, error_message)
        return cache

    # 区域及动作
    def set_pose(self, area, pose):
        """
            设置当前区域与动作（t_cache Area字段、Pose字段）

            :param area: 区域名
            :param pose: 动作名
            :return:
        """
        self.__set_cache({"Area": area, "Pose": pose})

    def get_area(self):
        """
            获取当前区域名（t_cache Area字段）

            :return:
        """
        return self.__get_cache("Area")

    def get_pose(self):
        """
            设置当前区域名动作名（t_cache Pose字段）

            :return:
        """
        return self.__get_cache("Pose")

    # 流程类型
    def set_process_type(self, process_type):
        """
            设置流程类型（t_cache ProcessType字段）

            :param process_type: 流程类型
            :return:
        """
        process_type = ProcessType.check(process_type)
        self.__set_cache({"ProcessType": process_type.name})

    def get_process_type(self):
        """
            获取流程类型（t_cache ProcessType字段）

            :return:
        """
        return ProcessType.check(self.__get_cache("ProcessType"))

    # 转板状态
    def set_rotation(self, rotation):
        """
            设置转板方向（t_cache Rotation字段）

            :param rotation: 转板方向
            :return:
        """
        rotation = RotationType.check(rotation)
        self.__set_cache({"Rotation": rotation.name})

    def get_rotation(self):
        """
            获取转板方向（t_cache Rotation字段）

            :return:
        """
        return RotationType.check(self.__get_cache("Rotation"))

    # 可切换状态
    def set_switch(self, switch):
        """
            获取可切换状态

            :param switch:
            :return:
        """
        self.__set_cache({"Switch": switch})

    def get_switch(self):
        """
            设置可切换状态

            :return:
        """
        return int(self.__get_cache("Switch"))

    # 抓手状态
    def set_grip(self, status):
        """
            设置抓手状态

            :param status:
            :return:
        """
        status = GripStatus.check(status)
        self.__set_cache({"Grip": status.name})

    def get_grip(self):
        """
            获取抓手状态

            :return:
        """
        return GripStatus.check(self.__get_cache("Grip"))

    # 流程
    def set_process_id(self, process_id):
        """
            设置流程id

            :param process_id:
            :return:
        """
        self.__set_cache({"ProcessId": process_id})

    def get_process_id(self):
        """
            获取流程id

            :return:
        """
        return int(self.__get_cache("ProcessId"))

    # 抓取偏置
    def set_offset_z(self, offset_z):
        """
            设置抓取偏置

            :param offset_z:
            :return:
        """
        self.__set_cache({"OffsetZ": offset_z})

    def get_offset_z(self):
        """
            获取抓取偏置

            :return:
        """
        return float(self.__get_cache("OffsetZ"))

    # 末端工具
    def set_eoat(self, eoat):
        """
            设置末端工具

            :param eoat:
            :return:
        """
        self.__set_cache({"EOAT": eoat})

    def get_eoat(self):
        """
            获取末端工具

            :return:
        """
        return self.__get_cache("EOAT")

    # 定位状态
    def set_is_locating(self, is_locating):
        """
            设置定位状态

            :param is_locating:
            :return:
        """
        self.__set_cache({"IsLocating": is_locating})

    def get_is_locating(self):
        """
            获取定位状态

            :return:
        """
        return int(self.__get_cache("IsLocating"))

    # 定位点
    def set_location(self, location):
        """
            设置定位点

            :param location:
            :return:
        """
        self.__set_cache({"Location": location})

    def get_location(self):
        """
            获取定位点

            :return:
        """
        return self.__get_cache("Location")

    # 定位偏差
    def set_location_offset(self, location_offset):
        """
            设置定位偏差

            :param location_offset:
            :return:
        """
        self.__set_cache({"LocationOffset": location_offset})

    def get_location_offset(self):
        """
            获取定位偏差

            :return:
        """
        return self.__get_cache("LocationOffset")
    # endregion
