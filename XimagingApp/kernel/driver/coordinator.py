# -*- coding: utf-8 -*-
from ..utils.defines import *

from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('Coordinator')


class Coordinator(object):
    def __init__(self, sql):
        self.__sql = sql

    def set_coordinate(self, name, coord_type, description, pos, ori):
        """
            通过名称设置坐标系

            :param name: 坐标系名称
            :param coord_type: 坐标系类型
            :param description: 坐标系描述
            :param pos: 坐标系位置
            :param ori: 坐标系姿态

            :return:
        """
        coord_type = CoordType.check(coord_type)
        set_coordinate_sql_txt = "INSERT INTO t_coordinates (Name, CoordType, Description, Pos, Ori) " \
                                 "VALUES ('%s', '%s', '%s', '%s', '%s')" \
                                 % (str(name), coord_type.name, str(description), str(pos), str(ori))
        self.__sql.commit(set_coordinate_sql_txt)

    def get_coordinate(self, name):
        """
            通过名称获取坐标系

            :param name: 坐标系名称

            :return:
        """
        return self.__sql.fetch_one("SELECT * FROM t_coordinates WHERE Name = '%s'" % str(name))

    def get_all_coordinate(self):
        return self.__sql.fetch_all("SELECT * FROM t_coordinates")
