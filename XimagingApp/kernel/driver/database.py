# -*- coding: utf-8 -*-
import copy
import math
import ast

from ..utils.defines import *
from ..utils.tools import robot2normal, normal2robot

from Utils.unit import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('database')


class Database(object):
    def __init__(self, driver):
        self.__driver = driver

    ####################################################################################################################
    # region 数据交互接口
    def GetAreaNameById(self, area_id):
        """
            获取区域数据 by AreaId

            :param area_id：区域ID
            :return 区域数据列
        """
        area_name = self.__driver.sql.fetch_one("SELECT AreaName FROM t_areas WHERE AreaId='%s';" % area_id)
        return area_name["AreaName"]

    def FindAreas(self, name=None, description=None, rotation=None):
        """
            获取区域数据

            :param name：区域名 可以为空
            :param description：区域描述名 可以为空
            :param rotation：区域方向 可以为空
            :return 区域数据列
        """
        # 格式化name参数
        if name is not None:
            name = str(name).strip()
            name = "Name LIKE '%{name}%'".format(name=name)
        else:
            name = ""
        # 格式化description参数
        if description is not None:
            description = "Description LIKE '%{description}%'".format(description=str(description))
        else:
            description = ""
        # 格式化rotation参数
        if rotation is not None:
            rotation = RotationType.check(str(rotation).strip())
            rotation = "Rotation='{rotation}'".format(rotation=rotation.name)
        else:
            rotation = ""
        case = ""
        case += name
        case = (case + " AND " + description) if name != "" and description != "" else (case + description)
        case = (case + " AND " + rotation) if (name != "" or description != "") \
                                              and rotation != "" else (case + rotation)
        if case != "":
            case = " WHERE " + case
        return self.__driver.sql.fetch_all("SELECT * FROM t_areas{case};".format(case=case))

    # 2023.02.15 nyz add
    def GetEOATs(self):
        """
            获取当前可用的末端工具名称列

            :return 末端工具名称列
        """
        return self.__driver.sql.fetch_all("SELECT EOAT FROM t_areas GROUP BY EOAT")

    def get_all_tag_area(self):
        """
            获取当前所有的 AreaType = 'apriltag' 区域信息

            :return 当前所有的 AreaType = 'apriltag' 区域信息
        """
        return self.__driver.sql.fetch_all("SELECT AreaId, AreaName, AreaType, Description FROM t_areas "
                                           "WHERE AreaType != 'fixed' "
                                           "and AreaType != 'dynamically' "
                                           "and AreaType != 'dyrotation'")

    # 2023.02.25 nyz add
    def GetRealNameList(self):
        """
            获取当前RealName列表

            :return RealName列表
        """
        return self.__driver.sql.fetch_all("SELECT RealName FROM t_areas GROUP BY RealName")

    # 2023.02.15 nyz add
    def UpdateArea(self, editAreaEOAT, areaForward, areaNameList, areaOffsetZ):
        """
            更新区域信息

            :param editAreaEOAT:末端工具
            :param areaForward:区域方向
            :param areaNameList:区域名称列
            :param areaOffsetZ:区域纵向便宜量
        """
        if isinstance(areaNameList, str):
            areaNameList = ast.literal_eval(areaNameList)
        # check
        areaForward = RotationType.check(areaForward.strip())
        if (areaForward == RotationType.Forward0
                or areaForward == RotationType.Forward90
                or areaForward == RotationType.Forward180
                or areaForward == RotationType.Forward270
                or areaForward == RotationType.Adapting):

            for areaName in areaNameList:
                sqltxt = "UPDATE t_areas SET Alias = '%s', Description = '%s', Rotation = '%s', EOAT = '%s', \
                    OffsetZ = %f WHERE Name = '%s' AND RealName = '%s' AND AreaName = '%s' " % \
                         (areaName['Alias'].strip(), areaName['Description'].strip(),
                          areaForward.name, editAreaEOAT, areaOffsetZ,
                          areaName['Name'].strip(), areaName['RealName'].strip(), areaName['AreaName'].strip())
                self.__driver.sql.commit(sqltxt)

            return True
        else:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Unsupported forward type")

    # 2023.02.15 nyz add
    def DeleteArea(self, deleName):
        """
            删除区域

            :param deleName:区域名称
        """
        deleName = deleName.strip()
        sqlTxtList = list()
        sqlTxtList.append("DELETE FROM t_areas WHERE AreaName='" + deleName + "'")
        sqlTxtList.append("DELETE FROM t_process WHERE Area='" + deleName + "'")
        sqlTxtList.append("DELETE FROM t_waypoints WHERE Area='" + deleName + "'")
        sqlTxtList.append("DELETE FROM t_link_process WHERE Link IN \
            (SELECT Link FROM t_links WHERE AreaFrom='%s' OR AreaTo='%s')" % (deleName, deleName))
        sqlTxtList.append("DELETE FROM t_links WHERE AreaFrom='" + deleName + "' OR AreaTo='" + deleName + "'")
        self.__driver.sql.commit_many(sqlTxtList)
        return True

    # 2023.02.22 nyz add
    def GetAreasProcess(self, areaName, processType):
        """
            流程检索

            :param areaName:区域名称
            :param processType:流程类型
            :return 流程信息
        """
        return self.__driver.sql.fetch_all("SELECT * FROM t_process WHERE Area='%s' AND ProcessType='%s';"
                                           % (areaName.strip(), processType.strip()))

    # 2023.03.07 nyz add
    def GetLinksProcess(self, link):
        """
            捷径流程检索

            :param link:捷径名称
            :return 流程信息
        """
        data = {}
        process = self.__driver.sql.fetch_all("SELECT Link, Area, ProcessId, Pose, MotionType, VelRate, AccRate, "
                                              "Switch, Action, Grasp, NextProcessId, IsOffset, ar.Description des "
                                              "FROM t_link_process AS lp LEFT JOIN t_areas AS ar "
                                              "On lp.Area = ar.AreaName WHERE Link='%s' "
                                              "ORDER BY ProcessId;" % (link.strip()))

        lenth = len(process)
        fromName = process[0]["Area"]
        toName = process[lenth - 1]["Area"]
        data["Process"] = process
        data["FromPose"] = self.__driver.sql.fetch_all("SELECT Pose FROM t_process WHERE Area = '%s' GROUP BY Pose"
                                                       % (fromName))
        data["ToPose"] = self.__driver.sql.fetch_all("SELECT Pose FROM t_process WHERE Area = '%s' GROUP BY Pose"
                                                     % (toName))
        return data

    # 2023.03.07 nyz add
    def DatabaseGetAllLinkPose(self):
        """
            捷径Pose全检索

            :return 全捷径Pose
        """
        return self.__driver.sql.fetch_all("SELECT Pose FROM t_link_process WHERE Area='LINK' GROUP BY Pose;")

    # 2023.02.22 nyz add
    def GetWaypoints(self, areaName, Pose):
        """
            路点检索

            :param areaName:区域名称
            :param Pose:Pose
            :return 路点信息
        """
        # 返回的路点信息格式
        value = {'joint': None, 'pose': None, 'location': None}
        # 获取数据库中的路点信息
        waypoint = self.__driver.sql.fetch_one("SELECT * FROM t_waypoints WHERE Area='%s' AND Pose='%s';"
                                               % (areaName, Pose))
        if waypoint is not None:
            joints = ast.literal_eval(waypoint['Joints'])
            pos = ast.literal_eval(waypoint['Pos'])
            ori = ast.literal_eval(waypoint['Ori'])
            value = robot2normal({"joint": joints, "pos": pos, "ori": ori}, self.__driver.robot_config["axis_type"])
            value["location"] = waypoint['Location']
            return value
        else:
            return value

    # 2023.02.23 nyz add
    def GetCacheAreaPose(self):
        """
            路点检索

            :return t_cache表中记录的area和pose信息
        """
        data = self.__driver.sql.fetch_one("SELECT Area, Pose FROM t_cache")
        data["PoseList"] = \
            self.__driver.sql.fetch_all("SELECT Pose FROM t_process WHERE Area='%s' GROUP BY Pose " % (data["Area"]))
        return data

    # 2023.02.23 nyz add
    def GetCurrentWaypoint(self):
        """
            获取当前位置

            :return 当前路点信息
        """
        position = self.__driver.get_current_position()
        value = robot2normal(position, self.__driver.robot_config["axis_type"])
        value["location"] = position['location']
        return value

    # 2023.02.25 nyz add
    def StackContinuation(self):
        """
            暂存架连番

            :return 操作结果
        """
        all_zcj = self.__driver.sql.fetch_all("SELECT * FROM t_areas WHERE Name LIKE '%HX_Stack%' ORDER BY AreaName")
        index = 1
        sqlTxtList = []
        for zcj in all_zcj:
            zcj['Alias'] = "HX_Stack_" + str(index)
            sqlTxtList.append("UPDATE t_areas SET Alias = '" + zcj['Alias'] + "' WHERE AreaName = '" +
                              zcj['AreaName'] + "'")
            index = index + 1
        self.__driver.sql.commit_many(sqlTxtList)
        return True

    # 2023.02.27 nyz add
    def GetLogData(self, startDate, endDate, level):
        """
            获取log信息

            :param startDate:   检索开始时间
            :param endDate: 检索结束时间
            :param level:   日志等级（DEBUG/INFO/WARNING/ERROR/CRITICAL）
            :return log信息
        """
        sqlTxt = "SELECT * FROM t_logs WHERE 1=1"
        if startDate != "" and startDate is not None:
            sqlTxt += " AND Timestamp >= '%s'" % startDate
        if endDate != "" and endDate is not None:
            sqlTxt += " AND Timestamp <= '%s'" % endDate
        if level != "" and level is not None:
            sqlTxt += " AND level = '%s'" % level
        sqlTxt += " ORDER BY Timestamp desc"
        return self.__driver.sql.fetch_all(sqlTxt)

    # 2023.03.01 nyz add
    def updateProcess(self, areaName, processType, processList):
        """
            更新流程

            :param areaName:   区域名称
            :param processType: 流程类型
            :param processList:   流程数据List
            :return 执行结果
        """
        if isinstance(processList, str):
            processList = ast.literal_eval(processList)

        sqlTextList = []
        sqlText = "DELETE FROM t_process WHERE Area = '%s' AND ProcessType = '%s' " % (areaName, processType)
        sqlTextList.append(sqlText)
        for process in processList:
            if process['NextProcessId'] == len(processList):
                process['NextProcessId'] = 0
            sqlText = "INSERT INTO t_process (ProcessType, Area, ProcessId, Pose, MotionType, VelRate, " \
                      "AccRate, Switch, Action, Grasp, NextProcessId, IsOffset) VALUES ('%s', '%s', %d, '%s', '%s', " \
                      "%f, %f, %d, '%s', %d, %d, %d)" % (processType, areaName, process['ProcessId'], process['Pose'],
                                                         process['MotionType'], process['VelRate'], process['AccRate'],
                                                         process['Switch'],
                                                         (process['ActionType'] + ','
                                                          + process['ActionPara'] + ','
                                                          + str(process['ActionVal'])),
                                                         process['Grasp'], process['NextProcessId'],
                                                         process['IsOffset'])
            sqlTextList.append(sqlText)

        self.__driver.sql.commit_many(sqlTextList)
        return True

    # 2023.03.11 nyz add
    def UpdateLinkProcess(self, link, processList):
        """
            更新捷径流程

            :param link:   捷径名称
            :param processList: 捷径流程
            :return 执行结果
        """
        if isinstance(processList, str):
            processList = ast.literal_eval(processList)

        sqlTextList = []
        sqlText = "DELETE FROM t_link_process WHERE Link = '%s' " % (link)
        sqlTextList.append(sqlText)
        for process in processList:
            if process['Pose'] == "Base" and (process['ProcessId'] != 0 and process['ProcessId'] != "0"):
                process['NextProcessId'] = 0
            if process['ActionType'] == "无":
                sqlText = "INSERT INTO t_link_process (Link, Area, ProcessId, Pose, MotionType, VelRate, AccRate, " \
                      "Switch, Grasp, NextProcessId, IsOffset) VALUES ('%s', '%s', %d, '%s', '%s', " \
                      "%f, %f, %d, %d, %d, %d)" % (link, process['Area'], process['ProcessId'], process['Pose'],
                                                   process['MotionType'], process['VelRate'], process['AccRate'],
                                                   process['Switch'], process['Grasp'], process['NextProcessId'],
                                                   process['IsOffset'])
            else:
                sqlText = "INSERT INTO t_link_process (Link, Area, ProcessId, Pose, MotionType, VelRate, AccRate, " \
                      "Switch, Action, Grasp, NextProcessId, IsOffset) VALUES ('%s', '%s', %d, '%s', '%s', " \
                      "%f, %f, %d, '%s', %d, %d, %d)" % (link, process['Area'], process['ProcessId'], process['Pose'],
                                                         process['MotionType'], process['VelRate'], process['AccRate'],
                                                         process['Switch'], (process['ActionType'] + ',' + process[
                                                             'ActionPara'] + ',' + str(process['ActionVal'])),
                                                         process['Grasp'], process['NextProcessId'],
                                                         process['IsOffset'])
            sqlTextList.append(sqlText)
            if process['ProcessId'] == 0:
                sqlText = "UPDATE t_links SET PoseFrom = '%s' WHERE Link = '%s' " % (process['Pose'], link)
                sqlTextList.append(sqlText)
            if len(processList) - 1 == process['ProcessId']:
                sqlText = "UPDATE t_links SET PoseTo = '%s' WHERE Link = '%s' " % (process['Pose'], link)
                sqlTextList.append(sqlText)

        self.__driver.sql.commit_many(sqlTextList)
        return True

    def update_group_link_process(self, link, processList):
        """
            更新捷径流程

            :param link:   捷径名称
            :param processList: 捷径流程
            :return 执行结果
        """
        if isinstance(processList, str):
            processList = ast.literal_eval(processList)

        areas = self.__driver.sql.fetch_one("SELECT AreaFrom, AreaTo FROM t_links WHERE Link = '" + link.strip() + "'")
        if areas is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "link名称不正确")

        real1 = self.__driver.sql.fetch_one("SELECT RealName From t_areas WHERE AreaName = '" + areas["AreaFrom"] + "'")
        real2 = self.__driver.sql.fetch_one("SELECT RealName From t_areas WHERE AreaName = '" + areas["AreaTo"] + "'")
        from_area_list = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas "
                                                     "WHERE RealName = '" + real1["RealName"] + "'")
        to_area_list = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas "
                                                   "WHERE RealName = '" + real2["RealName"] + "'")
        if from_area_list is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "相关区域组名称有误")
        if to_area_list is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "相关区域组名称有误")

        sql_txt_list = []
        for from_idx in range(len(from_area_list)):
            for to_idx in range(len(to_area_list)):
                # 检索是否有捷径
                link_data = self.__driver.sql.fetch_one("SELECT Link, AreaFrom, AreaTo FROM t_links "
                                                        "WHERE (AreaFrom = '" + from_area_list[from_idx]["AreaName"]
                                                        + "' AND AreaTo = '" + to_area_list[to_idx]["AreaName"]
                                                        + "') OR (AreaFrom = '" + to_area_list[to_idx]["AreaName"]
                                                        + "' AND AreaTo = '" + from_area_list[from_idx]["AreaName"]
                                                        + "')")
                if link_data is None:
                    continue
                else:
                    area_from = link_data["AreaFrom"]
                    area_to = link_data["AreaTo"]
                    sql_text = "DELETE FROM t_link_process WHERE Link = '%s' " % (link_data["Link"])
                    sql_txt_list.append(sql_text)
                    for process in processList:
                        if process['Pose'] == "Base" and (process['ProcessId'] != 0 and process['ProcessId'] != "0"):
                            process['NextProcessId'] = 0
                        area = ""
                        if process['Area'] != 'LINK':
                            if process['ProcessId'] == 0 or process['ProcessId'] == "0":
                                area = area_from
                            else:
                                area = area_to
                        else:
                            area = 'LINK'
                        if process['ActionType'] == "无":
                            sql_text = "INSERT INTO t_link_process " \
                                       "(Link, Area, ProcessId, Pose, MotionType, VelRate, AccRate, " \
                                       "Switch, Grasp, NextProcessId, IsOffset) " \
                                       "VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, %d, %d, %d)" \
                                       % (link_data["Link"], area, process['ProcessId'],
                                          process['Pose'], process['MotionType'],
                                          process['VelRate'], process['AccRate'],
                                          process['Switch'], process['Grasp'],
                                          process['NextProcessId'], process['IsOffset'])
                        else:
                            sql_text = "INSERT INTO t_link_process " \
                                       "(Link, Area, ProcessId, Pose, MotionType, VelRate, AccRate, " \
                                       "Switch, Action, Grasp, NextProcessId, IsOffset) " \
                                       "VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, '%s', %d, %d, %d)" \
                                       % (link_data["Link"], area, process['ProcessId'], process['Pose'],
                                          process['MotionType'], process['VelRate'], process['AccRate'],
                                          process['Switch'], (process['ActionType'] + ','
                                                              + process['ActionPara'] + ','
                                                              + str(process['ActionVal'])),
                                          process['Grasp'], process['NextProcessId'],
                                          process['IsOffset'])
                        sql_txt_list.append(sql_text)
                        if process['ProcessId'] == 0:
                            sql_text = "UPDATE t_links SET PoseFrom = '%s' " \
                                       "WHERE Link = '%s' " % (process['Pose'], link_data["Link"])
                            sql_txt_list.append(sql_text)
                        if len(processList) - 1 == process['ProcessId']:
                            sql_text = "UPDATE t_links SET PoseTo = '%s' " \
                                       "WHERE Link = '%s' " % (process['Pose'], link_data["Link"])
                            sql_txt_list.append(sql_text)

        self.__driver.sql.commit_many(sql_txt_list)
        return True

    # 2023.11.1 nyz add
    def GetConsumableData(self):
        """
            检索捷径数据

            :return 耗材检索结果
        """
        sqlTxt = "SELECT C.id, C.consumable_type, C.name, C.wells, " \
                 "C.offset_inside_z, C.offset_uncover_z, C.offset_lid_bottom, C.offset_bottom,  " \
                 "C.offset_covered, C.cover_squeexe, C.squeeze, C.unsqueeze FROM t_consumable AS C "
        return self.__driver.sql.fetch_all(sqlTxt)

    def SaveConsumable(self, id, consumable_type, name, wells, offset_inside_z,
                       offset_uncover_z, offset_lid_bottom, offset_bottom,
                       offset_covered, cover_squeexe, squeeze, unsqueeze):
        """
            保存耗材
        """
        # check耗材ID
        checkSqlTxt = "SELECT name FROM t_consumable WHERE id = " + str(id)
        check = self.__driver.sql.fetch_all(checkSqlTxt)
        if check is not None:
            raise ExecuteError(XIMAGING_ERROR_DB_NAME_EXIST, "consumable id already exists")
        else:
            # save
            saveSqlTxt = "INSERT INTO t_consumable " \
                         "(id, consumable_type, name, wells, offset_inside_z, offset_uncover_z, offset_lid_bottom, " \
                         "offset_bottom, offset_covered, cover_squeexe, squeeze, unsqueeze) " \
                         "VALUES (%d, '%s', '%s', '%s', %f, %f, %f, %f, %f, '%s', '%s', '%s')" \
                         % (int(id), str(consumable_type), name, str(wells),
                            float(offset_inside_z), float(offset_uncover_z), float(offset_lid_bottom),
                            float(offset_bottom), float(offset_covered), cover_squeexe, squeeze, unsqueeze)
            logger.info("SaveConsumable : {0}".format(saveSqlTxt))
            self.__driver.sql.commit(saveSqlTxt)
            return True

    def UpdateConsumable(self, id, consumable_type, name, wells, offset_inside_z,
                        offset_uncover_z, offset_lid_bottom, offset_bottom,
                        offset_covered, cover_squeexe, squeeze, unsqueeze):
        """
            更新耗材
        """
        updateSqlTxt = "UPDATE t_consumable SET " \
                       "consumable_type = '{1}', name = '{2}', wells = '{3}', " \
                       "offset_inside_z = {4}, offset_uncover_z = {5}, " \
                       "offset_lid_bottom = {6}, offset_bottom = {7}, " \
                       "offset_covered = {8}, cover_squeexe = '{9}', squeeze = '{10}', " \
                       "unsqueeze = '{11}' WHERE id = {0}".format(id, consumable_type, name, wells,
                                                                  offset_inside_z, offset_uncover_z,
                                                                  offset_lid_bottom, offset_bottom,
                                                                  offset_covered, cover_squeexe, squeeze, unsqueeze)
        logger.info("UpdateConsumable : {0}".format(updateSqlTxt))
        self.__driver.sql.commit(updateSqlTxt)
        return True

    def DeleteConsumable(self, id):
        deleteSqlTxt = "DELETE FROM t_consumable WHERE id = {0}".format(id)
        self.__driver.sql.commit(deleteSqlTxt)
        return True

    # 2023.04.07 nyz add
    def CheckProcess(self, area):
        """
            流程相关数据check

            :param area:区域
            :return 检索结果列表
        """
        areaNameList = []
        checkReport = []
        if area == "":
            areaNameList = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas")
        else:
            areaNameList.append(ast.literal_eval(area))

        for area in areaNameList:
            checkProcessSafe = []
            # Pick check
            pList = self.__driver.sql.fetch_all("SELECT * FROM t_process WHERE Area = '" + area['AreaName'] +
                                                "' AND ProcessType = 'Pick' ORDER BY 'ProcessId'")
            returnFlg = False
            for p in pList:
                if p['Pose'] == 'On' or p['Pose'] == 'OnPick':
                    returnFlg = True
                # IsOffset check`
                if (p['Pose'] == 'Out' or p['Pose'] == 'Prepare' or p['Pose'] == 'On' or
                    p['Pose'] == 'OnPick' or p['Pose'] == 'OnPlace') and (p['IsOffset'] != 1):
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_ISOFFSET_ERROR})
                # Switch check
                if p['Pose'] == 'Base' and returnFlg == True:
                    if p['Switch'] != 1:
                        checkReport.append(
                            {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                             'Warn': WARN_SWITCH_ERROR})
                else:
                    if p['Switch'] != 0:
                        checkReport.append(
                            {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                             'Warn': WARN_SWITCH_ERROR})
                # Grasp check
                if not returnFlg and p['Grasp'] != 0:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_GRASP_ERROR})
                elif returnFlg and p['Grasp'] != 1:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_GRASP_ERROR})

                if returnFlg:
                    checkProcessSafe.append(p)

            # Place check
            pList = self.__driver.sql.fetch_all("SELECT * FROM t_process WHERE Area = '" + area['AreaName'] +
                                                "' AND ProcessType = 'Place' ORDER BY 'ProcessId'")
            returnFlg = False
            for p in pList:
                if p['Pose'] == 'On' or p['Pose'] == 'OnPlace':
                    returnFlg = True
                # IsOffset check
                if (p['Pose'] == 'Out' or p['Pose'] == 'Prepare' or p['Pose'] == 'On' or
                    p['Pose'] == 'OnPick' or p['Pose'] == 'OnPlace') and (p['IsOffset'] != 1):
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_ISOFFSET_ERROR})
                # Switch check
                if p['Pose'] == 'Base' and returnFlg == True:
                    if p['Switch'] != 1:
                        checkReport.append(
                            {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                             'Warn': WARN_SWITCH_ERROR})
                else:
                    if p['Switch'] != 0:
                        checkReport.append(
                            {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                             'Warn': WARN_SWITCH_ERROR})
                # Grasp check
                if not returnFlg and p['Grasp'] != 1:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_GRASP_ERROR})
                elif returnFlg and p['Grasp'] != 0:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_GRASP_ERROR})

            # Work check
            pList = self.__driver.sql.fetch_all("SELECT * FROM t_process WHERE Area = '" + area['AreaName'] +
                                                "' AND ProcessType = 'Work' ORDER BY 'ProcessId'")

            if (('ROTATION' in area['AreaName']) or ('Scan' in area['AreaName'])) and len(pList) < 2:
                checkReport.append(
                    {'Area': area['Description'], 'type': 'Work', 'id': 0, 'Warn': WARN_WORK_ERROR})

            for p in pList:
                if (('ROTATION' in area['AreaName']) or ('Scan' in area['AreaName'])) and p['Grasp'] != 1:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_GRASP_ERROR})

                if len(pList) > 1:
                    if p['ProcessId'] > 0 and p['Pose'] == 'Base' and p['Switch'] != 1:
                        checkReport.append(
                            {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                             'Warn': WARN_SWITCH_ERROR})
                    if p['ProcessId'] == 0 and p['Switch'] == 1:
                        checkReport.append(
                            {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                             'Warn': WARN_SWITCH_ERROR})
                    if p['Pose'] != 'Base' and p['Switch'] != 0:
                        checkReport.append(
                            {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                             'Warn': WARN_SWITCH_ERROR})
                else:
                    if p['Switch'] != 1:
                        checkReport.append(
                            {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                             'Warn': WARN_SWITCH_ERROR})

            # Safe check
            pList = self.__driver.sql.fetch_all("SELECT * FROM t_process WHERE Area = '" + area['AreaName'] +
                                                "' AND ProcessType = 'Safe' ORDER BY 'ProcessId'")
            index = 0
            for p in pList:
                if index >= len(checkProcessSafe):
                    checkReport.append(
                        {'Area': area['Description'], 'type': 'Safe', 'id': 0, 'Warn': WARN_SAFE_ERROR})
                    break

                if p['Pose'] != checkProcessSafe[index]['Pose']:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_POSS_ERROR})
                if p['MotionType'] != checkProcessSafe[index]['MotionType']:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_MOTION_ERROR})
                if p['VelRate'] > 10 or p['AccRate'] > 10:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_OVERSPEED})
                if p['Grasp'] != 0:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_GRASP_ERROR})
                if p['IsOffset'] != 0:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_ISOFFSET_ERROR})
                if p['ProcessId'] != index:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_PROCESSID_ERROR})
                if p['NextProcessId'] != (index + 1) and p['Pose'] != 'Base' and p['NextProcessId'] != 0:
                    checkReport.append(
                        {'Area': area['Description'], 'type': p['ProcessType'], 'id': str(p['ProcessId']),
                         'Warn': WARN_NEXTPROCESSID_ERROR})
                index += 1

            if index < len(checkProcessSafe):
                checkReport.append({'Area': area['Description'], 'type': 'Safe', 'id': 0, 'Warn': WARN_SAFE_ERROR})

            # Waypoint check
            wPrepare = self.__driver.sql.fetch_one(
                "SELECT * FROM t_waypoints WHERE Area = '" + area['AreaName'] + "' AND Pose = 'Prepare'")
            wOut = self.__driver.sql.fetch_one(
                "SELECT * FROM t_waypoints WHERE Area = '" + area['AreaName'] + "' AND Pose = 'Out'")
            if wPrepare is not None and wOut is not None:
                if abs(ast.literal_eval(wPrepare['Pos'])[2] - ast.literal_eval(wOut['Pos'])[2]) > 0.001:
                    checkReport.append(
                        {'Area': area['Description'], 'type': 'Waypoint', 'id': 0, 'Warn': WARN_OUTPREPARE_DIFF})

        return checkReport

    # 2023.03.06 nyz add
    def FindLinksData(self, areaName1, areaName2):
        """
            检索捷径数据

            :param areaName1:区域名称1
            :param areaName2:区域名称2
            :return link检索结果
        """
        sqlTxt = "SELECT L.Link, L.AreaFrom, A.Description DesFrom, " \
                 "L.PoseFrom, L.AreaTo, AA.Description DesTo, L.PoseTo " \
                 "FROM t_links AS L " \
                 "JOIN t_areas AS A ON L.AreaFrom = A.AreaName " \
                 "JOIN t_areas AS AA ON L.AreaTo = AA.AreaName "

        if areaName1.strip() == "" and areaName2.strip() == "":
            # 区域全空
            pass
        elif areaName1.strip() == "" or areaName2.strip() == "":
            # 区域有一个非空
            area = areaName1.strip() + areaName2.strip()
            sqlTxt += " WHERE AreaFrom = '%s' OR AreaTo = '%s'" % (area, area)
        else:
            # 区域全非空
            sqlTxt += " WHERE (AreaFrom = '%s' AND AreaTo = '%s') OR " \
                      "(AreaFrom = '%s' AND AreaTo = '%s')" % (areaName1.strip(), areaName2.strip(),
                                                               areaName2.strip(), areaName1.strip())
        return self.__driver.sql.fetch_all(sqlTxt)

    # 2023.03.08 nyz add
    def GetAreaPose(self, area_name):
        return self.__driver.sql.fetch_all("SELECT Pose FROM t_process WHERE Area = '" +
                                           area_name.strip() + "' GROUP BY Pose")

    # 2024.06.04 nyz add
    def get_pose_by_realname(self, real_name):
        return self.__driver.sql.fetch_all("SELECT Pose FROM t_process "
                                           "WHERE Area = (SELECT AreaName From t_areas WHERE RealName = '"
                                           + real_name.strip() + "' LIMIT 1) GROUP BY Pose")

    # 2023.03.10 nyz add
    def DeleteLink(self, linkName):
        """
            删除捷径

            :param linkName:   捷径名称
            :return 执行结果
        """
        sqlTxtList = []
        sqlText = "DELETE FROM t_links WHERE Link = '" + linkName.strip() + "'; "
        sqlTxtList.append(sqlText)
        sqlText = "DELETE FROM t_link_process WHERE Link = '" + linkName.strip() + "'; "
        sqlTxtList.append(sqlText)
        self.__driver.sql.commit_many(sqlTxtList)
        return True

    # 2023.03.08 nyz add
    def SaveNewLink(self, linkName, areaFrom, areaTo, poseFrom, poseTo):
        """
            新建捷径

            :param linkName:   捷径名称
            :param areaFrom:   捷径起始区域名称
            :param areaTo:   捷径目标区域名称
            :param poseFrom:   捷径起始pose
            :param poseTo:   捷径目标pose
            :return 执行结果
        """
        # check
        links = self.__driver.sql.fetch_all("SELECT * FROM t_links WHERE Link = '" + linkName + "'; ")
        if links is not None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "捷径名称已存在，请更换后再尝试。")
        area_from = self.__driver.sql.fetch_all("SELECT * FROM t_areas WHERE AreaName = '{0}'".format(areaFrom))
        area_to = self.__driver.sql.fetch_all("SELECT * FROM t_areas WHERE AreaName = '{0}'".format(areaTo))
        if area_from is None or area_to is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "选择的起始或目标区域不存在")
        # if not (area_from[0]["AreaType"] == "fixed" and area_to[0]["AreaType"] == "fixed"):
        #     raise ExecuteError(XIMAGING_ERROR_EXECUTE, "捷径的起始和目标区域类型只能是 fixed ")

        offset_from = self.__driver.sql.fetch_all(("SELECT IsOffset FROM t_process WHERE Area = '%s' AND "
                                                   "Pose = '%s' ORDER BY ProcessId desc") % (areaFrom, poseFrom))
        offset_to = self.__driver.sql.fetch_all(("SELECT IsOffset FROM t_process WHERE Area = '%s' AND "
                                                 "Pose = '%s' ORDER BY ProcessId") % (areaTo, poseTo))
        if offset_from is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "选择的起始位姿不存在")
        if offset_to is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "选择的结束位姿不存在")

        # save
        sqlTxtList = []
        sqlText = "INSERT INTO t_links (Link, AreaFrom, PoseFrom, AreaTo, PoseTo) VALUES ('%s', '%s', '%s', '%s', " \
                  "'%s')" % (linkName, areaFrom, poseFrom, areaTo, poseTo)
        sqlTxtList.append(sqlText)
        sqlText = "INSERT INTO t_link_process (Link, Area, ProcessId, Pose, MotionType, VelRate, AccRate, Switch, " \
                  "Grasp, NextProcessId, IsOffset) VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, %d, " \
                  "%d, %d)" % (linkName, areaFrom, 0, poseFrom, self.check_movel(), 90, 90, 0, 0, 1, offset_from[0]["IsOffset"])
        sqlTxtList.append(sqlText)
        sqlText = "INSERT INTO t_link_process (Link, Area, ProcessId, Pose, MotionType, VelRate, AccRate, " \
                  "Switch, Grasp, NextProcessId, IsOffset) VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, %d, " \
                  "%d, %d)" % (linkName, areaTo, 1, poseTo, self.check_movel(), 90, 90, 0, 0, 2, offset_to[0]["IsOffset"])
        sqlTxtList.append(sqlText)
        self.__driver.sql.commit_many(sqlTxtList)
        return True

    def save_inside_link(self, real_name, pose):
        area_list = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas WHERE RealName = '"
                                                + real_name.strip() + "'")
        if area_list is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "区域组名称不存在")
        sql_txt_list = []
        for from_idx in range(len(area_list) - 1):
            for to_idx in range(from_idx + 1, len(area_list)):
                link_name = "LINK_" + area_list[from_idx]["AreaName"] + "_TO_" + area_list[to_idx]["AreaName"]
                sql_text = "DELETE FROM t_links WHERE Link = '" + link_name + "'"
                sql_txt_list.append(sql_text)
                sql_text = "DELETE FROM t_link_process WHERE Link = '" + link_name + "'"
                sql_txt_list.append(sql_text)
                sql_text = "INSERT INTO t_links (Link, AreaFrom, PoseFrom, AreaTo, PoseTo) " \
                           "VALUES ('%s', '%s', '%s', '%s', " \
                           "'%s')" % (link_name, area_list[from_idx]["AreaName"],
                                      pose, area_list[to_idx]["AreaName"], pose)
                sql_txt_list.append(sql_text)
                sql_text = "INSERT INTO t_link_process (Link, Area, ProcessId, Pose, MotionType, " \
                           "VelRate, AccRate, Switch, Grasp, NextProcessId, IsOffset) " \
                           "VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, %d, " \
                           "%d, %d)" % (link_name, area_list[from_idx]["AreaName"], 0,
                                        pose, self.check_movel(), 90, 90, 0, 0, 1, 0)
                sql_txt_list.append(sql_text)
                sql_text = "INSERT INTO t_link_process (Link, Area, ProcessId, Pose, MotionType, " \
                           "VelRate, AccRate, Switch, Grasp, NextProcessId, IsOffset) " \
                           "VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, %d, " \
                           "%d, %d)" % (link_name, area_list[to_idx]["AreaName"], 1,
                                        pose, self.check_movel(), 90, 90, 0, 0, 2, 0)
                sql_txt_list.append(sql_text)
        self.__driver.sql.commit_many(sql_txt_list)
        return True

    def save_group_link(self, from_real_name, from_pose, to_real_name, to_pose):
        from_area_list = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas "
                                                     "WHERE RealName = '" + from_real_name.strip() + "'")
        to_area_list = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas "
                                                   "WHERE RealName = '" + to_real_name.strip() + "'")
        if from_area_list is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "from 区域组名称不存在")
        if to_area_list is None:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "to 区域组名称不存在")
        sql_txt_list = []
        for from_idx in range(len(from_area_list)):
            for to_idx in range(len(to_area_list)):
                link_name = "LINK_" + from_area_list[from_idx]["AreaName"] + "_TO_" + to_area_list[to_idx]["AreaName"]
                sql_text = "DELETE FROM t_links WHERE Link = '" + link_name + "'"
                sql_txt_list.append(sql_text)
                sql_text = "DELETE FROM t_link_process WHERE Link = '" + link_name + "'"
                sql_txt_list.append(sql_text)
                sql_text = "INSERT INTO t_links (Link, AreaFrom, PoseFrom, AreaTo, PoseTo) " \
                           "VALUES ('%s', '%s', '%s', '%s', '%s')" \
                           % (link_name, from_area_list[from_idx]["AreaName"],
                              from_pose, to_area_list[to_idx]["AreaName"], to_pose)
                sql_txt_list.append(sql_text)
                sql_text = "INSERT INTO t_link_process (Link, Area, ProcessId, Pose, " \
                           "MotionType, VelRate, AccRate, Switch, Grasp, NextProcessId, IsOffset) " \
                           "VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, %d, %d, %d)" \
                           % (link_name, from_area_list[from_idx]["AreaName"], 0,
                              from_pose, self.check_movel(), 90, 90, 0, 0, 1, 0)
                sql_txt_list.append(sql_text)
                sql_text = "INSERT INTO t_link_process (Link, Area, ProcessId, Pose, " \
                           "MotionType, VelRate, AccRate, Switch, Grasp, NextProcessId, IsOffset) " \
                           "VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, %d, %d, %d)" \
                           % (link_name, to_area_list[to_idx]["AreaName"], 1,
                              to_pose, self.check_movel(), 90, 90, 0, 0, 2, 0)
                sql_txt_list.append(sql_text)
        self.__driver.sql.commit_many(sql_txt_list)
        return True

    def delete_group_links(self, from_real_name, to_real_name):
        sql_txt_list = []
        if from_real_name == "" and to_real_name == "":
            # 全删除
            sql_text = "DELETE FROM t_links"
            sql_txt_list.append(sql_text)
            sql_text = "DELETE FROM t_link_process WHERE Area != 'LINK'"
            sql_txt_list.append(sql_text)
        elif (len(from_real_name.strip()) > 0 and to_real_name == "") \
                or (len(to_real_name.strip()) > 0 and from_real_name == ""):
            # 删单边
            real_name = ""
            if len(from_real_name.strip()) > 0:
                real_name = from_real_name.strip()
            else:
                real_name = to_real_name.strip()
            area_list = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas WHERE RealName = '" + real_name + "'")
            if area_list is None:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "区域组名称不存在")
            for idx in range(len(area_list)):
                sql_text = "DELETE FROM t_link_process WHERE Link IN (SELECT Link FROM t_links WHERE AreaFrom = '" \
                           + area_list[idx]["AreaName"] + "' OR AreaTo = '" + area_list[idx]["AreaName"] + "')"
                sql_txt_list.append(sql_text)
                sql_text = "DELETE FROM t_links " \
                           "WHERE AreaFrom = '" + area_list[idx]["AreaName"] \
                           + "' OR AreaTo = '" + area_list[idx]["AreaName"] + "'"
                sql_txt_list.append(sql_text)
        elif len(from_real_name.strip()) > 0 and len(to_real_name.strip()) > 0:
            # 双边组合删
            from_area_list = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas "
                                                         "WHERE RealName = '" + from_real_name.strip() + "'")
            to_area_list = self.__driver.sql.fetch_all("SELECT AreaName FROM t_areas "
                                                       "WHERE RealName = '" + to_real_name.strip() + "'")
            for frm_idx in range(len(from_area_list)):
                for to_idx in range(len(to_area_list)):
                    area_1 = from_area_list[frm_idx]["AreaName"]
                    area_2 = to_area_list[to_idx]["AreaName"]
                    sql_text = "DELETE FROM t_link_process " \
                               "WHERE Link IN (SELECT Link FROM t_links " \
                               "WHERE (AreaFrom = '" + area_1 + "' AND AreaTo = '"\
                               + area_2 + "') OR (AreaFrom = '" + area_2 + "' AND AreaTo = '" + area_1 + "'))"
                    sql_txt_list.append(sql_text)
                    sql_text = "DELETE FROM t_links WHERE (AreaFrom = '" + area_1 + "' AND AreaTo = '"\
                               + area_2 + "') OR (AreaFrom = '" + area_2 + "' AND AreaTo = '" + area_1 + "')"
                    sql_txt_list.append(sql_text)
        else:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "输入参数不正确。")
        self.__driver.sql.commit_many(sql_txt_list)
        return True

    def UpdateWaypoint(self, areaName, Pose, Joints, Pos, Ori):
        sqlText = "UPDATE t_waypoints SET Description = 'Complete', Joints = '%s', Pos = '%s', Ori = '%s' WHERE Description != 'Complete' AND Area = '%s' AND Pose = '%s'" % (Joints, Pos, Ori, areaName, Pose)
        self.__driver.sql.commit(sqlText)
        return True

    def reset_waypoint_description(self, areaName):
        sqlText = "UPDATE t_waypoints SET Description = '' WHERE Area = '%s'" % areaName
        self.__driver.sql.commit(sqlText)
        return True

    def UpdateViewTeachTag(self, areaName):
        view_teach_data = self.__driver.sql.fetch_one("SELECT * FROM t_waypoints WHERE Area = 'ViewTeach'")
        view_location_data = self.__driver.sql.fetch_one("SELECT * FROM t_location WHERE Area = 'ViewTeach'")
        if (view_teach_data['Pose'] is None) or (view_location_data['Value'] is None):
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "tag data abnormal.")
        else:
            sqlText = "UPDATE t_waypoints SET Joints = '%s', Pos = '%s', Ori = '%s' WHERE Area = '%s' AND Pose = '%s'" % \
                      (view_teach_data['Joints'], view_teach_data['Pos'], view_teach_data['Ori'], areaName, view_teach_data['Pose'])
            self.__driver.sql.commit(sqlText)
            sqlText = "DELETE FROM t_waypoints WHERE Area = 'ViewTeach'"
            self.__driver.sql.commit(sqlText)

            sqlText = "UPDATE t_location SET Value = '%s' WHERE Area = '%s'" % (view_location_data['Value'], areaName)
            self.__driver.sql.commit(sqlText)
            sqlText = "DELETE FROM t_location WHERE Area = 'ViewTeach'"
            self.__driver.sql.commit(sqlText)
        return True

        # 2023.03.02 nyz add
    def SaveWaypoint(self, areaName, Pose, waypoint):
        """
            保存路点信息

            :param areaName:   区域名称
            :param Pose: Pose
            :param waypoint:   路点数据
            :return 执行结果
        """

        if isinstance(waypoint, str):
            waypoint = ast.literal_eval(waypoint)

        # 数据转换 角度转弧度，欧拉转四元数
        value = {'joint': "", 'pos': "", 'ori': "", 'location': None}
        location = waypoint['location']
        waypoint.pop("location")
        waypoint = normal2robot(waypoint, self.__driver.robot_config["axis_type"])
        value = copy.deepcopy(waypoint)
        value["location"] = location

        maxid = self.__driver.sql.fetch_one("SELECT MAX(PoseId) AS maxid FROM t_waypoints")
        sqlTextList = []
        if maxid["maxid"] is None:
            maxid["maxid"] = 0
        maxid["maxid"] += 1
        sqlText = "DELETE FROM t_waypoints WHERE Area = '%s' AND Pose = '%s'" % (areaName, Pose)
        sqlTextList.append(sqlText)
        sqlText = "INSERT INTO t_waypoints (PoseId, Area, Pose, Description, Joints, Pos, Ori, Location) VALUES \
                    (%s, '%s', '%s', '%s', '%s', '%s', '%s', '%s')" % (
                maxid["maxid"], areaName, Pose, '', value['joint'], value['pos'], value['ori'], value['location'])
        sqlTextList.append(sqlText)
        self.__driver.sql.commit_many(sqlTextList)
        return True

    def check_movel(self):
        if self.__driver.robot_info['euler_degree_freedom'] is not None:
            if int(self.__driver.robot_info['euler_degree_freedom']) == 3:
                return 'LMove'
            else:
                return 'JMove'
        else:
            return 'JMove'

    # 2023.02.27 nyz add
    def CreateNewArea(self, nameList, eoat, pose, rotation, offsetZ, uplandZ,
                      teachPlateInsideZ, area_kind, tag_area, areaType):
        """
            新建区域信息

            :param nameList:区域名称列表
            :param eoat:末端工具
            :param pose:pose ['Base','Prepare','On']等
            :param rotation:区域方向
            :param offsetZ:区域纵向便宜量
            :param uplandZ:板位内台高度
            :param teachPlateInsideZ:该区域示教板内底边到底边的高度
            :param area_kind:区域属性
            :param tag_area:所属标签区域
            :param areaType:区域类型
        """
        # check
        rotation = RotationType.check(rotation.strip())
        if (rotation != RotationType.Forward0 and rotation != RotationType.Forward90 and
                rotation != RotationType.Forward180 and rotation != RotationType.Forward270 and
                rotation != RotationType.Adapting):
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Unsupported forward type")

        logger.info("CreateNewArea area_kind={0}, name={1}".format(area_kind, AreaKind.APRILTAG))
        if (area_kind != AreaKind.APRILTAG and area_kind != AreaKind.ROTATIONTAG and area_kind != AreaKind.FIXED and
                area_kind != AreaKind.DYNAMICALLY and area_kind != AreaKind.DYROTATION):
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Unsupported area type, "
                                                       "type must in "
                                                       "(fixed; dynamically; apriltag; rotationtag; dyrotation)")

        if areaType == 'tagArea' and (area_kind != AreaKind.APRILTAG and area_kind != AreaKind.ROTATIONTAG):
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "tagArea's area_type must be 'apriltag' or rotationtag")

        if area_kind == AreaKind.DYNAMICALLY and len(tag_area.strip()) < 1:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "area_type:dynamically, tag_area cannot be empty")

        # if area_kind == 'tagArea' or area_kind == 'fixed' or area_kind == 'rotationtag':
        if area_kind == 'tagArea' or area_kind == 'rotationtag':
            tag_area = ""

        try:
            if isinstance(nameList, str):
                nameList = ast.literal_eval(nameList)

            if isinstance(pose, str):
                pose = ast.literal_eval(pose)

            # 获取夹爪默认值
            actionOpen = ""
            actionClose = ""
            if rotation == RotationType.Forward0 or rotation == RotationType.Forward180: # 纵板
                actionOpen = "Gripper,Position," + str(int(self.__driver.grip_position["VOpen"]))
                actionClose = "Gripper,Position," + str(int(self.__driver.grip_position["VClose"]))
            elif rotation == RotationType.Forward90 or rotation == RotationType.Forward270: # 横板
                actionOpen = "Gripper,Position," + str(int(self.__driver.grip_position["HOpen"]))
                actionClose = "Gripper,Position," + str(int(self.__driver.grip_position["HClose"]))
            elif rotation == RotationType.Adapting:
                actionOpen = "Gripper,Open,"
                actionClose = "Gripper,Close,"
            no_action = "Other,Inaction,"

            maxWaypointsPoseid = 0
            safePose = []
            areaID = self.getAreaMaxID()
            if areaType == "Stack":
                # 获取t_waypoints最大PoseId
                maxWaypointsPoseid = self.getWaypointsMaxPoseIdID()
                # set Joints
                axis_list = []
                for index in range(self.__driver.robot_axis_number):
                    axis_list.append(0)
                safePose.append(axis_list)
                # set Pos
                safePose.append([0, 0, 0])
                # set Ori
                safePose.append([1, 0, 0, 0])
                # set Location
                safePose.append(0)

            sqlTxtList = []
            aType = "Normal"
            if areaType == "SAFE":
                aType = "Safe"
            if areaType == "ROTATION":
                aType = "Rotary"
            if areaType == "SWITCH":
                aType = "SwitchEOAT"

            # region 遍历area 逐个区域创建
            for areaData in nameList:
                areaID += 1
                # check AreaName
                area_list = self.__driver.sql.fetch_all("SELECT * FROM t_areas WHERE AreaName='%s'" % (areaData["areaName"]))
                if area_list is not None:
                    raise ExecuteError(XIMAGING_ERROR_EXECUTE, "%s 区域名称重复，不可新建。" % (areaData["areaName"]))

                # region t_areas 表处理
                sqltxt = "DELETE FROM t_areas WHERE AreaName='%s'" % (areaData["areaName"])
                sqlTxtList.append(sqltxt)
                if area_kind == AreaKind.DYNAMICALLY:
                    pose_str = str(pose).replace("]", ", 'Safe']")
                    pose_str = pose_str.replace("'", "\\'")
                else:
                    pose_str = str(pose).replace("'", "\\'")
                sqltxt = "INSERT INTO t_areas " \
                         "(AreaId, Type, Name, RealName, AreaName, Alias, " \
                         "Description, Rotation, Poses, EOAT, OffsetZ, uplandZ, " \
                         "teachPlateInsideZ, AreaType, TagArea, Modify) " \
                         "VALUES ({}, '{}', '{}', '{}', '{}', '{}', '{}', '{}', '{}', " \
                         "'{}', {}, {}, {}, '{}', '{}', {})".format(areaID, aType, areaData["name"],
                                                                    areaData["realName"], areaData["areaName"],
                                                                    areaData["alias"], areaData["description"],
                                                                    rotation.name, pose_str,
                                                                    eoat, offsetZ, uplandZ, teachPlateInsideZ,
                                                                    area_kind, tag_area, 0)
                sqlTxtList.append(sqltxt)
                # endregion

                # region t_process 表处理
                sqltxt = "DELETE FROM t_process WHERE Area='%s'" % (areaData["areaName"])
                sqlTxtList.append(sqltxt)

                # region t_process Pick 流程处理
                prdid_pk = 0
                # Pick--Base
                sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                 actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                 self.getIsOffsetValue("Base", areaType, area_kind))
                sqlTxtList.append(sqltxt)

                if areaType != "tagArea":
                    prdid_pk += 1
                    # Pick--Turn
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Turn', 'JMove',
                                                         no_action, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Pick--Out
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Out', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Out", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Pick--Prepare
                    if "Prepare" in pose:
                        sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Prepare", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Pick--On
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'On', self.check_movel(),
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("On", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Pick--OnPick
                    elif "OnPick" in pose:
                        sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'OnPick', self.check_movel(),
                                                         actionClose, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("OnPick", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Pick--Prepare2
                    if "Prepare" in pose:
                        sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Prepare", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Pick--Out2
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Out', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Out", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Pick--Turn2
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Pick--Base2
                    sqltxt = self.editSqlTextProcess('Pick', areaData["areaName"], prdid_pk, 'Base',
                                                     ('JMove' if "Turn" in pose else self.check_movel()), actionClose, 1,
                                                     self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                # endregion

                # region t_process Place 流程处理
                prdid_pk = 0
                # Place--Base
                sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                 actionClose, 0, self.checkGraspValue(areaType, 1),
                                                 self.getIsOffsetValue("Base", areaType, area_kind))
                sqlTxtList.append(sqltxt)
                if areaType != "tagArea":
                    prdid_pk += 1
                    # Place--Turn
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Turn', 'JMove',
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Place--Out
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Out', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Out", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Place--Prepare
                    if "Prepare" in pose:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Prepare", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Place--On
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'On', self.check_movel(),
                                                         actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("On", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Place--OnPlace
                    elif "OnPlace" in pose:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'OnPlace', self.check_movel(),
                                                         actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("OnPlace", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Place--Prepare2
                    if "Prepare" in pose:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Prepare", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Place--Out2
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Out', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Out", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Place--Turn2
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Place--Base2--Safe
                    if area_kind == AreaKind.DYNAMICALLY:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk,
                                                         'Base', ('JMove' if "Turn" in pose else self.check_movel()),
                                                         actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Base", areaType, area_kind), prdid_pk+1)
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1

                        # Place--Safe
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk,
                                                         'Safe', 'JMove',
                                                         actionOpen, 1, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Safe", areaType, area_kind), 0)
                        sqlTxtList.append(sqltxt)
                    else:
                        sqltxt = self.editSqlTextProcess('Place', areaData["areaName"], prdid_pk,
                                                         'Base', ('JMove' if "Turn" in pose else self.check_movel()),
                                                         actionOpen, 1, self.checkGraspValue(areaType, 0),
                                                         self.getIsOffsetValue("Base", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                # endregion

                # region t_process Work 流程处理
                if areaType == "ROTATION":
                    # region t_process Work--ROTATION
                    prdid_pk = 0
                    # Work--ROTATION--Base
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                     actionClose, 0, 1,
                                                     self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    # Work--ROTATION--Turn
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'JMove',
                                                         no_action, 0, 1,
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--ROTATION--Out
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                         no_action, 0, 1,
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--ROTATION--Prepare
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                     no_action, 0, 1,
                                                     self.getIsOffsetValue("Prepare", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    # Work--ROTATION--On
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'On', self.check_movel(),
                                                         actionOpen, 0, 1,
                                                         self.getIsOffsetValue("On", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--ROTATION--OnPlace
                    elif "OnPlace" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'OnPlace', self.check_movel(),
                                                         actionOpen, 0, 1,
                                                         self.getIsOffsetValue("OnPlace", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--ROTATION--Prepare2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                     "Rotary,Rotation,", 0, 1,
                                                     self.getIsOffsetValue("Prepare", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    # Work--ROTATION--On2
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'On', self.check_movel(),
                                                         actionClose, 0, 1,
                                                         self.getIsOffsetValue("On", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--ROTATION--OnPick
                    elif "OnPick" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'OnPick', self.check_movel(),
                                                         actionClose, 0, 1,
                                                         self.getIsOffsetValue("OnPick", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--ROTATION--Prepare3
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                     no_action, 0, 1,
                                                     self.getIsOffsetValue("Prepare", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    # Work--ROTATION--Out2
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Out', self.check_movel(),
                                                         no_action, 0, 1,
                                                         self.getIsOffsetValue("Out", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--ROTATION--Turn2
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                         no_action, 0, 1,
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--ROTATION--Base2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base',
                                                     ('JMove' if "Turn" in pose else self.check_movel()),
                                                     actionClose, 1, 1,
                                                     self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    # endregion
                elif areaType == "Scan":
                    # region t_process Work--Scan
                    prdid_pk = 0
                    # Work--Scan--Base
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                     actionClose, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    # Work--Scan--Turn
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'JMove',
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--Scan--Out
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--Scan--Prepare
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                     "Scanner,Scan,", 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Prepare", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    # Work--Scan--On
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'On', self.check_movel(),
                                                         "Scanner,GetScan,", 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("On", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--Scan--OnPick
                    elif "OnPick" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'OnPick', self.check_movel(),
                                                         "Scanner,GetScan,", 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("OnPick", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--Scan--OnPlace
                    elif "OnPlace" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'OnPlace', self.check_movel(),
                                                         "Scanner,GetScan,", 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("OnPlace", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--Scan--Prepare2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                     no_action, 0, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Prepare", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    # Work--Scan--Out2
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Out', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Out", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--Scan--Turn2
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                         no_action, 0, self.checkGraspValue(areaType, 1),
                                                         self.getIsOffsetValue("Turn", areaType, area_kind))
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--Scan--Base2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base',
                                                     ('JMove' if "Turn" in pose else self.check_movel()),
                                                     actionClose, 1, self.checkGraspValue(areaType, 1),
                                                     self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    # endregion
                elif areaType == "tagArea":
                    # region t_process Work--TagArea
                    prdid_pk = 0
                    # Work--TagArea--Base
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                     no_action, 0, 0, 0)
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    # Work--TagArea--Turn
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', 'JMove',
                                                         no_action, 0, 0, 0)
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--TagArea--Out
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                         no_action, 0, 0, 0)
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--TagArea--Prepare
                    if "Prepare" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                         no_action, 0, 0, 0)
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--TagArea--On
                    if "On" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'On', self.check_movel(),
                                                         "Camera,PoseCorrect,{0}".format(areaData["areaName"]), 0, 0, 0)
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--TagArea--Prepare2
                    if "Prepare" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                         no_action, 0, 0, 0)
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--TagArea--Out2
                    if "Out" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Out', self.check_movel(),
                                                         no_action, 0, 0, 0)
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--TagArea--Turn2
                    if "Turn" in pose:
                        sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                         no_action, 0, 0, 0)
                        sqlTxtList.append(sqltxt)
                        prdid_pk += 1
                    # Work--TagArea--Base2
                    sqltxt = self.editSqlTextProcess('Work', areaData["areaName"], prdid_pk, 'Base',
                                                     ('JMove' if "Turn" in pose else self.check_movel()),
                                                     no_action, 1, 0, 0)
                    sqlTxtList.append(sqltxt)
                    # endregion
                else:
                    prdid_pk = 0
                    sqltxt = self.editSqlTextProcess0('Work', areaData["areaName"], prdid_pk, 'Base', 'JMove',
                                                      no_action, 1, self.checkGraspValue(areaType, 0),
                                                      self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                # endregion

                # region t_process Safe 流程处理
                prdid_pk = 0
                # Safe--On
                if "On" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'On', self.check_movel(),
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("On", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                # Safe--OnPlace
                elif "OnPlace" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'OnPlace', self.check_movel(),
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("OnPlace", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                # Safe--Prepare
                if "Prepare" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Prepare', self.check_movel(),
                                                 actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                 self.getIsOffsetValue("Prepare", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                # Safe--Out
                if "Out" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Out', self.check_movel(),
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Out", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                # Safe--Turn
                if "Turn" in pose:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Turn', self.check_movel(),
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Turn", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1

                # Safe--Base
                if area_kind == AreaKind.DYNAMICALLY:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Base',
                                                     ('JMove' if "Turn" in pose else self.check_movel()),
                                                     actionOpen, 0, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                    prdid_pk += 1
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Safe',
                                                     'JMove', actionOpen, 1, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                else:
                    sqltxt = self.editSqlTextProcess('Safe', areaData["areaName"], prdid_pk, 'Base',
                                                     ('JMove' if "Turn" in pose else self.check_movel()),
                                                     actionOpen, 1, self.checkGraspValue(areaType, 0),
                                                     self.getIsOffsetValue("Base", areaType, area_kind))
                    sqlTxtList.append(sqltxt)
                # endregion
                # endregion

                # region t_waypoints 表处理
                sqltxt = "DELETE FROM t_waypoints WHERE Area='%s'" % (areaData["areaName"])
                sqlTxtList.append(sqltxt)
                if areaType == "Stack":
                    for p in pose:
                        maxWaypointsPoseid += 1
                        sqltxt = "INSERT INTO t_waypoints (PoseId, Area, Pose, Description, " \
                                 "Joints, Pos, Ori, Location) " \
                                 "VALUES (%d, '%s', '%s', '', '%s', '%s', '%s', '%s')" \
                                 % (maxWaypointsPoseid, areaData["areaName"], p,
                                    safePose[0], safePose[1], safePose[2], safePose[3])
                        sqlTxtList.append(sqltxt)
                    if area_kind == AreaKind.DYNAMICALLY:
                        maxWaypointsPoseid += 1
                        sqltxt = "INSERT INTO t_waypoints (PoseId, Area, Pose, Description, " \
                                 "Joints, Pos, Ori, Location) " \
                                 "VALUES (%d, '%s', '%s', '', '%s', '%s', '%s', '%s')" \
                                 % (maxWaypointsPoseid, areaData["areaName"], 'Safe',
                                    safePose[0], safePose[1], safePose[2], safePose[3])
                        sqlTxtList.append(sqltxt)
                # endregion
            # endregion

            # 数据操作提交
            self.__driver.sql.commit_many(sqlTxtList)
            return True
        except ExecuteError as err:
            raise ExecuteError(err.message_code, err.message_text)

    # 2023.02.27 nyz add
    def getWaypointsMaxPoseIdID(self):
        """
            DatabaseNewArea方法专用：获取t_waypoints表中最大PoseId
        """
        maxid = self.__driver.sql.fetch_one("SELECT MAX(PoseId) AS maxid FROM t_waypoints")
        retV = 0
        if maxid["maxid"] is not None:
            retV = int(maxid["maxid"])
        return retV

    # 2023.02.27 nyz add
    def getAreaMaxID(self):
        """
            DatabaseNewArea方法专用：获取t_areas表中最大AreaId
        """
        maxid = self.__driver.sql.fetch_one("SELECT MAX(AreaId) AS maxid FROM t_areas")
        retV = 0
        if maxid["maxid"] is not None:
            retV = int(maxid["maxid"])
        return retV

    # 2023.02.27 nyz add
    def getSafePose(self):
        """
            DatabaseNewArea方法专用：获取safe位的pose信息
        """
        pose = []
        data = self.__driver.sql.fetch_one("SELECT * FROM t_waypoints WHERE Area = 'SAFE' AND Pose = 'Base'")
        if data["Joints"] is not None:
            pose.append(data["Joints"])
        if data["Pos"] is not None:
            pose.append(data["Pos"])
        if data["Ori"] is not None:
            pose.append(data["Ori"])
        if data["Location"] is not None:
            pose.append(data["Location"])
        return pose

    # 2023.02.27 nyz add
    @staticmethod
    def editSqlTextProcess(processType, areaName, prdId, pose, motionType, action,
                           switch, grasp, isOffset, next_id = None):
        """
            DatabaseNewArea方法专用：编辑t_process表的插入sql文

            :param processType:processType
            :param areaName:areaName
            :param prdId:流程ID
            :param pose:pose
            :param motionType:motionType
            :param action:action
            :param switch:switch
            :param grasp:grasp
            :param isOffset:isOffset
        """
        if processType == 'Safe':
            vel = 3
            acc = 10
        else:
            vel = 90
            acc = 90
        if next_id is None:
            next_id = prdId + 1
            if pose == "Base" and prdId != 0:
                next_id = 0
        txt = "INSERT INTO t_process (ProcessType, Area, ProcessId, Pose, MotionType, " \
              "VelRate, AccRate, Switch, Action, NextProcessId, Grasp, IsOffset) " \
              "VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, '%s', %d, %d, %d)" \
              % (processType, areaName, prdId, pose, motionType, vel, acc, switch, action, next_id, grasp, isOffset)
        return txt

    @staticmethod
    def editSqlTextProcess0(processType, areaName, prdId, pose, motionType,
                            action, switch, grasp, isOffset, Vel=90, Acc=90):
        """
            DatabaseNewArea方法专用：编辑t_process表的插入sql文

            :param processType:processType
            :param areaName:areaName
            :param prdId:流程ID
            :param pose:pose
            :param motionType:motionType
            :param action:action
            :param switch:switch
            :param grasp:grasp
            :param isOffset:isOffset
        """
        next_id = 0
        txt = "INSERT INTO t_process (ProcessType, Area, ProcessId, Pose,  MotionType, " \
              "VelRate, AccRate, Switch, Action, NextProcessId, Grasp, IsOffset) " \
              "VALUES ('%s', '%s', %d, '%s', '%s', %f, %f, %d, '%s', %d, %d, %d)" \
              % (processType, areaName, prdId, pose, motionType, Vel, Acc, switch, action, next_id, grasp, isOffset)
        return txt

    # 2023.02.27 nyz add
    @staticmethod
    def getIsOffsetValue(poses, type, area_kind):
        """
            DatabaseNewArea方法专用：设置t_process表中IsOffset的默认值

            :param poses:区域pose
            :param type:区域类型
        """
        if area_kind == "rotationtag" or area_kind == "apriltag":
            return 0
        if "SWITCH" == type:
            return 0
        else:
            if poses == "On" or poses == "OnPick" or poses == "OnPlace" or poses == "Out" or poses == "Prepare":
                return 1
            else:
                return 0

    # 2023.02.27 nyz add
    @staticmethod
    def checkGraspValue(type, value):
        """
            DatabaseNewArea方法专用：设置t_process表中IsOffset的默认值

            :param value:GraspValue传入值
            :param type:区域类型
        """
        if "Scan" == type:
            return 1
        elif "SWITCH" in type:
            return 0
        else:
            return value
    # endregion

    # region 配置文件处理
    # 2025.03.19 nyz add
    def get_kernel_config(self):
        config_dict = {section: dict(self.__driver.config_loader.get_config_file().items(section)) for section in self.__driver.config_loader.get_config_file().sections()}
        print(config_dict)
        return config_dict
    # 2025.03.19 nyz end
    # endregion
