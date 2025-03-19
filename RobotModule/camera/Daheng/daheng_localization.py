# -*- coding: utf-8 -*-
import math
import gxipy as gx
import numpy
import cv2
import apriltag
import os
import time
import ast

from .RangingSensor import RangingSensor

from Utils.error import *
from Utils.defines import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('ext.DahengLocalization')


intrin = {"fx": 4541.28051871, "fy": 4540.58905197,
          "ppx": 953.43607435, "ppy": 651.33921954,
          "height": 400, "width": 640, "depth_scale": 0.0010000000474974513}


class DahengLocalization(object):
    WIDTH = 640
    HEIGH = 400
    DEFAULT_TIMES = 5

    def __init__(self, times=None):
        """
            大恒相机定位识别类
            :param times: 识别次数
        """
        self.__db = None
        self.__subscriber = None
        self.__is_connected = False
        self.__mode = OFFLINE
        self.__ranging_address = None
        self.__times = self.DEFAULT_TIMES
        if times:
            self.__times = times

        # 摄像头句柄
        self.__device_manager = gx.DeviceManager()
        self.__cam = None
        # Apriltags识别句柄
        self.__at_detector = apriltag.Detector(apriltag.DetectorOptions(families='tag36h11'))
        # 激光测距传感器句柄
        self.__ranging_sensor = RangingSensor()

    @property
    def is_connected(self):
        return self.__is_connected

    def initialize(self, mode, ranging_address=None, db=None):
        """
            初始化
            :param db: 数据库
            :param mode: 连接模式
            :param ranging_address: 测距传感器地址
            :return:
        """
        try:
            if not self.__is_connected:
                self.__mode = mode
                self.__ranging_address = ranging_address
                if self.__mode == OFFLINE:
                    self.__db = db
                    self.__is_connected = True
                else:
                    # 加载距离传感器
                    if self.__ranging_address:
                        self.__ranging_sensor.initialize(self.__mode, self.__ranging_address)
                    # 获取设备
                    dev_num, dev_info_list = self.__device_manager.update_device_list()
                    if dev_num == 0:
                        raise ExecuteError(XIMAGING_ERROR_LOC_INITIALIZE,
                                           "Initialize Daheng Apriltags Localization failed with error: "
                                           "Can not find any device")
                    # 打开第一个设备
                    self.__cam = self.__device_manager.open_device_by_index(1)
                    # 仅支持灰度摄像头
                    if self.__cam.PixelColorFilter.is_implemented() is True:
                        self.__cam.close_device()
                        raise ExecuteError(XIMAGING_ERROR_LOC_INITIALIZE,
                                           "Initialize Daheng Apriltags Localization failed with error: "
                                           "Does not support color camera")
                    # 设置连续采集模式
                    self.__cam.TriggerMode.set(gx.GxSwitchEntry.OFF)
                    # 设置白平衡
                    self.__cam.BalanceWhiteAuto.set(1)
                    # 设置自动曝光
                    self.__cam.ExposureAuto.set(1)
                    # 设置摄像头增益
                    self.__cam.Gain.set(10.0)
                    # 设置acq缓冲计数区
                    self.__cam.data_stream[0].set_acquisition_buffer_number(1)
                    # 开始数据采集
                    self.__cam.stream_on()

                    self.__db = db
                    self.__is_connected = True
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_INITIALIZE,
                               "Initialize Daheng Apriltags Localization failed with error: " + str(err))

    def calibrate(self, area):
        """
            校准定位点
            :param area: 校准区域
            :return:
        """
        # if self.__db is None:
        #     raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_DB, "Illegal Database.")

        record = self.get_location()
        if record is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_CALIBRATE, "Calibrate Daheng Apriltags Localization failed.")

        location_data = None
        if self.__db:
            location_data = self.__db.fetch_one("SELECT * FROM t_location WHERE Area='%s';" % area)
        if location_data is None:
            if self.__db:
                self.__db.commit("INSERT INTO t_location SET Value='%s', Area='%s';" % (str(record), area))
            else:
                logger.info("INSERT INTO t_location SET Value='%s', Area='%s';" % (str(record), area))
        else:
            if self.__db:
                self.__db.commit("UPDATE t_location SET Value='%s' WHERE Area='%s';" % (str(record), area))
            else:
                logger.info("UPDATE t_location SET Value='%s' WHERE Area='%s';" % (str(record), area))

    def get_offset(self, area, timeout=10):
        """
            获取定位偏差
            :param area: 区域名称
            :param timeout: 获取偏差的超时时间
            :return:
        """
        if self.__db is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_DB, "vision error: Illegal Database.")

        current = self.get_location(timeout)
        if current is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_CALIBRATE,
                               "vision error: Get Daheng Apriltags Localization Offset failed.")

        location_data = self.__db.fetch_one("SELECT * FROM t_location WHERE Area='%s';" % area)
        if location_data is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_LOCATION, "vision error: Illegal Location.")

        record = ast.literal_eval(location_data["Value"])
        offset = [current[i] - record[i] for i in range(len(record))]
        # 2025-02-24 update by nyz st
        real_current_2 = self.get_real_angle(record[2], current[2])
        offset[2] = real_current_2 - record[2]
        # 2025-02-24 update by nyz end
        return offset

    # 2023.11.21 nyz add
    def get_camera_jpg(self):
        numpy_image = None
        try:
            # 获取未加工图像
            raw_image = self.__cam.data_stream[0].get_image()
            if raw_image is None:
                logger.warning("Getting Daheng frames failed")
            # 图像转Numpy图像
            numpy_image = raw_image.get_numpy_array()
        except Exception as err:
            logger.warning("Getting Daheng frames failed with error: %s" % repr(err))

        # TODO
        if numpy_image:
            image = cv2.cvtColor(numpy.asarray(numpy_image), cv2.COLOR_GRAY2BGR)
            cv2.resize(image, (self.WIDTH, self.HEIGH))
            return True
        else:
            logger.warning("Get image error")
            return False
    # 2023.11.21 nyz add end

    # 2024.03.29 auto teaching by NYZ start
    def get_image(self):
        numpy_image = None
        try:
            # 获取未加工图像
            raw_image = self.__cam.data_stream[0].get_image()
            if raw_image is None:
                logger.warning("Getting Daheng frames failed")
            # 图像转Numpy图像
            numpy_image = raw_image.get_numpy_array()
        except Exception as err:
            logger.warning("Getting Daheng frames failed with error: %s" % repr(err))

        if numpy_image:
            image = cv2.cvtColor(numpy.asarray(numpy_image), cv2.COLOR_GRAY2BGR)
            return image
        else:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN, "get image error.")
    # 2024.03.29 auto teaching by NYZ end

    def get_location(self, timeout=15):
        """
            获取定位数据
            :param timeout: 获取定位的超时时间
            :return:
        """
        try:
            cnt = 0
            avg_x = 0
            avg_y = 0
            avg_rotate = 0
            avg_d = 0
            rz_first = None
            start = time.monotonic()
            while self.__is_connected:
                try:
                    # 获取未加工图像
                    raw_image = self.__cam.data_stream[0].get_image()
                    if raw_image is None:
                        logger.warning("Getting Daheng frames failed")
                        continue

                    # 图像转Numpy图像
                    numpy_image = raw_image.get_numpy_array()
                    if numpy_image is None:
                        continue
                except Exception as err:
                    logger.warning("Getting Daheng frames failed with error: %s" % repr(err))
                else:
                    if numpy_image:
                        image = cv2.cvtColor(numpy.asarray(numpy_image), cv2.COLOR_GRAY2BGR)
                        image = cv2.resize(image, (self.WIDTH, self.HEIGH))
                        detections = self.__detect(image)
                        res_list = list()
                        for detection in detections:
                            if len(detection) > 0:
                                detection.append(self.__ranging_sensor.measure())
                                res_list.append(detection)

                        if res_list:
                            if res_list[0]:
                                res = res_list[0]
                                x = res[2][0]
                                y = res[2][1]
                                rotate = int(res[3])
                                # 2025-02-24 update by nyz st
                                # avg_rotate += detections[5]
                                if rz_first is None:
                                    rz_first = rotate
                                    print("get_location rz_first: {0}".format(rz_first))
                                else:
                                    print("get_location rotate: {0}".format(detections[5]))
                                    rotate = self.get_real_angle(rz_first, rotate)
                                    print("get_location new rotate: {0}".format(rotate))
                                # 2025-02-24 update by nyz end
                                d = res[-1]
                                avg_x += x
                                avg_y += y
                                avg_rotate += rotate
                                avg_d += d
                                cnt += 1
                                if cnt > self.__times - 1:
                                    break

                if time.monotonic() - start > timeout:
                    return None
                time.sleep(0.01)

            if self.__is_connected:
                avg_x = avg_x / self.__times
                avg_y = avg_y / self.__times
                avg_rotate = avg_rotate / self.__times
                avg_d = avg_d / self.__times
                target = [(avg_x - intrin["ppx"]) * avg_d / intrin["fx"],
                          (avg_y - intrin["ppy"]) * avg_d / intrin["fy"],
                          avg_rotate,
                          avg_d]
                return target
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN,
                               "Get Daheng Apriltags Location failed with unknown error: %s." % repr(err))

    def get_real_angle(self, first_angle, angle):
        diff = [abs(angle - 720.0 - first_angle),
                abs(angle - 360.0 - first_angle),
                abs(angle - first_angle),
                abs(angle + 360.0 - first_angle),
                abs(angle + 720.0 - first_angle)]
        min_v = min(diff)
        min_dex = diff.index(min_v)
        return angle + ((min_dex - 2) * 360.0)

    def __detect(self, image):
        """
            获取标签数据
            :param image:
            :return:
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        tags = self.__at_detector.detect(gray)
        code_set = []
        for tag in tags:
            corners = [[int(tag.corners[0][0]), int(tag.corners[0][1])],  # left-bottom
                       [int(tag.corners[1][0]), int(tag.corners[1][1])],  # right-bottom
                       [int(tag.corners[2][0]), int(tag.corners[2][1])],  # right-top
                       [int(tag.corners[3][0]), int(tag.corners[3][1])]]  # left-top
            center = [int(tag.center[0]), int(tag.center[1])]
            rotate = math.degrees(numpy.pi / 4 + numpy.arctan2(center[1] - corners[0][1], center[0] - corners[0][0]))
            code_set.append([tag.tag_id, corners, center, rotate])
        return code_set

    def finalize(self):
        """
            关闭
            :return:
        """
        if self.__is_connected:
            if self.__cam:
                # 停止采样
                self.__cam.stream_off()
                # 关闭设备
                self.__cam.close_device()
            self.__db = None
            self.__is_connected = False

    # 2024.03.29 auto teaching by NYZ start
    def get_camera_intrin(self):
        # self.color_intrin
        intrinsics_matrix = numpy.array([[intrin["fx"], 0, intrin["ppx"]],
                                         [0, intrin["fy"], intrin["ppy"]], [0, 0, 1]])
        distCoeffs = numpy.array([0.0, 0.0, 0.0, 0.0, 0.0])
        return intrinsics_matrix, distCoeffs
    # 2024.03.29 auto teaching by NYZ end
