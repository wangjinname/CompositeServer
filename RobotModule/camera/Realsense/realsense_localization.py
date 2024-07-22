# -*- coding: utf-8 -*-
import pyrealsense2 as rs
import numpy
import math
import cv2
import apriltag
import os
import time
import ast
import subprocess

from Utils.error import *
from Utils.defines import *
from Utils.logger import LoggerManager
from resources import DATA_PATH

logger = LoggerManager().getLogger('ext.RealsenseLocalization')


class RealsenseLocalization(object):
    width = 640
    height = 480
    DEFAULT_TIMES = 3

    def __init__(self, times=None):
        """
            Realsense相机定位识别类
            :param times: 识别次数
        """
        self.__db = None
        self.__subscriber = None
        self.__is_connected = False
        self.__mode = OFFLINE
        self.__times = self.DEFAULT_TIMES
        if times:
            self.__times = times

        # 摄像头句柄
        self.pipeline = rs.pipeline()
        self.color_intrin = None

        # Apriltags识别句柄
        self.at_detector = apriltag.Detector(apriltag.DetectorOptions(families="tag36h11",
                                                                      nthreads=1,
                                                                      quad_decimate=1.0,
                                                                      refine_edges=1,
                                                                      debug=0))

        # USB HUB控制器
        self.__uhubctl = None

    @property
    def is_connected(self):
        return self.__is_connected

    @staticmethod
    def rotate_filter(r):
        if r > 180:
            return r - 360
        elif r < -180:
            return r + 360
        else:
            return r

    def initialize(self, mode, db=None, uhubctl=None):
        """
            初始化
            :param mode: 连接模式
            :param db: 数据库
            :param uhubctl: USB HUB控制器端口号

            :return:
        """
        try:
            if not self.__is_connected:
                self.__mode = mode
                if self.__mode == OFFLINE:
                    self.__db = db
                    self.__is_connected = True
                else:
                    cfg = rs.config()
                    cfg.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, 30)
                    cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, 30)
                    try:
                        self.pipeline.stop()
                    except Exception as err:
                        pass
                    pipeline_profile = self.pipeline.start(cfg)

                    frame = self.pipeline.wait_for_frames()
                    align_to = rs.stream.color
                    align = rs.align(align_to)
                    aligned_frames = align.process(frame)
                    color_frame = aligned_frames.get_color_frame()
                    depth_frame = aligned_frames.get_depth_frame()
                    color_profile = color_frame.get_profile()
                    # depth_profile = depth_frame.get_profile()
                    cvsprofile = rs.video_stream_profile(color_profile)
                    # dvsprofile = rs.video_stream_profile(depth_profile)
                    self.color_intrin = cvsprofile.get_intrinsics()

                    self.__db = db
                    self.__uhubctl = uhubctl
                    self.__is_connected = True
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_INITIALIZE,
                               "Initialize Realsense Apriltags Localization failed with error: " + str(err))

    # 2024.01.22 nyz add
    def restart(self):
        """
            相机重连
            :return: 重连是否成功
        """
        # Soft reconnection
        restart_times = 0
        while restart_times < 3:
            try:
                self.pipeline.stop()
            except Exception as err:
                pass
            time.sleep(0.5)
            try:
                cfg = rs.config()
                cfg.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, 30)
                cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, 30)
                self.pipeline.start(cfg)
                time.sleep(0.5)
                frame = self.pipeline.wait_for_frames(100)
                align_to = rs.stream.color
                align = rs.align(align_to)
                aligned_frames = align.process(frame)
                color_frame = aligned_frames.get_color_frame()
                depth_frame = aligned_frames.get_depth_frame()
                color_profile = color_frame.get_profile()
                cvsprofile = rs.video_stream_profile(color_profile)
                self.color_intrin = cvsprofile.get_intrinsics()
                self.__is_connected = True
                logger.info("Realsense restart OK.")
                return True
            except Exception as err:
                print(err)
                self.__is_connected = False
                restart_times += 1

        # uhubctl reconnection
        if self.__uhubctl is not None:
            try:
                self.pipeline.stop()
            except Exception as err:
                pass
            time.sleep(0.5)

            location = None
            if 'location' in self.__uhubctl.keys():
                location = self.__uhubctl['location']
            port = self.__uhubctl['port']
            command = 'sudo uhubctl -a off'
            if location is not None:
                command += " -l %s" % location
            command += " -p %s" % port
            logger.info("Run command %s" % command)
            p = subprocess.Popen(command,
                                 shell=True,
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT,
                                 encoding='utf-8')
            logger.info(p.communicate()[0])
            time.sleep(2)
            command = 'sudo uhubctl -a on'
            if location is not None:
                command += " -l %s" % location
            command += " -p %s" % port
            logger.info("Run command %s" % command)
            p = subprocess.Popen(command,
                                 shell=True,
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT,
                                 encoding='utf-8')
            logger.info(p.communicate()[0])
            time.sleep(2)

        # Soft reconnection
        restart_times = 0
        while restart_times < 3:
            try:
                self.pipeline.stop()
            except Exception as err:
                pass
            time.sleep(0.5)
            try:
                cfg = rs.config()
                cfg.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, 30)
                cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, 30)
                self.pipeline.start(cfg)
                time.sleep(0.5)
                frame = self.pipeline.wait_for_frames(100)
                align_to = rs.stream.color
                align = rs.align(align_to)
                aligned_frames = align.process(frame)
                color_frame = aligned_frames.get_color_frame()
                depth_frame = aligned_frames.get_depth_frame()
                color_profile = color_frame.get_profile()
                cvsprofile = rs.video_stream_profile(color_profile)
                self.color_intrin = cvsprofile.get_intrinsics()
                self.__is_connected = True
                logger.info("Realsense restart OK.")
                return True
            except Exception as err:
                print(err)
                self.__is_connected = False
                restart_times += 1
        self.__is_connected = False
        logger.error("Realsense restart failed.")
        return False

    # 2024.01.22 nyz add end

    def calibrate(self, area):
        """
            校准定位点
            :param area: 校准区域
            :return:
        """
        record = self.get_location()
        if record is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_CALIBRATE, "Calibrate Realsense Apriltags Localization failed.")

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

    def get_offset(self, area, timeout=20):
        """
            获取定位偏差
            :param area: 区域名称
            :param timeout: 获取偏差的超时时间
            :return:
        """
        if self.__db is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_DB, "vision error: Illegal Database.")

        location_data = self.__db.fetch_one("SELECT * FROM t_location WHERE Area='%s';" % area)
        if location_data is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_LOCATION, "vision error: Illegal Location.")
        record = ast.literal_eval(location_data["Value"])

        current = self.get_location(fixed_depth=record[3], timeout=timeout)
        if current is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_CALIBRATE,
                               "vision error: Get Realsense Apriltags Localization Offset failed.")

        return [current[i] - record[i] for i in range(len(record))]

    # 2023.11.21 nyz add
    def get_camera_jpg(self):
        if os.path.exists(os.path.join(DATA_PATH, 'camera.jpg')):
            os.remove(os.path.join(DATA_PATH, 'camera.jpg'))
        if self.color_intrin is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_INTRIN,
                               "Can not get Realsense intrin")
        try:
            frame = self.pipeline.wait_for_frames(100)
        except Exception as err:
            logger.warning("Get Realsense frames error: %s" % repr(err))
        else:
            align_to = rs.stream.color
            align = rs.align(align_to)
            aligned_frames = align.process(frame)
            color_frame = aligned_frames.get_color_frame()
            if color_frame:
                image = numpy.asanyarray(color_frame.get_data())
                ret_code, jpg_buffer = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_PNG_COMPRESSION), 0])
                image_array = numpy.frombuffer(jpg_buffer, dtype=numpy.uint8)
                image = cv2.imdecode(image_array, cv2.IMREAD_COLOR)
                logger.info("get_camera_jpg imwrite")
                cv2.imwrite(os.path.join(DATA_PATH, 'camera.jpg'), image)
            else:
                raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_INTRIN, "Get jpg buffer error")
    # 2023.11.21 nyz add end

    # 2024.03.29 auto teaching by NYZ start
    def get_image(self):
        try:
            frame = self.pipeline.wait_for_frames(100)
        except Exception as err:
            logger.warning("Get Realsense frames error: %s" % repr(err))
        else:
            align_to = rs.stream.color
            align = rs.align(align_to)
            aligned_frames = align.process(frame)
            color_frame = aligned_frames.get_color_frame()
            if color_frame:
                image = numpy.asanyarray(color_frame.get_data())
                ret_code, jpg_buffer = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_PNG_COMPRESSION), 0])
                image_array = numpy.frombuffer(jpg_buffer, dtype=numpy.uint8)
                image = cv2.imdecode(image_array, cv2.IMREAD_COLOR)
                return image
            else:
                raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_INTRIN, "Get jpg buffer error")
    # 2024.03.29 auto teaching by NYZ end

    def get_location(self, fixed_depth=None, timeout=15):
        """
            获取定位数据
            :param fixed_depth: 固定深度
            :param timeout: 获取定位的超时时间
            :return:
        """
        if self.color_intrin is None:
            raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_INTRIN,
                               "Can not get Realsense intrin")

        try:
            cnt = 0
            avg_x = 0
            avg_y = 0
            avg_rotate = 0
            avg_d = 0
            start = time.time()
            # 2023.11.21 nyz update
            # while self.__is_connected:
            while True:
                if not self.__is_connected:
                    if not self.restart():
                        logger.error("camera reconnect error")
                        return None
            # 2023.11.21 nyz update end
                try:
                    frame = self.pipeline.wait_for_frames(100)
                except Exception as err:
                    logger.warning("Get Realsense frames error: %s" % repr(err))
                    if 'No device connected' in str(err):
                        try:
                            self.pipeline.stop()
                        except Exception as err:
                            pass
                        self.__is_connected = False
                    else:
                        if not self.restart():
                            return None
                        else:
                            start = time.time()
                            continue
                else:
                    align_to = rs.stream.color
                    align = rs.align(align_to)
                    aligned_frames = align.process(frame)
                    color_frame = aligned_frames.get_color_frame()
                    depth_frame = aligned_frames.get_depth_frame()
                    if color_frame:
                        image = numpy.asanyarray(color_frame.get_data())
                        depth = numpy.asanyarray(depth_frame.get_data())
                        ret_code, jpg_buffer = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_PNG_COMPRESSION), 0])
                        color = cv2.imdecode(numpy.frombuffer(jpg_buffer, dtype=numpy.uint8), -1)
                        # 灰度增强，y=alpha*x+beta
                        # color = cv2.convertScaleAbs(color, alpha=2, beta=0)
                        detections = self.__detect(color)
                        res_list = list()
                        for detection in detections:
                            if len(detection) > 0:
                                detection.append(int(depth[detection[2][1], detection[2][0]]))
                                res_list.append(detection)

                        if res_list:
                            if res_list[0]:
                                res = res_list[0]
                                x = res[2][0]
                                y = res[2][1]
                                rotate = res[3]
                                d = res[-1]
                                if d < 100:  # 深度范围外
                                    continue

                                avg_x += x
                                avg_y += y
                                avg_rotate += rotate
                                avg_d += d
                                cnt += 1
                                if cnt > self.__times - 1:
                                    break

                if time.time() - start > timeout:
                    return None
                time.sleep(0.001)

            if self.__is_connected:
                avg_x = avg_x / self.__times
                avg_y = avg_y / self.__times
                avg_rotate = avg_rotate / self.__times
                if fixed_depth is not None:
                    avg_d = fixed_depth
                else:
                    avg_d = avg_d / self.__times
                target = [(avg_x - self.color_intrin.ppx) * avg_d / self.color_intrin.fx,
                          (avg_y - self.color_intrin.ppy) * avg_d / self.color_intrin.fy,
                          avg_rotate,
                          avg_d]
                return target
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN,
                               "Get Realsense Apriltags Location failed with unknown error: %s." % repr(err))

    def __detect(self, image):
        """
            获取标签数据
            :param image:
            :return:
        """
        # image = cv2.convertScaleAbs(image, alpha=1.5, beta=0)
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        tags = self.at_detector.detect(gray)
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

    # 2024.03.29 auto teaching by NYZ start
    def get_camera_intrin(self):
        # self.color_intrin
        intrinsics_matrix = numpy.array([[self.color_intrin.fx, 0, self.color_intrin.ppx],
                                         [0, self.color_intrin.fy, self.color_intrin.ppy], [0, 0, 1]])
        distCoeffs = numpy.array([0.0, 0.0, 0.0, 0.0, 0.0])
        return intrinsics_matrix, distCoeffs
    # 2024.03.29 auto teaching by NYZ end

    def finalize(self):
        """
            关闭
            :return:
        """
        if self.__is_connected:
            self.pipeline.stop()
            self.pipeline = None
            self.__db = None
            self.__is_connected = False

