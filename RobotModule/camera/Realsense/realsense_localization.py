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
from Utils.unit import OrientationMethod
from resources import DATA_PATH

logger = LoggerManager().getLogger('ext.RealsenseLocalization')

class MyAruco(object):
    def __init__(self):
        # 标记阵列大小
        self.markersX_1 = 1  # X轴上标记的数量 单个标签
        self.markersY_1 = 1  # Y轴上标记的数量 单个标签
        self.markersX_2 = 2  # X轴上标记的数量 2*2的标签阵列
        self.markersY_2 = 2  # Y轴上标记的数量 2*2的标签阵列
        self.markersX_3 = 3  # X轴上标记的数量 3*3的标签阵列
        self.markersY_3 = 3  # Y轴上标记的数量 3*3的标签阵列

        self.markerLength_1 = 120  # 单个标记的长度，单位是像素
        self.markerLength_2 = 80  # 2*2阵列中，单个标记的长度。单位是像素
        self.markerLength_3 = 40  # 3*3阵列中，单个标记的长度。单位是像素

        self.markerSeparation = 10  # 每个标记之间的间隔，单位像素

        self.s_markerLength_1 = 0.024  # 实际标记的长度，单位是米
        self.s_markerLength_2 = 0.016  # 实际标记的长度，单位是米
        self.s_markerLength_3 = 0.0084  # 实际标记的长度，单位是米

        self.s_markerSeparation = 0.0021  # 实际每个标记之间的间隔，单位米
        self.margins = self.markerSeparation * 4  # 标记与边界之间的间隔
        self.borderBits = 10  # 标记的边界所占的bit位数

        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50)

        self.board_1 = cv2.aruco.GridBoard((self.markersX_1, self.markersY_1), self.s_markerLength_1, self.s_markerSeparation, self.dictionary)
        self.board_2 = cv2.aruco.GridBoard((self.markersX_2, self.markersY_2), self.s_markerLength_2, self.s_markerSeparation, self.dictionary)
        self.board_3 = cv2.aruco.GridBoard((self.markersX_3, self.markersY_3), self.s_markerLength_3, self.s_markerSeparation, self.dictionary)

    def creat_board_1(self, picPath):
        # 生成标记 1*1
        width = self.markersX_1 * (self.markerLength_1 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY_1 * (self.markerLength_1 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        print("board ids: ", cv2.aruco.Board.getIds(self.board_1))
        img = cv2.aruco.Board.generateImage(self.board_1, (width, height), 0, 1)
        # picPath = "C:\\Robot\\Aruco\\1.png"
        print("board_1 picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)

    def creat_board_2(self, picPath):
        # 生成标记 2*2
        width = self.markersX_2 * (self.markerLength_2 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY_2 * (self.markerLength_2 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        print("board ids: ", cv2.aruco.Board.getIds(self.board_2))
        img = cv2.aruco.Board.generateImage(self.board_2, (width, height), 0, 1)
        # picPath = "C:\\Robot\\Aruco\\2.png"
        print("board_2 picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)

    def creat_board_3(self, picPath):
        # 生成标记 3*3
        width = self.markersX_3 * (self.markerLength_3 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY_3 * (self.markerLength_3 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        print("board ids: ", cv2.aruco.Board.getIds(self.board_3))
        img = cv2.aruco.Board.generateImage(self.board_3, (width, height), 0, 1)
        # picPath = "C:\\Robot\\Aruco\\3.png"
        print("board_3 picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)


class RealsenseLocalization(object):
    width = 640
    height = 480
    DEFAULT_TIMES = 10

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

        self.intrinsics_matrix = None
        self.distCoeffs = None

        # Apriltags识别句柄
        # self.at_detector = apriltag.Detector(apriltag.DetectorOptions(families="tag36h11",
        #                                                               nthreads=1,
        #                                                               quad_decimate=1.0,
        #                                                               refine_edges=1,
        #                                                               debug=0))

        # USB HUB控制器
        self.__uhubctl = None
        # Aruco标签
        self.tag = MyAruco()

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
                    self.intrinsics_matrix = numpy.array([[self.color_intrin.fx, 0, self.color_intrin.ppx],
                                                     [0, self.color_intrin.fy, self.color_intrin.ppy], [0, 0, 1]])
                    print("#### intrinsics_matrix : ", self.intrinsics_matrix)
                    self.distCoeffs = numpy.array([0.0, 0.0, 0.0, 0.0, 0.0])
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
        offset = [current[i] - record[i] for i in range(len(record))]
        # 2025-02-24 update by nyz st
        real_current_2 = self.get_real_angle(record[2], current[2])
        offset[2] = real_current_2 - record[2]
        # 2025-02-24 update by nyz end
        return offset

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
            avg_d = 0
            avg_rotate = 0
            start = time.time()
            # 2023.11.21 nyz update
            # while self.__is_connected:
            rz_first = None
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
                        detections = self.__detect(color)
                        avg_x += detections[0]
                        avg_y += detections[1]
                        avg_d += detections[2]
                        # 2025-02-24 update by nyz st
                        # avg_rotate += detections[5]
                        if rz_first is None:
                            rz_first = detections[5]
                            print("get_location rz_first: {0}".format(rz_first))
                            avg_rotate += detections[5]
                        else:
                            print("get_location detections[5]: {0}".format(detections[5]))
                            real_angle = self.get_real_angle(rz_first, detections[5])
                            avg_rotate += real_angle
                            print("get_location new detections[5]: {0}".format(real_angle))
                        print("get_location avg_rotate: {0}".format(avg_rotate))
                        # 2025-02-24 update by nyz end
                        cnt += 1
                        if cnt > self.__times - 1:
                            break

                if time.time() - start > timeout:
                    return None
                time.sleep(0.01)

            if self.__is_connected:
                avg_x = avg_x / self.__times
                avg_y = avg_y / self.__times
                avg_rotate = avg_rotate / self.__times
                print("avg_rotate / {0} = {1}".format(self.__times, avg_rotate))
                if fixed_depth is not None:
                    avg_d = fixed_depth
                else:
                    avg_d = avg_d / self.__times
                # target = [(avg_x - self.color_intrin.ppx) * avg_d / self.color_intrin.fx,
                #           (avg_y - self.color_intrin.ppy) * avg_d / self.color_intrin.fy,
                #           avg_rotate,
                #           avg_d]
                target = [avg_x, avg_y, avg_rotate, avg_d]
                print("get_location target: {0}".format(target))
                return target
        except Exception as err:
            raise ExecuteError(XIMAGING_ERROR_LOC_UNKNOWN,
                               "Get Realsense Apriltags Location failed with unknown error: %s." % repr(err))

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
        # image = cv2.convertScaleAbs(image, alpha=1.5, beta=0)
        # gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        ###########################################################################################
        ad = cv2.aruco.ArucoDetector(self.tag.dictionary)
        # 从图片中找出 角和index （rejected_candidates是疑似角的信息，可以再度判断，这里略过）
        # corners, ids, rejected_candidates = ad.detectMarkers(gray)
        corners_f1, ids_f1, rejected_candidates = ad.detectMarkers(image)
        corners, ids, newRejected, newStatus = ad.refineDetectedMarkers(image, self.tag.board_3, corners_f1, ids_f1, rejected_candidates)
        if len(corners) < 1:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Tags are not in the view of the camera.")
        # 将上述找到的角 和原始标准board图做比较，返回 3D世界点 和 2D世界点
        objPoints, imgPoints = self.tag.board_3.matchImagePoints(corners, ids)
        # 找中间那个标签
        for index, value in enumerate(ids):
            if value[0] == 4:
                pc_id = index
                break
            else:
                pc_id = -1
        if pc_id < 0:
            print("Central marker not directly detected.  get ids:", ids)
            objP_center = self.__rejectedImgPoints_dispose(image, corners, ids)
        else:
            center_tag_obj, center_tag_img = self.tag.board_3.matchImagePoints(corners[pc_id], ids[pc_id])
            # 计算中间标签的中心点
            objP_center = center_tag_obj.mean(axis=0)
            print("*objP_center:", objP_center)
            # imgP_center = numpy.round(center_tag_img.mean(axis=0)).astype(int)
        # 将0位移至中心点位置
        objPoints_new = objPoints - objP_center
        imgPoints_new = imgPoints
        # 计算旋转向量 和 平移向量 （pnp算法，用到相机内参矩阵和畸变系数）
        retval, rvec, tvec = cv2.solvePnP(objPoints_new, imgPoints_new, self.intrinsics_matrix, self.distCoeffs, flags=cv2.SOLVEPNP_ITERATIVE)
        R_matrix = cv2.Rodrigues(rvec)[0]   # 罗德里格斯变化 旋转向量转旋转矩阵
        euler = OrientationMethod.euler_from_matrix(R_matrix)
        # [x, y, z, rx, ry, rz]
        code_set = [tvec[0][0]*1000.0, tvec[1][0]*1000.0, tvec[2][0]*1000.0, euler[0], euler[1], euler[2]]
        ###########################################################################################
        # tags = self.at_detector.detect(gray)
        # code_set = []
        # for tag in tags:
        #     corners = [[int(tag.corners[0][0]), int(tag.corners[0][1])],  # left-bottom
        #                [int(tag.corners[1][0]), int(tag.corners[1][1])],  # right-bottom
        #                [int(tag.corners[2][0]), int(tag.corners[2][1])],  # right-top
        #                [int(tag.corners[3][0]), int(tag.corners[3][1])]]  # left-top
        #     center = [int(tag.center[0]), int(tag.center[1])]
        #     rotate = math.degrees(numpy.pi / 4 + numpy.arctan2(center[1] - corners[0][1], center[0] - corners[0][0]))
        #     code_set.append([tag.tag_id, corners, center, rotate])
        return code_set

    def __rejectedImgPoints_dispose(self, image, corners, ids):
        if [0] in ids and [8] in ids:
            id_0 = ids.tolist().index([0])
            id_8 = ids.tolist().index([8])
            p1_obj, p1_img = self.tag.board_3.matchImagePoints(corners[id_0], ids[id_0])
            p2_obj, p2_img = self.tag.board_3.matchImagePoints(corners[id_8], ids[id_8])
            objP1 = p1_obj.mean(axis=0)
            objP2 = p2_obj.mean(axis=0)
            objP_center = numpy.array([objP1, objP2]).mean(axis=0)
            print("__objP_center_08", objP_center)
            return objP_center
        elif [1] in ids and [7] in ids:
            id_1 = ids.tolist().index([1])
            id_7 = ids.tolist().index([7])
            p1_obj, p1_img = self.tag.board_3.matchImagePoints(corners[id_1], ids[id_1])
            p2_obj, p2_img = self.tag.board_3.matchImagePoints(corners[id_7], ids[id_7])
            objP1 = p1_obj.mean(axis=0)
            objP2 = p2_obj.mean(axis=0)
            objP_center = numpy.array([objP1, objP2]).mean(axis=0)
            print("__objP_center_17", objP_center)
            return objP_center
        elif [2] in ids and [6] in ids:
            id_2 = ids.tolist().index([2])
            id_6 = ids.tolist().index([6])
            p1_obj, p1_img = self.tag.board_3.matchImagePoints(corners[id_2], ids[id_2])
            p2_obj, p2_img = self.tag.board_3.matchImagePoints(corners[id_6], ids[id_6])
            objP1 = p1_obj.mean(axis=0)
            objP2 = p2_obj.mean(axis=0)
            objP_center = numpy.array([objP1, objP2]).mean(axis=0)
            print("__objP_center_26", objP_center)
            return objP_center
        elif [3] in ids and [5] in ids:
            id_3 = ids.tolist().index([3])
            id_5 = ids.tolist().index([5])
            p1_obj, p1_img = self.tag.board_3.matchImagePoints(corners[id_3], ids[id_3])
            p2_obj, p2_img = self.tag.board_3.matchImagePoints(corners[id_5], ids[id_5])
            objP1 = p1_obj.mean(axis=0)
            objP2 = p2_obj.mean(axis=0)
            objP_center = numpy.array([objP1, objP2]).mean(axis=0)
            print("__objP_center_35", objP_center)
            return objP_center
        else:
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            sharpening_kernel = numpy.array([[0, -1, 0], [-1, 3, -1], [0, 1, 0]])
            sharpenen_image = cv2.filter2D(gray, -1, sharpening_kernel)
            ad = cv2.aruco.ArucoDetector(self.tag.dictionary)
            # 从图片中找出 角和index （rejected_candidates是疑似角的信息，可以再度判断，这里略过）
            corners_f1, ids_f1, rejected_candidates = ad.detectMarkers(sharpenen_image)
            corners, ids, newRejected, newStatus = ad.refineDetectedMarkers(sharpenen_image, self.tag.board_3, corners_f1, ids_f1, rejected_candidates)
            if len(corners) < 1:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Tags are not in the view of the camera.")
            # 将上述找到的角 和原始标准board图做比较，返回 3D世界点 和 2D世界点
            objPoints, imgPoints = self.tag.board_3.matchImagePoints(corners, ids)
            # 找中间那个标签
            for index, value in enumerate(ids):
                if value[0] == 4:
                    pc_id = index
                    break
                else:
                    pc_id = -1
            if pc_id < 0:
                print("ids:", ids)
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Unable to detect the tag center.")
            else:
                center_tag_obj, center_tag_img = self.tag.board_3.matchImagePoints(corners[pc_id], ids[pc_id])
                # 计算中间标签的中心点
                objP_center = center_tag_obj.mean(axis=0)
                print("___objP_center", objP_center)
                return objP_center


    # 2024.03.29 auto teaching by NYZ start
    def get_camera_intrin(self):
        return self.intrinsics_matrix, self.distCoeffs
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

