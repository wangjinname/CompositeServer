# -*- coding: utf-8 -*-
import os
import cv2
import numpy
from Utils.error import ExecuteError, XIMAGING_ERROR_EXECUTE
from Utils.unit import OrientationMethod
from XimagingApp.kernel.utils.defines import RotationType
from resources import DATA_PATH


class AutoTeaching(object):
    def __init__(self):
        self.markersX = 6  # X轴上标记的数量
        self.markersY = 4  # Y轴上标记的数量
        self.markerLength = 60  # 标记的长度，单位是像素
        self.markerSeparation = 10  # 每个标记之间的间隔，单位像素
        self.s_markerLength = 0.012  # 实际标记的长度，单位是米
        self.s_markerSeparation = 0.002  # 实际每个标记之间的间隔，单位米
        self.margins = self.markerSeparation * 4  # 标记与边界之间的间隔
        self.borderBits = 10  # 标记的边界所占的bit位数
        print("opencv version: {0}".format(cv2.__version__))
        print("opencv path: {0}".format(cv2.__file__))
        self.dictionary = None
        self.board = None
        # self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50)
        # self.board = cv2.aruco.GridBoard((self.markersX, self.markersY), self.s_markerLength, self.s_markerSeparation, self.dictionary)

    def creat_board(self, path):
        # 生成标记
        width = self.markersX * (self.markerLength + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY * (self.markerLength + self.markerSeparation) - self.markerSeparation + 2 * self.margins

        print("board ids: ", cv2.aruco.Board.getIds(self.board))
        img = cv2.aruco.Board.generateImage(self.board, (width, height), 0, 1)
        picPath = os.path.join(path, '4x6.png')
        print("picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)

    def get_board_pose_matrix(self, img, intrinsics_matrix, distCoeffs, forward_type):
        forward = RotationType.check(forward_type)
        print("-----------------------------------------")
        ad = cv2.aruco.ArucoDetector(self.dictionary)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected_candidates = ad.detectMarkers(gray)  # 从图片中找出 角和index （rejected_candidates是疑似角的信息，可以再度判断，这里略过）
        if len(corners) < 1:
            raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Teaching board not in the view of the camera.")
        objPoints, imgPoints = self.board.matchImagePoints(corners, ids)  # 将上述找到的角 和原始标准board图做比较，返回 3D世界点 和 2D世界点，供后期pnp使用
        # Find pose
        retval, rvec, tvec = cv2.solvePnP(objPoints, imgPoints, intrinsics_matrix, distCoeffs, flags=cv2.SOLVEPNP_ITERATIVE)
        R_matrix = cv2.Rodrigues(rvec)[0]
        print("R_matrix : {0}".format(R_matrix))
        euler = OrientationMethod.euler_from_matrix(R_matrix)
        print("euler : {0}".format(euler))
        markersOfBoardDetected = len(objPoints) / 4
        axisLength = 0.5 * (min(self.markersX, self.markersY) * (self.s_markerLength + self.s_markerSeparation) + self.s_markerSeparation)
        if retval is True and markersOfBoardDetected > 0:
            # 保存图片
            # pose_img = cv2.drawFrameAxes(img, intrinsics_matrix, distCoeffs, rvec, tvec, axisLength)
            # path = os.path.join(DATA_PATH, "board_pose.jpg")
            # cv2.imwrite(path, pose_img)

            pose_matrix = numpy.array([
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0]
            ])
            pose_matrix[0:3, 0:3] = cv2.Rodrigues(rvec)[0]
            pose_matrix[0][3] = tvec[0][0]
            pose_matrix[1][3] = tvec[1][0]
            pose_matrix[2][3] = tvec[2][0]
            print("pose_matrix : {0}".format(pose_matrix))

            # 从0标签点转到图片中心
            center_matrix = numpy.array([
                [1.0, 0.0, 0.0, 0.041],
                [0.0, 1.0, 0.0, 0.027],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0]
            ])
            pose_matrix_center = numpy.dot(pose_matrix, center_matrix)
            xiuzheng = 0
            if forward == RotationType.Forward0 or forward_type == RotationType.Forward180:
                xiuzheng = -90
            elif forward == RotationType.Forward90 or forward_type == RotationType.Forward270:
                xiuzheng = 0
            else:
                raise ExecuteError(XIMAGING_ERROR_EXECUTE, "Unsupported forward type")
            xiuzheng_rz = OrientationMethod.euler_matrix(0, 0, xiuzheng)
            pose_matrix_center = numpy.dot(pose_matrix_center, xiuzheng_rz)
            print("pose_matrix_center : {0}".format(pose_matrix_center))
            tvec_center = numpy.array([
                [pose_matrix_center[0][3]],
                [pose_matrix_center[1][3]],
                [pose_matrix_center[2][3]]
            ])
            pose_img = cv2.drawFrameAxes(img, intrinsics_matrix, distCoeffs, rvec, tvec_center, axisLength)
            path = os.path.join(DATA_PATH, "board_pose.jpg")
            cv2.imwrite(path, pose_img)
            return pose_matrix_center
        else:
            path = os.path.join(DATA_PATH, "board_pose.jpg")
            cv2.imwrite(path, img)
            return None



