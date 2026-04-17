import inspect
import math
import cv2
import os
from Utils.unit import OrientationMethod

from matplotlib.pyplot import imshow

from resources import DATA_PATH
import pyrealsense2 as rs
import numpy as np
import matplotlib.pyplot as plt
from RobotModule.camera.Realsense.realsense_localization import RealsenseLocalization
# import apriltag

print("opencv version: {0}".format(cv2.__version__))
print("opencv path: {0}".format(cv2.__file__))

class MyAruco(object):

    def __init__(self):
        self.markersX = 6  # X轴上标记的数量
        self.markersY = 4  # Y轴上标记的数量
        self.markerLength = 60  # 标记的长度，单位是像素
        self.markerSeparation = 10  # 每个标记之间的间隔，单位像素
        self.s_markerLength = 0.012  # 实际标记的长度，单位是米
        self.s_markerSeparation = 0.002  # 实际每个标记之间的间隔，单位米
        self.margins = self.markerSeparation * 4  # 标记与边界之间的间隔
        self.borderBits = 10  # 标记的边界所占的bit位数
        self.showImage = True
        # self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50)

        self.board = cv2.aruco.GridBoard((self.markersX, self.markersY), self.s_markerLength, self.s_markerSeparation, self.dictionary)

    def creat_board(self):
        # 生成标记
        width = self.markersX * (self.markerLength + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY * (self.markerLength + self.markerSeparation) - self.markerSeparation + 2 * self.margins

        print("board ids: ", cv2.aruco.Board.getIds(self.board))
        img = cv2.aruco.Board.generateImage(self.board, (width, height), 0, 1)
        picPath = os.path.join(DATA_PATH, '4x6.png')
        print("picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)
        print("img : {0}".format(img))

    def read_board(self, img):
        # parameters = cv2.aruco.DetectorParameters()
        print("img : {0}".format(img))
        ad = cv2.aruco.ArucoDetector(self.dictionary)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected_candidates = ad.detectMarkers(gray)
        print("read corners: {0}".format(corners))
        print("read ids: {0}".format(ids))
        print("read rejected_candidates: {0}".format(rejected_candidates))

    def draw_board(self, img):
        ad = cv2.aruco.ArucoDetector(self.dictionary)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected_candidates = ad.detectMarkers(gray)
        print("draw corners: {0}".format(corners))
        print("draw ids: {0}".format(ids))
        print("draw rejected_candidates: {0}".format(rejected_candidates))
        color_image = cv2.aruco.drawDetectedMarkers(img, corners, ids)
        path = os.path.join(DATA_PATH, 'draw_board.jpg')
        cv2.imwrite(path, color_image)

    def draw_board_pose(self, img, intrinsics_matrix, distCoeffs, filename=None):
        ad = cv2.aruco.ArucoDetector(self.dictionary)
        # gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected_candidates = ad.detectMarkers(img)  # 从图片中找出 角和index （rejected_candidates是疑似角的信息，可以再度判断，这里略过）
        # Get object and image points for the solvePnP function
        objPoints, imgPoints = self.board.matchImagePoints(corners, ids)    # 将上述找到的角 和原始标准board图做比较，返回 3D世界点 和 2D世界点，供后期pnp使用

        # Find pose
        retval, rvec, tvec = cv2.solvePnP(objPoints, imgPoints, intrinsics_matrix, distCoeffs, flags=cv2.SOLVEPNP_ITERATIVE)
        print("rvec : {0}".format(rvec))
        R_matrix = cv2.Rodrigues(rvec)[0]
        print("R_matrix : {0}".format(R_matrix))
        euler = OrientationMethod.euler_from_matrix(R_matrix)
        print("euler : {0}".format(euler))

        print("tvec : {0}".format(tvec))
        markersOfBoardDetected = len(objPoints) / 4
        print("-------------------------------")

        # Draw results
        axisLength = 0.5 * (min(self.markersX, self.markersY) * (self.s_markerLength + self.s_markerSeparation) + self.s_markerSeparation)
        print("axisLength : {0}".format(axisLength))
        if retval and markersOfBoardDetected > 0:
            pose_img = cv2.drawFrameAxes(img, intrinsics_matrix, distCoeffs, rvec, tvec, axisLength)
            if filename is not None:
                path = os.path.join(DATA_PATH, filename)
                cv2.imwrite(path, pose_img)
            # plt.imshow(pose_img)
            # plt.show()
        else:
            print("draw_board_pose error")



# realsense = rs.pipeline()
# rs = RealsenseLocalization()
# rs.initialize(1, None)
# rs_intrinsics_matrix = np.array(rs.get_rs_intrinsics_matrix())
rs_intrinsics_matrix = np.array([[603.92767334, 0, 319.50933838], [0, 602.86462402, 235.32063293], [0, 0, 1]])
rs_distCoeffs = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

camera = RealsenseLocalization()
camera.initialize(1)

aruco = MyAruco()
# aruco.creat_board()
# imagePath = os.path.join(DATA_PATH, 'camera.jpg')
# test_img = cv2.imread(imagePath)
test_img = camera.get_image()
aruco.draw_board_pose(test_img, rs_intrinsics_matrix, rs_distCoeffs, 'temp.jpg')

# imagePath = os.path.join(DATA_PATH, 'rz2.jpg')
# test_img = cv2.imread(imagePath)
# aruco.draw_board_pose(test_img, rs_intrinsics_matrix, rs_distCoeffs, 'RTrz2.jpg')
#
# imagePath = os.path.join(DATA_PATH, 'rz3.jpg')
# test_img = cv2.imread(imagePath)
# aruco.draw_board_pose(test_img, rs_intrinsics_matrix, rs_distCoeffs, 'RTrz3.jpg')





# obj = cv2.aruco
# print("cv2.aruco : ", dir(obj))

# 获取 cv2.aruco 类中所有的方法名
# methods = [attr for attr in dir(cv2.aruco) if callable(getattr(cv2.aruco, attr)) and not isinstance(getattr(cv2.aruco, attr), (type, classmethod, staticmethod))]
# print("cv2.aruco的所有方法：", methods)
# methods = [attr for attr in dir(cv2.aruco.Board) if callable(getattr(cv2.aruco.Board, attr)) and not isinstance(getattr(cv2.aruco.Board, attr), (type, classmethod, staticmethod))]
# print("cv2.aruco.Board的所有方法：", methods)
# methods = [attr for attr in dir(cv2.aruco.GridBoard) if callable(getattr(cv2.aruco.GridBoard, attr)) and not isinstance(getattr(cv2.aruco.GridBoard, attr), (type, classmethod, staticmethod))]
# print("cv2.aruco.ArucoDetector的所有方法：", methods)
#








