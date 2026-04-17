import cv2
import numpy

from Utils.unit import OrientationMethod


class MyAruco(object):

    def __init__(self):
        # 标记阵列大小
        self.markersX_1 = 1  # X轴上标记的数量 单个标签
        self.markersY_1 = 1  # Y轴上标记的数量 单个标签
        self.markersX_2 = 2  # X轴上标记的数量 2*2的标签阵列
        self.markersY_2 = 2  # Y轴上标记的数量 2*2的标签阵列
        self.markersX_3 = 3  # X轴上标记的数量 3*3的标签阵列
        self.markersY_3 = 3  # Y轴上标记的数量 3*3的标签阵列
        self.markersX_l9 = 9  # X轴上标记的数量 9*1的标签阵列
        self.markersY_l9 = 1  # Y轴上标记的数量 9*1的标签阵列

        self.markerLength_1 = 120  # 单个标记的长度，单位是像素
        self.markerLength_2 = 80  # 2*2阵列中，单个标记的长度。单位是像素
        self.markerLength_3 = 40  # 3*3阵列中，单个标记的长度。单位是像素

        self.markerSeparation = 10  # 每个标记之间的间隔，单位像素

        self.s_markerLength_1 = 0.024  # 实际标记的长度，单位是米
        self.s_markerLength_2 = 0.016  # 实际标记的长度，单位是米
        self.s_markerLength_3 = 0.0085  # 实际标记的长度，单位是米

        self.s_markerSeparation = 0.0022  # 实际每个标记之间的间隔，单位米
        self.margins = self.markerSeparation * 4  # 标记与边界之间的间隔
        self.borderBits = 10  # 标记的边界所占的bit位数

        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50)

        self.board_1 = cv2.aruco.GridBoard((self.markersX_1, self.markersY_1), self.s_markerLength_1, self.s_markerSeparation, self.dictionary)
        self.board_2 = cv2.aruco.GridBoard((self.markersX_2, self.markersY_2), self.s_markerLength_2, self.s_markerSeparation, self.dictionary)
        self.board_3 = cv2.aruco.GridBoard((self.markersX_3, self.markersY_3), self.s_markerLength_3, self.s_markerSeparation, self.dictionary)
        self.board_l9 = cv2.aruco.GridBoard((self.markersX_l9, self.markersY_l9), self.s_markerLength_3, self.s_markerSeparation, self.dictionary)

        self.intrinsics_matrix = numpy.array([[605.33807373, 0.0, 322.38720703],
                                              [0.0, 604.79980469, 252.46781921],
                                              [0.0, 0.0, 1.0]])
        self.distCoeffs = numpy.array([0.0, 0.0, 0.0, 0.0, 0.0])

    def creat_board_1(self):
        # 生成标记
        width = self.markersX_1 * (self.markerLength_1 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY_1 * (self.markerLength_1 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        print(width)
        print(height)
        print("board ids: ", cv2.aruco.Board.getIds(self.board_1))
        img = cv2.aruco.Board.generateImage(self.board_1, (width, height), 0, 1)
        # picPath = os.path.join(DATA_PATH, '4x6.png')
        picPath = "C:\\Robot\\Aruco\\1.png"
        print("picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)

    def creat_board_2(self):
        # 生成标记
        width = self.markersX_2 * (self.markerLength_2 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY_2 * (self.markerLength_2 + self.markerSeparation) - self.markerSeparation + 2 * self.margins

        print("board ids: ", cv2.aruco.Board.getIds(self.board_2))
        img = cv2.aruco.Board.generateImage(self.board_2, (width, height), 0, 1)
        picPath = "C:\\Robot\\Aruco\\2.png"
        print("picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)

    def creat_board_3(self):
        # 生成标记
        width = self.markersX_3 * (self.markerLength_3 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY_3 * (self.markerLength_3 + self.markerSeparation) - self.markerSeparation + 2 * self.margins

        print("board ids: ", cv2.aruco.Board.getIds(self.board_3))
        img = cv2.aruco.Board.generateImage(self.board_3, (width, height), 0, 1)
        picPath = "C:\\Robot\\Aruco\\3.png"
        print("picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)

    def creat_board_line_9(self):
        # 生成标记
        width = self.markersX_l9 * (self.markerLength_3 + self.markerSeparation) - self.markerSeparation + 2 * self.margins
        height = self.markersY_l9 * (self.markerLength_3 + self.markerSeparation) - self.markerSeparation + 2 * self.margins

        print("board ids: ", cv2.aruco.Board.getIds(self.board_l9))
        img = cv2.aruco.Board.generateImage(self.board_l9, (width, height), 0, 1)
        picPath = "C:\\Robot\\Aruco\\L9.png"
        print("picPath : {0}".format(picPath))
        cv2.imwrite(picPath, img)

    def detect(self, image):
        """
            获取标签数据
            :param image:
            :return:
        """
        ad = cv2.aruco.ArucoDetector(self.dictionary)
        corners, ids, rejected_candidates = ad.detectMarkers(image)
        # print("detectMarkers ids: ", ids)
        # print("detectMarkers corners: ", corners)

        ###########################################################################################
        ###########################################################################################
        # print("refineDetectedMarkers")
        refinedCorners, refinedIds, newRejected, newStatus = ad.refineDetectedMarkers(image, self.board_3, corners, ids, rejected_candidates)
        # print(" *** refinedCorners:", refinedCorners)
        # print(" *** refinedIds:", refinedIds)
        # print(" *** newRejected:", newRejected)
        # print(" *** newStatus:", newStatus)

        retval, rvec, tvec = cv2.aruco.estimatePoseBoard(
            refinedCorners,
            refinedIds,
            self.board_3,
            self.intrinsics_matrix,
            self.dist_coeffs,
            None,
            None
        )
        print("retval: ", retval)
        print("rvec: ", rvec)
        print("tvec: ", tvec)
        ###########################################################################################
        ###########################################################################################

        # if len(corners) < 1:
        #     print("Tags are not in the view of the camera.")
        #     raise
        # print("ids：", ids)
        # # 找中心
        # id = -1
        # for index, value in enumerate(ids):
        #     if value[0] == 4:
        #         id = index
        #         break
        # if id < 0:
        #     # print("rejected_candidates: ", rejected_candidates)
        #     self.__rejectedImgPoints_dispose(image, corners, ids)
        # else:
        #     # 4点求中心点
        #     # 找中间那个标签
        #     objPs_c, imgPs_c = self.board_3.matchImagePoints(corners[id], ids[id])
        #     objP_center = objPs_c.mean(axis=0)
        #     imgP_center = numpy.round(imgPs_c.mean(axis=0)).astype(int)
        # print("objP_center:", objP_center)
        # print("imgP_center:", imgP_center)
        #
        # # 将上述找到的角 和原始标准board图做比较，返回 3D世界点 和 2D世界点
        # objPoints, imgPoints = self.board_3.matchImagePoints(corners, ids)
        # # print("objPoints:", objPoints)
        # # print("imgPoints:", imgPoints)
        # objPoints_new = objPoints - objP_center
        # imgPoints_new = imgPoints
        # # print("objPoints_new:", objPoints_new)
        # # print("imgPoints_new:", imgPoints_new)
        #
        # # 根据上面找到的标签的4角计算中心点的 实际坐标和图像坐标 objP1 imgP1
        # # 把objP1 imgP1 分别加在 objPoints, imgPoints的 [0] 位置，其他的都往后移
        # # 计算旋转向量 和 平移向量 （pnp算法，用到相机内参矩阵和畸变系数）
        # # retval, rvec, tvec = cv2.solvePnP(objPoints_new, imgPoints_new, self.intrinsics_matrix, self.distCoeffs, flags=cv2.SOLVEPNP_ITERATIVE)
        # # R_matrix = cv2.Rodrigues(rvec)[0]   # 罗德里格斯变化 旋转向量转旋转矩阵
        # # euler = OrientationMethod.euler_from_matrix(R_matrix)
        # # # [x, y, z, rx, ry, rz]
        # # code_set = [tvec[0][0]*1000.0, tvec[1][0]*1000.0, tvec[2][0]*1000.0, euler[0], euler[1], euler[2]]
        # # return code_set

    def __rejectedImgPoints_dispose(self, image, corners, ids):
        if [0] in ids and [8] in ids:
            print("08")
            id_0 = ids.tolist().index([0])
            id_8 = ids.tolist().index([8])
            p1_obj, p1_img = self.board_3.matchImagePoints(corners[id_0], ids[id_0])
            p2_obj, p2_img = self.board_3.matchImagePoints(corners[id_8], ids[id_8])
            objP1 = p1_obj.mean(axis=0)
            objP2 = p2_obj.mean(axis=0)
            objP_center = numpy.array([objP1, objP2]).mean(axis=0)
            print("__objP_center", objP_center)
            return objP_center
        elif [1] in ids and [7] in ids:
            print("17")
            id_1 = ids.tolist().index([1])
            id_7 = ids.tolist().index([7])
            p1_obj, p1_img = self.board_3.matchImagePoints(corners[id_1], ids[id_1])
            p2_obj, p2_img = self.board_3.matchImagePoints(corners[id_7], ids[id_7])
            objP1 = p1_obj.mean(axis=0)
            objP2 = p2_obj.mean(axis=0)
            objP_center = numpy.array([objP1, objP2]).mean(axis=0)
            print("__objP_center", objP_center)
            return objP_center
        elif [2] in ids and [6] in ids:
            print("26")
            id_2 = ids.tolist().index([2])
            id_6 = ids.tolist().index([6])
            p1_obj, p1_img = self.board_3.matchImagePoints(corners[id_2], ids[id_2])
            p2_obj, p2_img = self.board_3.matchImagePoints(corners[id_6], ids[id_6])
            objP1 = p1_obj.mean(axis=0)
            objP2 = p2_obj.mean(axis=0)
            objP_center = numpy.array([objP1, objP2]).mean(axis=0)
            print("__objP_center", objP_center)
            return objP_center
        elif [3] in ids and [5] in ids:
            print("35")
            id_3 = ids.tolist().index([3])
            id_5 = ids.tolist().index([5])
            p1_obj, p1_img = self.board_3.matchImagePoints(corners[id_3], ids[id_3])
            p2_obj, p2_img = self.board_3.matchImagePoints(corners[id_5], ids[id_5])
            objP1 = p1_obj.mean(axis=0)
            objP2 = p2_obj.mean(axis=0)
            objP_center = numpy.array([objP1, objP2]).mean(axis=0)
            print("__objP_center", objP_center)
            return objP_center
        else:
            print("else")
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            sharpening_kernel = numpy.array([[0, -1, 0], [-1, 3, -1], [0, 1, 0]])
            sharpenen_image = cv2.filter2D(gray, -1, sharpening_kernel)
            ad = cv2.aruco.ArucoDetector(self.dictionary)
            corners, ids, rejected_candidates = ad.detectMarkers(image)


aruco = MyAruco()
# aruco.creat_board_1()
# aruco.creat_board_2()

# 用3*3的标签
# aruco.creat_board_3()
# aruco.creat_board_line_9()

image = cv2.imread("C:/Robot/Aruco/tag3.jpg")
# gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
# cv2.imshow("gray", gray)
# sharpening_kernel = numpy.array([[0, -1, 0], [-1, 3, -1], [0, 1, 0]])
# sharpenen_image = cv2.filter2D(gray, -1, sharpening_kernel)
# cv2.imshow("sharpenen_image", sharpenen_image)
# cv2.waitKey(0)
# aruco.detect(sharpenen_image)
# cv2.destryoyAllWindows()
aruco.detect(image)
