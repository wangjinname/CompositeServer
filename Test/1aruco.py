import cv2
import numpy as np

# 初始化相机参数和Aruco标签参数
# camera_matrix = np.eye(3)  # 相机内参矩阵，根据实际相机修改
# dist_coeffs = np.zeros(5)  # 相机畸变系数，根据实际相机修改
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_50) # 使用的Aruco字典

# 读取图像
image = cv2.imread("C:/Robot/Aruco/tag2.jpg")

# 检测Aruco标签
gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
ad = cv2.aruco.ArucoDetector(dictionary)
corners, ids, rejectedImgPoints = ad.detectMarkers(gray, dictionary)

# 如果至少检测到一个Aruco标签，计算它们的中心位置
if len(corners) > 0:
    centers = [cv2.boundingRect(c)[0:2] for c in corners]  # 获取每个标签的边界矩形的左上角坐标
    centers = np.array(centers)

    # 计算所有中心的平均值，即整个系统的中心位置
    center_position = np.mean(centers, axis=0)
    print("Aruco Tags Center:", center_position)

    # 绘制边界矩形和中心点（可选）
    for i in range(len(corners)):
        cv2.drawContours(image, [corners[i]], 0, (0, 255, 0), 3)
        cv2.circle(image, tuple(centers[i]), 5, (0, 0, 255), -1)

    # 显示结果
    cv2.imshow('Aruco Tags', image)
    cv2.waitKey(0)
    cv2.destroyAllWindows()
else:
    print("No Aruco tags detected.")