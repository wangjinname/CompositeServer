import cv2
import numpy as np

from Utils.unit import OrientationMethod


class CameraModel(object):
    def __init__(self):
        # 相机内参矩阵和畸变矩阵
        self.camera_K = None
        self.camera_D = None
        # 相机相对于世界坐标系的旋转矩阵和平移向量
        self.r_matrix = None    # 旋转矩阵
        self.t_vec = None       # 平移向量

        self.r_vec = None
        self.r_inv = None       # self.r_matrix 的逆矩阵，事先算好方便使用

        # 内参
        self.fx = None
        self.fy = None
        self.Cx = None
        self.Cy = None

        self.K_inv = None

        # 世界坐标系下相机坐标系原点的真实坐标
        self.Pw_Oc = None

        # 标定点各坐标系坐标
        self.pixel_coords = None
        self.world_coords = None
        self.camera_coords = None

        # 标定平面的平面方程参数 （Ax + By + Cz + D = 0） [A, B, C, D]
        # 平面方程的[A, B, C] 就是法向量
        self.plane_coeffs = None

    def build(self, K, D):
        self.camera_K = K
        self.camera_D = D
        self.fx = K[0][0]
        self.fy = K[1][1]
        self.Cx = K[0][2]
        self.Cy = K[1][2]
        # 内参逆矩阵
        self.K_inv = np.linalg.inv(self.camera_K)

    def calc_extrinsics(self, world_coords, pixel_coords):
        print("world_coords: {0}".format(world_coords))
        print("pixel_coords: {0}".format(pixel_coords))
        # pnp算法 + 罗德里格斯公式 得到
        # pnp算法得到的r_vec，t_vec 含义： Pc = r_matrix @ Pw + t_vec; 将Pc的原点 [0,0,0]代入，求出相机原点在世界坐标下的位置
        ret, self.r_vec, self.t_vec = cv2.solvePnP(world_coords, pixel_coords, self.camera_K, self.camera_D)
        self.r_matrix = cv2.Rodrigues(self.r_vec)[0]
        self.r_inv = np.linalg.inv(self.r_matrix)
        self.world_coords = world_coords
        self.pixel_coords = pixel_coords
        # 计算世界坐标拟合平面的参数
        self.calc_plane_coeffs_new()
        # 相机坐标系原点在世界坐标系下的坐标
        self.Pw_Oc = - self.r_inv @ self.t_vec
        print("t_vec : {0}".format(self.t_vec))
        print("Pw_Oc : {0}".format(self.Pw_Oc))

    def calc_plane_coeffs_new(self):
        """
        计算拟合平面，暴力平均法
        :return:
        """
        points = self.world_coords.copy()
        points_rot = np.vstack((points[3:], points[:3]))
        center = np.mean(points, axis=0)
        vec1 = points - points_rot
        vec2 = points - center
        normal_vectors = []
        for i in range(4):
            tmp = np.cross(vec1[i], vec2[i])
            tmp = tmp / np.linalg.norm(tmp)
            if np.all(np.isclose(tmp, np.zeros(3))):
                continue
            else:
                normal_vectors.append(tmp.tolist())
        # 平均一下 求得法向量
        normal_vector = np.mean(normal_vectors, axis=0)
        # 将中心点带入平面方程 Ax + By + Cz + D = 0 法向量就是ABC
        d = -1 * np.sum(center * normal_vector)
        self.plane_coeffs = np.hstack((normal_vector, [d]))
        print("plane_coeffs : {0}".format(self.plane_coeffs))




# 相机内参
camera_K = [[1.812845572454040393e+03, 0.000000000000000000e+00, 1.233725443240372897e+03],
            [0.000000000000000000e+00, 1.810642026792043225e+03, 1.004737319568454495e+03],
            [0.000000000000000000e+00, 0.000000000000000000e+00, 1.000000000000000000e+00]]

# 相机畸变参数
camera_D = [-1.634592112494819005e-01,
            9.888468950783192712e-02,
            -3.695004100650855485e-04,
            -3.946926397530730463e-03,
            -3.089649789056021084e-02]

# 相机标定的4个点
world_coords = [[-490.279, -46.102, -86.644],
                [-518.055, -72.809, -86.489],
                [-468.440, -118.457, -86.777],
                [-444.829, -94.626, -86.983]]

# 相机标定的4个点 对应的相片坐标
pixel_coords = [[812.0, 604.0],
                [706.0, 697.0],
                [1636.0, 720.0],
                [1554.0, 633.0]]

# 计算相机
camera_K = np.array(camera_K, dtype=np.float32)
camera_D = np.array(camera_D, dtype=np.float32)
camera_model = CameraModel()
camera_model.build(camera_K, camera_D)
world_coords = np.array(world_coords, dtype=np.float32)
pixel_coords = np.array(pixel_coords, dtype=np.float32)
R_camera_matrix = camera_model.calc_extrinsics(world_coords, pixel_coords)

# 培养基平面模型


