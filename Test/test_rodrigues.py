import numpy
import math
import copy

from Utils.unit import OrientationMethod


def normalization(data):
    _data = numpy.array(data)
    norm = numpy.linalg.norm(_data)
    return _data / norm


def get_rotation_matrix(vector_before, vector_after):
    vb = normalization(vector_before)
    va = normalization(vector_after)
    print(vb, va)

    vs = numpy.cross(vb, va)
    v = normalization(vs)
    ca = numpy.dot(vb, va)

    scale = 1 - ca
    vt = [v[i] * scale for i in range(len(v))]

    rotation_matrix = numpy.identity(4)
    rotation_matrix[0, 0] = vt[0] * v[0] + ca
    rotation_matrix[1, 1] = vt[1] * v[1] + ca
    rotation_matrix[2, 2] = vt[2] * v[2] + ca

    vt[0] *= v[1]
    vt[2] *= v[0]
    vt[1] *= v[2]

    rotation_matrix[0, 1] = vt[0] - vs[2]
    rotation_matrix[0, 2] = vt[2] + vs[1]
    rotation_matrix[1, 0] = vt[0] + vs[2]
    rotation_matrix[1, 2] = vt[1] - vs[0]
    rotation_matrix[2, 0] = vt[2] - vs[1]
    rotation_matrix[2, 1] = vt[1] + vs[0]

    return rotation_matrix


p1 = [-0.489074, -0.10824, 0.161696]
p2 = [-0.483034, -0.161774, 0.121796]
p3 = [-0.484968, -0.131345, 0.148114]

p1t = [-0.50259, 0.01160, 0.25094]
p2t = [-0.49655, -0.04197, 0.21104]
p3t = [-0.499905, -0.010182, 0.235271]

vector1 = [p2[i] - p1[i] for i in range(len(p1))]
vector2 = [p3[i] - p1[i] for i in range(len(p1))]

print(vector1, vector2)

matrix1 = get_rotation_matrix(vector1, vector2)
euler = OrientationMethod.euler_from_matrix(matrix1)  # 计算姿态偏差
print("matrix1: %s" % matrix1)
print("euler1: %s" % euler)

# matrix = OrientationMethod.euler_matrix(176.356, 51.575, 73.466)
matrix2 = OrientationMethod.euler_matrix(155.260, 49.074, 65.059)  # 原始姿态
print("matrix2: %s" % matrix2)

euler3 = [153.387, 49.465, 63.632]
matrix3 = OrientationMethod.euler_matrix(euler3[0], euler3[1], euler3[2])  # 目标姿态
print("matrix3: %s" % matrix3)

matrix4 = numpy.dot(matrix1, matrix2)  # 在计算姿态偏差的基础上旋转到机械臂末端空间上的姿态

print("matrix4: %s" % matrix4)
euler = OrientationMethod.euler_from_matrix(matrix4)
print("计算欧拉角: %s" % euler)
print("结果欧拉角: %s" % euler3)


import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

matplotlib.use('TkAgg')
matplotlib.rcParams['font.sans-serif'] = ['SimHei']

fig = plt.figure()
ax = fig.add_subplot(projection='3d')

vb_start_point = np.array(p1)
vb_end_point = np.array(p2)

ax.quiver(vb_start_point[0], vb_start_point[1], vb_start_point[2],
          vb_end_point[0], vb_end_point[1], vb_end_point[2],
          arrow_length_ratio=0.001)

va_start_point = np.array(p1)
va_end_point = np.array(p3)

ax.quiver(va_start_point[0], va_start_point[1], va_start_point[2],
          va_end_point[0], va_end_point[1], va_end_point[2],
          arrow_length_ratio=0.001)

vbt_start_point = np.array(p1t)
vbt_end_point = np.array(p2t)

ax.quiver(vbt_start_point[0], vbt_start_point[1], vbt_start_point[2],
          vbt_end_point[0], vbt_end_point[1], vbt_end_point[2],
          arrow_length_ratio=0.001)

vat_start_point = np.array(p1t)
vat_end_point = np.array(p3t)

ax.quiver(vat_start_point[0], vat_start_point[1], vat_start_point[2],
          vat_end_point[0], vat_end_point[1], vat_end_point[2],
          arrow_length_ratio=0.001)

plt.show()







