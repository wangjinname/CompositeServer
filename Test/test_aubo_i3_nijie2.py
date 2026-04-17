import math
import numpy
import sympy
from scipy.optimize import root
from Utils.unit import OrientationMethod

# 关节参数 （单位：度）
joint1 = -22.082
joint2 = -21.292
joint3 = -88.094
joint4 = 23.574
joint5 = -89.919
joint6 = -18.886


# 位姿值 验证参考
# x: -0.26816
# y: -0.01977
# z: 0.41121
# rx: -179.669
# ry: -0.198
# rz: -93.197


# joint1 = 0
# joint2 = 0
# joint3 = 0
# joint4 = 0
# joint5 = 0
# joint6 = 0


def rx_matrix(angle):
    rad = math.radians(angle)
    matrix_rx = numpy.array([
        [1, 0, 0, 0],
        [0, math.cos(rad), -math.sin(rad), 0],
        [0, math.sin(rad), math.cos(rad), 0],
        [0, 0, 0, 1]
    ])
    return matrix_rx


def ry_matrix(angle):
    rad = math.radians(angle)
    matrix_ry = numpy.array([
        [math.cos(rad), 0, math.sin(rad), 0],
        [0, 1, 0, 0],
        [-math.sin(rad), 0, math.cos(rad), 0],
        [0, 0, 0, 1]
    ])
    return matrix_ry


def rz_matrix(angle):
    rad = math.radians(angle)
    matrix_rz = numpy.array([
        [math.cos(rad), -math.sin(rad), 0, 0],
        [math.sin(rad), math.cos(rad), 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])
    return matrix_rz


arm1_matrix = numpy.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.157], [0, 0, 0, 1]])
arm2_matrix = numpy.dot(rx_matrix(90), numpy.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.127], [0, 0, 0, 1]]))
arm3_matrix = numpy.dot(numpy.array([[1, 0, 0, 0], [0, 1, 0, 0.266], [0, 0, 1, -0.1105], [0, 0, 0, 1]]), ry_matrix(180))
arm4_matrix = numpy.dot(numpy.array([[1, 0, 0, 0], [0, 1, 0, 0.2565], [0, 0, 1, -0.1025], [0, 0, 0, 1]]), ry_matrix(-180))
arm5_matrix = numpy.dot(rx_matrix(-90), numpy.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.1025], [0, 0, 0, 1]]))
arm6_matrix = numpy.dot(rx_matrix(90), numpy.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.094], [0, 0, 0, 1]]))

# 傲博i3机械臂 正解
# T1~6 = T_arm1·T(j1)  · T_arm2·T(j2) · T_arm3·T(j3) · T_arm4·T(j4) · T_arm5·T(j5) · T_arm6·T(j6)
matrix = numpy.dot(arm1_matrix, rz_matrix(joint1))  # 关节1
matrix = numpy.dot(numpy.dot(matrix, arm2_matrix), rz_matrix(joint2))  # 关节2
matrix = numpy.dot(numpy.dot(matrix, arm3_matrix), rz_matrix(joint3))  # 关节3
matrix = numpy.dot(numpy.dot(matrix, arm4_matrix), rz_matrix(joint4))  # 关节4
matrix = numpy.dot(numpy.dot(matrix, arm5_matrix), rz_matrix(joint5))  # 关节5
matrix = numpy.dot(numpy.dot(matrix, arm6_matrix), rz_matrix(joint6))  # 关节6
print("正解matrix:")
print(matrix)

end_x = matrix[0][3]
end_y = matrix[1][3]
end_z = matrix[2][3]
end_euler = OrientationMethod.euler_from_matrix(matrix)
# print("傲博i3 正解结果：")
print("x: {0}".format(end_x))
print("y: {0}".format(end_y))
print("z: {0}".format(end_z))
print("rx: {0}".format(end_euler[0]))
print("ry: {0}".format(end_euler[1]))
print("rz: {0}".format(end_euler[2]))

print("###################################################################")
###################################################################################################
# 傲博i3机械臂 逆解

# 因为末端姿态的Rz 只有 关节1 和 关节5 有关，先求解1，5两关节值
# 定义未知数 6个关节值（弧度制）
j1, j2, j3, j4, j5, j6 = sympy.symbols('j1 j2 j3 j4 j5 j6')
Tj1 = sympy.Matrix([
    [sympy.cos(j1), -sympy.sin(j1), 0, 0],
    [sympy.sin(j1), sympy.cos(j1), 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1]
])
Tj2 = sympy.Matrix([
    [sympy.cos(j2), -sympy.sin(j2), 0, 0],
    [sympy.sin(j2), sympy.cos(j2), 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1]
])
Tj3 = sympy.Matrix([
    [sympy.cos(j3), -sympy.sin(j3), 0, 0],
    [sympy.sin(j3), sympy.cos(j3), 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1]
])
Tj4 = sympy.Matrix([
    [sympy.cos(j4), -sympy.sin(j4), 0, 0],
    [sympy.sin(j4), sympy.cos(j4), 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1]
])
Tj5 = sympy.Matrix([
    [sympy.cos(j5), -sympy.sin(j5), 0, 0],
    [sympy.sin(j5), sympy.cos(j5), 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1]
])
Tj6 = sympy.Matrix([
    [sympy.cos(j6), -sympy.sin(j6), 0, 0],
    [sympy.sin(j6), sympy.cos(j6), 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1]
])

T1 = arm1_matrix * Tj1
T2 = arm2_matrix * Tj2
T3 = arm3_matrix * Tj3
T4 = arm4_matrix * Tj4
T5 = arm5_matrix * Tj5
T6 = arm6_matrix * Tj6
print("T16:")
T16 = T1 * T2 * T3 * T4 * T5 * T6
print(T16)
# T16 = sympy.Matrix(matrix)

# # T1 = T_arm1·T(j1)    T2 = T_arm2·T(j2)    T3 = T_arm3·T(j3)    ……
# # T1逆·T1~6 = T2·T3·T4·T5·T6
# print("T1逆·T1~6 ：")
# print(T1.inv() * T16)
# print("T2·T3·T4·T5·T6 ：")
# print(T2 * T3 * T4 * T5 * T6)

# 先解 1，5关节值
# def my_eq_15(x):
#     eq1_23 = -1 * numpy.cos(x[1]) + 0.00554954948555145 * numpy.sin(x[0]) + 0.00377703350872452 * numpy.cos(x[0])
#     eq2_24 = -0.094 * numpy.cos(x[1]) - 0.119 - 0.268156478573681 * numpy.sin(x[0]) + 0.0197744982040358 * numpy.cos(x[0])
#     return [eq1_23, eq2_24]
#
# x0 = numpy.array([
#     numpy.deg2rad(-22),
#     numpy.deg2rad(-89)
# ])
#
# sol = root(my_eq_15, x0)
# print("1关节值：{0}".format(sol.x[0]))
# print("5关节值：{0}".format(sol.x[1]))

# 算法2 可优化再提速
# x, y = sympy.symbols('x y')
# ret = sympy.solve([-sympy.cos(y) + 0.00554954948555145 * sympy.sin(x) + 0.00377703350872452 * sympy.cos(x),
#                    -0.094 * sympy.cos(y) - 0.119 - 0.268156478573681 * sympy.sin(x) + 0.0197744982040358 * sympy.cos(x)
#                    ], [x, y])
# print(ret)
# 1,5关节值有4种可能
# (-2.61188444127725, -1.57685985721203),
# (-2.61188444127725, 1.57685985721203),
# (-0.385403605425388, -1.56938261010078),  这个是真值
# (-0.385403605425388, 1.56938261010078)
print("1关节值：{0}".format(numpy.rad2deg(-0.385403605425388)))
print("5关节值：{0}".format(numpy.rad2deg(-1.56938261010078)))

# 再计算 2，3，4关节值
T1 = numpy.dot(arm1_matrix, rz_matrix(-22.082))
T5 = numpy.dot(arm5_matrix, rz_matrix(-89.919))
print("1~5的带参数矩阵: ")
print(T1 * T2 * T3 * T4 * T5)
# 末端位置与6关节值无关，只使用末端位置的时候，可以设6关节为任意值。 设6关节值是0
sT6 = numpy.dot(arm6_matrix, rz_matrix(0))
print("5关节的末端矩阵: ")
print(numpy.dot(matrix, numpy.linalg.pinv(sT6)))


# j2, j3, j4 = sympy.symbols('j2 j3 j4')
# ret = sympy.solve([
# 0.2565*(-0.926646779485656*sympy.sin(j2))*sympy.cos(j3) + 0.2565*(0.926646779485656*sympy.cos(j2))*sympy.sin(j3) + 0.1025*((-0.926646779485656*sympy.sin(j2))*sympy.sin(j3) - (0.926646779485656*sympy.cos(j2))*sympy.cos(j3))*sympy.sin(j4) + 0.1025*((-0.926646779485656*sympy.sin(j2))*sympy.cos(j3) + (0.926646779485656*sympy.cos(j2))*sympy.sin(j3))*sympy.cos(j4) - 0.246488043343185*sympy.sin(j2) - 0.0447360468758824 + 0.268678136,
# 0.2565*(- 0.375933167024222*sympy.cos(j2))*sympy.sin(j3) + 0.2565*(0.375933167024222*sympy.sin(j2))*sympy.cos(j3) + 0.1025*(( - 0.375933167024222*sympy.cos(j2))*sympy.sin(j3) + (0.375933167024222*sympy.sin(j2))*sympy.cos(j3))*sympy.cos(j4) + 0.1025*(-1.0*(- 0.375933167024222*sympy.cos(j2))*sympy.cos(j3) + (0.375933167024222*sympy.sin(j2))*sympy.sin(j3))*sympy.sin(j4) + 0.099998222428443*sympy.sin(j2) - 0.110270966758793 + 0.0194194571,
# 0.1025*(sympy.sin(j2)*sympy.sin(j3) + sympy.cos(j2)*sympy.cos(j3))*sympy.cos(j4) + 0.1025*(-sympy.sin(j2)*sympy.cos(j3) + sympy.sin(j3)*sympy.cos(j2))*sympy.sin(j4) + 0.2565*sympy.sin(j2)*sympy.sin(j3) + 0.2565*sympy.cos(j2)*sympy.cos(j3) + 0.266*sympy.cos(j2) + 0.157 - 0.505208581,
# ],
#                   [j2, j3, j4])
# print(ret)

def my_eq234(x):
    eqx = 0.2565 * (-0.926646779485656 * numpy.sin(x[0])) * numpy.cos(x[1]) + 0.2565 * (0.926646779485656 * numpy.cos(x[0])) * numpy.sin(x[1]) + 0.1025 * ((-0.926646779485656 * numpy.sin(x[0])) * numpy.sin(x[1]) - (0.926646779485656 * numpy.cos(x[0])) * numpy.cos(x[1])) * numpy.sin(x[2]) + 0.1025 * ((-0.926646779485656 * numpy.sin(x[0])) * numpy.cos(x[1]) + (0.926646779485656 * numpy.cos(x[0])) * numpy.sin(x[1])) * numpy.cos(x[2]) - 0.246488043343185 * numpy.sin(x[0]) - 0.0447360468758824 + 0.268678136

    eqy = 0.2565 * (- 0.375933167024222 * numpy.cos(x[0])) * numpy.sin(x[1]) + 0.2565 * (0.375933167024222 * numpy.sin(x[0])) * numpy.cos(x[1]) + 0.1025 * ((- 0.375933167024222 * numpy.cos(x[0])) * numpy.sin(x[1]) + (0.375933167024222 * numpy.sin(x[0])) * numpy.cos(x[1])) * numpy.cos(x[2]) + 0.1025 * (-1.0 * (- 0.375933167024222 * numpy.cos(x[0])) * numpy.cos(x[1]) + (0.375933167024222 * numpy.sin(x[0])) * numpy.sin(x[1])) * numpy.sin(x[2]) + 0.099998222428443 * numpy.sin(x[0]) - 0.110270966758793 + 0.0194194571

    eqz = 0.1025 * (numpy.sin(x[0]) * numpy.sin(x[1]) + numpy.cos(x[0]) * numpy.cos(x[1])) * numpy.cos(x[2]) + 0.1025 * (-numpy.sin(x[0]) * numpy.cos(x[1]) + numpy.sin(x[1]) * numpy.cos(x[0])) * numpy.sin(x[2]) + 0.2565 * numpy.sin(x[0]) * numpy.sin(x[1]) + 0.2565 * numpy.cos(x[0]) * numpy.cos(x[1]) + 0.266 * numpy.cos(x[0]) + 0.157 - 0.505208581

    return [eqx, eqy, eqz]


x234_0 = numpy.array([
    numpy.deg2rad(-21),
    numpy.deg2rad(-88),
    numpy.deg2rad(23)
])
sol = root(my_eq234, x234_0)
