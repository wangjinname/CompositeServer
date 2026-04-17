import numpy as np

def find_3d_transform(src_points, dst_points):
    """
    使用DLT算法计算3D到3D的变换矩阵
    """
    n = src_points.shape[0]
    A = []
    for i in range(n):
        x, y, z = src_points[i]
        u, v, w = dst_points[i]

        # 构建DLT方程
        A.append([x, y, z, 1, 0, 0, 0, 0, 0, 0, 0, 0, -u * x, -u * y, -u * z, -u])
        A.append([0, 0, 0, 0, x, y, z, 1, 0, 0, 0, 0, -v * x, -v * y, -v * z, -v])
        A.append([0, 0, 0, 0, 0, 0, 0, 0, x, y, z, 1, -w * x, -w * y, -w * z, -w])
    A = np.array(A)
    # 使用SVD求解
    U, S, Vt = np.linalg.svd(A)
    print("U:", U)
    print("S:", S)
    print("Vt:", Vt)
    print("Vt[-1]:", Vt[-1])
    H = Vt[-1].reshape(4, 4)
    return H


def get_3d_points(transform, src_point):
    src_point = np.append(src_point, 1)
    src_point = np.append(src_point, 1)
    p_3d = np.dot(transform, src_point)
    print("p_3d:", p_3d)
    print("p_3d[:3]:", p_3d[:3])
    p_3d = p_3d[:3] / p_3d[3]
    print("p_3d:", p_3d)
    return p_3d


if __name__ == "__main__":
    # 定义点集
    a_points = np.array([
        [745, 860, 1],
        [4049, 900, 1],
        [701, 4168, 1],
        [4009, 4216, 1]
    ])

    b_points = np.array([
        [602.3, 60.2, 159.3],
        [672.3, 60.2, 159.3],
        [602.3, 130.2, 159.3],
        [672.3, 130.2, 159.3]
    ])

    M_3d = find_3d_transform(a_points, b_points)
    print("\n3D变换矩阵H (4x4):")
    print(M_3d)

    jg_p = get_3d_points(M_3d, [1287, 1177])
    print("验证点结果：", jg_p)
