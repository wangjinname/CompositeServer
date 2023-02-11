import numpy
import math

# epsilon for testing whether a number is close to zero
_EPS = numpy.finfo(float).eps * 4.0


def quaternion_matrix(quaternion):
    """
        Return homogeneous rotation matrix from quaternion.
    """

    q = numpy.array(quaternion[:4], dtype=numpy.float64, copy=True)
    nq = numpy.dot(q, q)
    if nq < _EPS:
        return numpy.identity(4)
    q *= math.sqrt(2.0 / nq)
    q = numpy.outer(q, q)
    return numpy.array((
        (1.0 - q[1, 1] - q[2, 2], q[0, 1] - q[2, 3], q[0, 2] + q[1, 3], 0.0),
        (q[0, 1] + q[2, 3], 1.0 - q[0, 0] - q[2, 2], q[1, 2] - q[0, 3], 0.0),
        (q[0, 2] - q[1, 3], q[1, 2] + q[0, 3], 1.0 - q[0, 0] - q[1, 1], 0.0),
        (0.0, 0.0, 0.0, 1.0)
    ), dtype=numpy.float64)


if __name__ == "__main__":
    import sys
    sys.path.insert(1, "/home/ximaging/CompositeServer/")
    sys.path.insert(1, "/home/ximaging/CompositeServer/XimagingApp/kernel/driver/robot/aubo/")

    from controller import *

    # 系统初始化
    Auboi5Robot.initialize()

    # 创建机械臂控制类
    robot = Auboi5Robot()

    # 创建上下文
    handle = robot.create_context()

    try:
        # 链接服务器
        ip = '192.168.193.20'
        port = 8899
        result = robot.connect(ip, port)
        if result != RobotErrorType.RobotError_SUCC:
            print("connect server{0}:{1} failed.".format(ip, port))
        else:
            # 上电
            robot.robot_startup()

            # 设置碰撞等级
            robot.set_collision_class(7)

            # 初始化全局配置文件
            robot.init_profile()

            data = robot.get_current_waypoint()
            print(data)

            rotation_matrix = quaternion_matrix(data["ori"])
            rotation_matrix[0][3] = data["pos"][0]
            rotation_matrix[1][3] = data["pos"][1]
            rotation_matrix[2][3] = data["pos"][2]
            print(rotation_matrix.tolist())

            # 断开服务器链接
            robot.disconnect()
    except RobotError as e:
        print("robot Event:{0}".format(e))

    finally:
        # 断开服务器链接
        if robot.connected:
            # 断开机械臂链接
            robot.disconnect()
        # 释放库资源
        Auboi5Robot.uninitialize()
        print("{0} test completed.".format(Auboi5Robot.get_local_time()))
