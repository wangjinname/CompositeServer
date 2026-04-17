# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import time

if __name__ == "__main__":
    import sys
    import threading

    from XimagingApp.kernel.driver.robot.aubo.controller import *

    def move_joint():
        joint1 = [-3.15082073211669921875, 0.60635972023010253906,
                                   1.55604171752929687500, -0.61359870433807373047,
                                   1.57726669311523437500, 0.00437595741823315620]
        joint2 = [0.0, 0.60635972023010253906,
                                   1.55604171752929687500, -0.61359870433807373047,
                                   1.57726669311523437500, 0.00437595741823315620]
        for i in range(4):
            robot.set_joint_maxvelc((0.5, 0.5, 0.5, 0.5, 0.5, 0.5))
            robot.set_joint_maxacc((0.5, 0.5, 0.5, 0.5, 0.5, 0.5))
            if i % 2 == 1:
                robot.move_joint(tuple(joint1), issync=False)
                while True:
                    if robot.get_robot_state() != RobotStatus.Running:
                        break
                    time.sleep(0.1)
                print("move2")
            else:
                robot.move_joint(tuple(joint2), issync=False)
                while True:
                    if robot.get_robot_state() != RobotStatus.Running:
                        break
                    time.sleep(0.1)
                print("move1")
            time.sleep(1)

    def move_stop():
        for i in range(4):
            print(1111)
            input()
            robot.move_stop()

    # 系统初始化
    Auboi5Robot.initialize()

    # 创建机械臂控制类
    robot = Auboi5Robot()

    # 创建上下文
    handle = robot.create_context()

    try:
        # 链接服务器
        ip = '192.168.11.181'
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

            thred = threading.Thread(target=move_joint)
            thred.start()
            thred1 = threading.Thread(target=move_stop)
            thred1.start()
            time.sleep(15)
            thred.join()
            thred1.join()

            # 断开服务器链接
            print("disconnect")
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
