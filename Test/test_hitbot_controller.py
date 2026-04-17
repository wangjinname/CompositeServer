# -*- coding: utf-8 -*-
import math
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')


if __name__ == "__main__":
    import time

    from RobotModule.robot.hitbot import Hitbot

    config = {"address": {"card_number": 48, "generation": 1, "z_travel": 210},
              "robot_detail": "zarm2442", "collision": 6}

    robot_id = 48
    robot = Hitbot(config)
    print('initialize')
    robot.initialize()
    print('connect')
    robot.connect()
    print('robot_startup')
    robot.robot_startup()

    waypoint = robot.get_current_waypoint()
    print(waypoint)
    waypoint = {'joint': [-0.23999960327148437, 0.1856043206862122, 0.4243453916426221, -0.801991010935579],
                'pos': [0.3417538146972656, 0.22759640502929687, -0.23999960327148437],
                'ori': [0.9999920754475651, 0.0, 0.0, 0.0039810855392837345]}
    robot.move_joint(waypoint['joint'], waypoint['pos'], waypoint['ori'])
    time.sleep(0.1)

    waypoint = {'joint': [-0.13999960327148437, 0.3856043206862122, 0.6243453916426221, -0.801991010935579],
                'pos': [0.3417538146972656, 0.22759640502929687, -0.23999960327148437],
                'ori': [0.9999920754475651, 0.0, 0.0, 0.0039810855392837345]}
    robot.move_joint(waypoint['joint'], waypoint['pos'], waypoint['ori'])
    time.sleep(0.1)

    waypoint = {'joint': [-0.23999960327148437, 0.1856043206862122, 0.4243453916426221, -0.801991010935579],
                'pos': [0.3801567993164062, 0.15516400146484374, -0.23999960327148437],
                'ori': [0.9953936047951659, 0.0, 0.0, -0.09587268397664196]}
    robot.move_line(waypoint['joint'], waypoint['pos'], waypoint['ori'])
    time.sleep(0.1)

    robot.disconnect()


# import subprocess
# import os
#
# p = subprocess.Popen("sudo python3.6 start_server.py", shell=True, stdout=subprocess.PIPE, bufsize=1, encoding='utf-8',
#                      cwd="/home/ximaging/Server/Backend/CompositeServer/RobotModule/robot/hitbot/hitbot_server")
# # 等待录音完成
# p.wait()
# result = p.communicate()[0]
# print(result)

