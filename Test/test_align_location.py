# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import numpy
import math
from Utils.unit import OrientationMethod

camera_mounting_rotation = OrientationMethod.euler_matrix(0.0, 0.0, 90)

r_range = 0.65
p_range = 0.15
camera_dis = 143
max_align_times = 6
align_times = 0
while True:
    align_times += 1
    if align_times > max_align_times:
        raise ExecuteError(XIMAGING_ERROR_LOC_ILLEGAL_LOCATION, "Too much align times")
    print("The %s times align" % align_times)
    # offset = self.get_location_offset(area)
    offset = [1.0, 0.0, 15.0, 0.0]
    if abs(offset[2]) < r_range and abs(offset[0]) < p_range and abs(offset[1]) < p_range:
        print("match range")
        break
    print("rotate_loc: %s" % offset)
    rotate_loc = offset[2]
    rotate_loc = rotate_loc * 0.98
    if abs(rotate_loc) >= 0:
        # 获取当前位置信息
        # current_pos = self.robot.get_current_waypoint()
        current_pos = {"joint": [3.635607957839966, 0.6665413379669191, 1.32937490940094,
                                 -0.91461181640625, 1.5781654119491577, -3.144838809967041],
                       "pos": [10.0, 20.0, 30.0],
                       "ori": [1.0, 0.0, 0.0, 0.0]}
        current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
        current_pos_matrix[0][3] = current_pos["pos"][0]
        current_pos_matrix[1][3] = current_pos["pos"][1]
        current_pos_matrix[2][3] = current_pos["pos"][2]
        print("姿态偏移-当前姿态: %s" % current_pos_matrix)
        # 姿态偏移
        rotate_matrix = numpy.array(OrientationMethod.euler_matrix(0.0, 0.0, -rotate_loc))
        new_current_pos_matrix = numpy.dot(current_pos_matrix, rotate_matrix)
        if abs(rotate_loc) > 10:
            # 计算不同安装角度彩色摄像头偏置对应的旋转量
            camera_dis_matrix = numpy.array([[1.0, 0.0, 0.0, camera_dis],
                                             [0.0, 1.0, 0.0, camera_dis * 2],
                                             [0.0, 0.0, 1.0, 0.0],
                                             [0.0, 0.0, 0.0, 1.0]])
            camera_dis_matrix = numpy.dot(camera_mounting_rotation, camera_dis_matrix)
            camera_offset_matrix = numpy.dot(rotate_matrix, camera_dis_matrix)
            new_current_pos_matrix[0][3] = new_current_pos_matrix[0][3] \
                + (camera_offset_matrix[0][3] - camera_dis_matrix[0][3]) / 1000
            new_current_pos_matrix[1][3] = new_current_pos_matrix[1][3] \
                + (camera_offset_matrix[1][3] - camera_dis_matrix[1][3]) / 1000
        new_current_pos_qua = OrientationMethod.quaternion_from_matrix(new_current_pos_matrix)
        new_current_pos = copy.deepcopy(current_pos)
        new_current_pos["ori"] = new_current_pos_qua
        new_current_pos["pos"] = [new_current_pos["pos"][0] + new_current_pos_qua[0][3],
                                  new_current_pos["pos"][1] + new_current_pos_qua[1][3],
                                  new_current_pos["pos"][2]]
        print("姿态偏移-计算后姿态: %s" % new_current_pos)
        # waypoints = self.robot.inverse_kin(new_current_pos["joint"],
        #                                    new_current_pos["pos"],
        #                                    new_current_pos["ori"])
        # print("姿态偏移-逆解后姿态: %s" % waypoints)
        # waypoints = robot2normal(waypoints)
        time.sleep(0.2)

    # offset = self.get_location_offset(area)
    offset = [1.0, 2.0, 0.0, 0.0]
    if abs(offset[2]) < r_range and abs(offset[0]) < p_range and abs(offset[1]) < p_range:
        print("match range")
        break
    print("pos_loc: %s" % offset)
    if abs(offset[0]) >= 0 or abs(ooffset[1]) >= 0:
        # current_pos = self.robot.get_current_waypoint()
        current_pos = {"joint": [3.635607957839966, 0.6665413379669191, 1.32937490940094,
                                 -0.91461181640625, 1.5781654119491577, -3.144838809967041],
                       "pos": [10.0, 20.0, 30.0],
                       "ori": [1.0, 0.0, 0.0, 0.0]}
        current_pos_matrix = numpy.array(OrientationMethod.quaternion_matrix(current_pos['ori']))
        current_pos_matrix[0][3] = current_pos["pos"][0]
        current_pos_matrix[1][3] = current_pos["pos"][1]
        current_pos_matrix[2][3] = current_pos["pos"][2]
        print("位置偏移-当前姿态: %s" % current_pos_matrix)
        # 位置偏移
        if abs(offset[3]) < 3.0:
            offset[3] = 0.0
        pos_offset_matrix = numpy.array([[1.0, 0.0, 0.0, offset[1] / 1000],
                                         [0.0, 1.0, 0.0, -offset[0] / 1000],
                                         [0.0, 0.0, 1.0, -offset[0] / 1000],
                                         [0.0, 0.0, 0.0, 1.0]])
        pos_offset_matrix = numpy.dot(camera_mounting_rotation, pos_offset_matrix)
        target_matrix = numpy.array([[1.0, 0.0, 0.0, pos_offset_matrix[0][3]],
                                     [0.0, 1.0, 0.0, pos_offset_matrix[1][3]],
                                     [0.0, 0.0, 1.0, pos_offset_matrix[2][3]],
                                     [0.0, 0.0, 0.0, 1.0]])
        new_target_matrix = numpy.dot(current_pos_matrix, target_matrix)
        print("位置偏移-位置目标: %s" % new_target_matrix)
        new_target_qua = OrientationMethod.quaternion_from_matrix(new_target_matrix[0:3, 0:3])
        new_target = copy.deepcopy(current_pos)
        new_target["ori"] = new_target_qua
        new_target["pos"] = [new_target_matrix[0][3],
                             new_target_matrix[1][3],
                             new_target_matrix[2][3]]
        print("位置偏移-计算后姿态: %s" % new_target)
        # waypoints = self.robot.inverse_kin(new_target["joint"],
        #                                    new_target["pos"],
        #                                    new_target["ori"])
        # print("位置偏移-逆解后姿态: %s" % waypoints)
        # waypoints = robot2normal(waypoints)
        time.sleep(0.2)
