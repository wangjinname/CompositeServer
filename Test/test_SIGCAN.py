# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import time
import random
from OmniLibs.driver.EOAT.modules.SIGCAN.SIGCAN import *

if __name__ == "__main__":
    import datetime

    cfg = {"can_id": 0x0A, "channel_name": "PCAN_USBBUS1",
           "interface": "pcan", "baud_rate": 1000000}
    params = {"version": "2008XX", "zero_offset": 2, "trip": 54, "velocity_limit": 80, "current_limit": 1.8,
              "close_loss": -0.12, "close_threshold": -0.2, "open_loss": 0.14, "open_threshold": 0.5,
              "transmission_ratio": 131.88, "resolution": 65535, "ts_s": 1, "i_max_ps": 0.01}
    sigcan = SIGCAN(None, cfg, None, params)
    sigcan.initialize()
    while True:
        init_status = sigcan.get_gripper_initialize_status()
        print(init_status)
        if init_status == STATUS_INITIALIZED:
            break
        time.sleep(0.1)
    sigcan.set_gripper_force(1)
    # sigcan.set_gripper_velocity(10)
    time.sleep(1)

    # sigcan.set_gripper_position(100)
    timeout = time.monotonic() + 1 * 60
    cnt = 0
    print("测试开始：%s" % datetime.datetime.now())
    testing = True
    while testing:
        try:
            sigcan.set_gripper_velocity(random.randint(1, 100))
            time.sleep(1)

            sigcan.set_gripper_position(100)
            while True:
                status = sigcan.get_gripper_status()
                if status == STATUS_UNCATCHED:
                    break
                if status == STATUS_OPEN_CATCHED:
                    raise Exception("Open catched")
                if status == STATUS_CLOSE_CATCHED:
                    raise Exception("Close catched")
                time.sleep(0.05)
            # time.sleep(5)
            sigcan.set_gripper_position(0)
            while True:
                status = sigcan.get_gripper_status()
                if status == STATUS_UNCATCHED:
                    break
                if status == STATUS_OPEN_CATCHED:
                    raise Exception("Open catched")
                if status == STATUS_CLOSE_CATCHED:
                    raise Exception("Close catched")
                time.sleep(0.05)
            # time.sleep(5)
            sigcan.set_gripper_position(50)
            while True:
                status = sigcan.get_gripper_status()
                if status == STATUS_UNCATCHED:
                    break
                if status == STATUS_OPEN_CATCHED:
                    raise Exception("Open catched")
                if status == STATUS_CLOSE_CATCHED:
                    raise Exception("Close catched")
                time.sleep(0.05)
            # time.sleep(5)
            print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
            cnt += 1
            if time.monotonic() > timeout:
                print("测试结束，完成时间：%s" % datetime.datetime.now())
                break
        except Exception as e:
            if "catched" in str(e):
                print(str(e))
                while True:
                    msg = input()
                    if msg == "e":
                        testing = False
                        break
                    if msg == "r":
                        sigcan.set_gripper_position(100)
                        while True:
                            status = sigcan.get_gripper_status()
                            if status == STATUS_UNCATCHED:
                                break
                            time.sleep(0.05)
                        break
                    if msg == "s":
                        print(sigcan.get_gripper_status())
                    if 'p' in msg:
                        v = msg.replace('p', '')
                        v = int(v)
                        sigcan.set_gripper_position(v)
                    if msg == "t":
                        sigcan.set_gripper_position(100)
    time.sleep(1)
    sigcan.unload()
