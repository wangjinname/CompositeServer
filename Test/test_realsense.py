# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import time

from XimagingApp.kernel.peripherals.Realsense.realsense_localization import *

if __name__ == "__main__":
    ap = RealsenseLocalization(ONLINE)
    ap.initialize(mode=1)
    while True:
        print(ap.get_location(timeout=5))
        time.sleep(5)
    ap.finalize()


