# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import time
from OmniLibs.driver.extensions.safety_io.io import *

if __name__ == "__main__":
    io = IO()
    io.initialize({'slave': 1, 'port': '/dev/ttyS0', 'baudrate': 9600, 'timeout': 5})
    print("Connect")
    print(io.read_input_byid(IO_INPUT1))
    print(io.read_input(IO_INPUT1, IO_INPUT4))
    io.set_output_byid(IO_OUTPUT2, 1)
    time.sleep(3)
    io.set_output_byid(IO_OUTPUT2, 0)
    print(io.read_input(IO_INPUT1, IO_INPUT4))
    time.sleep(1)
    io.finalize()
