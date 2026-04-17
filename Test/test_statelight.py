# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import time

from OmniLibs.driver.extensions.statelight.statelight import StateLight, ONLINE


connection = {"id": 1, "port": "COM24", "baudrate": 9600, "bytesize": 8, "parity": "N", "stopbits": 1, "timeout": 3}
statelight = StateLight(connection)
statelight.initialize()
statelight.set_rgb(0xFF, 0x00, 0x00)
time.sleep(0.05)
time.sleep(1)
statelight.finalize()


byte = b'\x01\x03\x00\x03\x00\x01t\n'
print(byte.hex().upper())


