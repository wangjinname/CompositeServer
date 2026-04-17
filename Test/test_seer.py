# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

from RobotModule.vehicle.seer.netprotocol import SEER

seer = SEER()
seer.initialize({"ip": "192.168.193.5"})
seer.get_map_data("test2024.01.26")
# seer.MoveTo("LM2")
# seer.MoveTo("LM1")
# print(seer.GetReloc())
# print(seer.GetLocation())
# print(seer.GetLocation())
# print(seer.Reloc(x=2.811, y=0.709, angle=-3.1416))
seer.finalize()

