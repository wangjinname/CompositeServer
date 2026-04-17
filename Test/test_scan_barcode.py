import platform
# sysstr = platform.system()
# if sysstr != 'Windows':
#     from pytransform_vax_003486 import pyarmor_runtime
#     pyarmor_runtime(suffix='_vax_003486')

from XimagingApp.kernel.peripherals.Ximaging.barcode_scanner import *

sc = ScanCode()
sc.initialize("RS232", {"port": "/dev/ttyS0", "baudrate": 115200, "timeout": 5})
print("port: /dev/ttyS0")
time.sleep(1)
sc.scan()
print(sc.get_scan(timeout=5))
sc.stop_scan()
time.sleep(1)
sc.finalize()
