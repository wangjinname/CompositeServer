from mobile_speech_platform_interface import *

msp = MobileSpeechPlatformInterface()
msp.initialize("/dev/ttyUSB0", 115200, 3)
print("Mobile Speech Platform is initialized")
wav = msp.qtts("查询正在运行的实验")
print("qtts result: %s" % result)
msp.playsound(wav)
msp.finalize()
print("Mobile Speech Platform is finalized")
