from mobile_speech_platform_interface import *

msp = MobileSpeechPlatformInterface()
msp.initialize("/dev/ttyMSP", 115200, 3)
print("Mobile Speech Platform is initialized")
print("qisr result: %s" % msp.qisr())
msp.finalize()
print("Mobile Speech Platform is finalized")
