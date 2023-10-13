from mobile_speech_platform_interface import *

msp = MobileSpeechPlatformInterface()
msp.initialize("/dev/ttyUSB0", 115200, 3)
print("Mobile Speech Platform is initialized")
print("qisr result: %s" % msp.qisr("itscode.wav"))
msp.finalize()
print("Mobile Speech Platform is finalized")
