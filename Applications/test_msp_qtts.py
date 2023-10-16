from MobileSpeechPlatform.mobile_speech_platform_interface import MobileSpeechPlatformInterface

msp = MobileSpeechPlatformInterface()
msp.initialize("/dev/ttyMSP", 115200, 3)
print("Mobile Speech Platform is initialized")
wav = msp.qtts("查询正在运行的实验")
print("qtts result: %s" % wav)
msp.playsound(wav)
msp.finalize()
print("Mobile Speech Platform is finalized")
