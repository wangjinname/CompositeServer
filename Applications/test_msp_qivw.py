from MobileSpeechPlatform.mobile_speech_platform_interface import MobileSpeechPlatformInterface

msp = MobileSpeechPlatformInterface()
msp.initialize("/dev/ttyMSP", 115200, 3)
print("Mobile Speech Platform is initialized")
print("Start speaking please")
print("qivw result: %s" % msp.qivw())
msp.finalize()
print("Mobile Speech Platform is finalized")


