from MobileSpeechPlatform.mobile_speech_platform_interface import MobileSpeechPlatformInterface

msp = MobileSpeechPlatformInterface()
msp.initialize("/dev/ttyMSP", 115200, 3)
print("Mobile Speech Platform is initialized")
print("qisr result: %s" % msp.qisr("/home/ximaging/ximaging/Applications/MobileSpeechPlatform/wav/irecode.wav", bnf="command.bnf"))
msp.finalize()
print("Mobile Speech Platform is finalized")
