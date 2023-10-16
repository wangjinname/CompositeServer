import time
import requests
import json

from MobileSpeechPlatform import application

if __name__ == "__main__":
    app = application.Application()

    app.loop(None)
    time.sleep(0.1)
    payload = {'command': '查询正在运行的实验'}
