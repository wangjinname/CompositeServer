import time
import datetime
import requests

timeout = time.monotonic() + 48 * 60 * 60
cnt = 0
start = datetime.datetime.now()
print("测试开始：%s" % datetime.datetime.now())
testing = True
while testing:
    url = "http://127.0.0.1:8300/command/transfer/"
    data = {
        "source": "Test_01",
        "target": "Test_02",
        "token": "bmVvY29ib3QjTmVvU2VydmVyI1VU"
    }
    res = requests.post(url=url, data=data)
    print("发送的body:", res.request.body)
    print("response返回结果：", res.text)
    if "\"success\":false" in res.text:
        raise Exception(res.text)

    url = "http://127.0.0.1:8300/command/transfer/"
    data = {
        "source": "Test_02",
        "target": "Test_01",
        "token": "bmVvY29ib3QjTmVvU2VydmVyI1VU"
    }
    res = requests.post(url=url, data=data)
    print("发送的body:", res.request.body)
    print("response返回结果：", res.text)
    if "\"success\":false" in res.text:
        raise Exception(res.text)
    print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
    cnt += 1
    if time.monotonic() > timeout:
        print("测试结束，开始时间：%s, 完成时间：%s" % (start, datetime.datetime.now()))
        break
time.sleep(1)
