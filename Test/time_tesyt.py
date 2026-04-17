import datetime
import time

timeS = datetime.datetime.now()
n = 0
while 1:
    dnow = datetime.datetime.now()
    if (dnow - timeS).total_seconds() >= 10:
        timeS = dnow
        timestamp = datetime.datetime.now().strftime('%H:%M:%S.%f')
        print(timestamp)
        n = n + 1
        if n > 1000:
            break
    else:
        pass

    # dnow = datetime.datetime.now()
    # if (dnow - timeS).total_seconds() * 100000 >= 999:
    #     timeS = dnow
    #     timestamp = datetime.datetime.now().strftime('%H:%M:%S.%f')
    #     print(timestamp)
    #     n = n+1
    #     if n > 1000:
    #         break
    # else:
    #     pass



