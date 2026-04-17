# import time
# import threading
#
# # def sleep():
# #     delay_mark = time.time()
# #     while True:
# #         offset = time.time() - delay_mark
# #         if offset > 0.0101:
# #             break
#
#
# # while True:
# #     st = time.time()
# #     time.sleep(0.01)
# #     # sleep()
# #     et = time.time()
# #     print('dt={dt}'.format(dt=et - st))
# #


import time


class RepeatedTimer(object):
    def __init__(self, interval, function, *args, **kwargs):
        self.interval = interval
        self.function = function
        self.is_running = False
        self.args = args
        self.kwargs = kwargs
        self.start()

    # def _run(self):
    #     self.is_running = False
    #     self.start()
    #     self.function(*self.args, **self.kwargs)

    def start(self):
        start = int(time.perf_counter() * 1000)
        i = 0
        if not self.is_running:
            self.is_running = True

            while True:
                if not self.is_running:
                    break

                i += 1
                now = int(time.perf_counter() * 1000)
                sleep_ms = i * self.interval - (now - start)
                if sleep_ms < 0:
                    self.function(*self.args, **self.kwargs)
                else:
                    time.sleep(sleep_ms / 1000.0)
                    self.function(*self.args, **self.kwargs)

                if i > (1 / self.interval):
                    start = int(time.perf_counter() * 1000)
                    i = 0

    def stop(self):
        self.is_running = False


start = time.monotonic()


def hello(name):
    global start
    past = time.monotonic() - start
    gap = abs(past - 0.01)
    # if abs(past - 0.01) > 0:
    print('dt={dt}'.format(dt=round(gap, 4)))
    start = time.monotonic()


print("starting...")
rt = RepeatedTimer(10, hello, "world")
try:
    time.sleep(50)
finally:
    rt.stop()
