# coding: utf-8

"""
Exposes several methods for transmitting cyclic messages.

The main entry point to these classes should be through
:meth:`can.BusABC.send_periodic`.
"""

import abc
import logging
import threading
import time
import warnings
import datetime

log = logging.getLogger('can.bcm')


class CyclicTask(object):
    """
    Abstract Base for all cyclic tasks.
    """

    @abc.abstractmethod
    def stop(self):
        """Cancel this periodic task.

        :raises can.CanError:
            If stop is called on an already stopped task.
        """


class CyclicSendTaskABC(CyclicTask):
    """
    Message send task with defined period
    """

    def __init__(self, message, period):
        """
        :param can.Message message: The message to be sent periodically.
        :param float period: The rate in seconds at which to send the message.
        """
        self.message = message
        self.can_id = message.arbitration_id
        self.arbitration_id = message.arbitration_id
        self.period = period
        super(CyclicSendTaskABC, self).__init__()


class LimitedDurationCyclicSendTaskABC(CyclicSendTaskABC):

    def __init__(self, message, period, duration):
        """Message send task with a defined duration and period.

        :param can.Message message: The message to be sent periodically.
        :param float period: The rate in seconds at which to send the message.
        :param float duration:
            The duration to keep sending this message at given rate.
        """
        super(LimitedDurationCyclicSendTaskABC, self).__init__(message, period)
        self.duration = duration


class RestartableCyclicTaskABC(CyclicSendTaskABC):
    """Adds support for restarting a stopped cyclic task"""

    @abc.abstractmethod
    def start(self):
        """Restart a stopped periodic task.
        """


class ModifiableCyclicTaskABC(CyclicSendTaskABC):
    """Adds support for modifying a periodic message"""

    def modify_data(self, message):
        """Update the contents of this periodically sent message without altering
        the timing.

        :param can.Message message:
          The message with the new :attr:`can.Message.data`.
          Note: The arbitration ID cannot be changed.
        """
        self.message = message


class MultiRateCyclicSendTaskABC(CyclicSendTaskABC):
    """A Cyclic send task that supports switches send frequency after a set time.
    """

    def __init__(self, channel, message, count, initial_period, subsequent_period):
        """
        Transmits a message `count` times at `initial_period` then continues to
        transmit message at `subsequent_period`.

        :param channel: See interface specific documentation.
        :param can.Message message:
        :param int count:
        :param float initial_period:
        :param float subsequent_period:
        """
        super(MultiRateCyclicSendTaskABC, self).__init__(channel, message, subsequent_period)


class ThreadBasedCyclicSendTask(ModifiableCyclicTaskABC,
                                LimitedDurationCyclicSendTaskABC,
                                RestartableCyclicTaskABC):
    """Fallback cyclic send task using thread."""
    RATIO = 1

    def __init__(self, bus, lock, message, period, duration=None, rebase=None):
        super(ThreadBasedCyclicSendTask, self).__init__(message, period, duration)
        # Origin
        self.bus = bus
        self.lock = lock
        self.stopped = True
        self.thread = None
        self.start_time = int(time.perf_counter() * self.RATIO)
        self.end_time = int(time.perf_counter() * self.RATIO) + duration \
            if duration else None
        # Rebase
        self.rebase = rebase
        # Condition
        self.cond = threading.Condition()
        self.start()

        # past
        self.past_time = time.monotonic()

    def stop(self):
        self.stopped = True

    def start(self):
        self.stopped = False
        if self.thread is None or not self.thread.is_alive():
            name = "Cyclic send task for 0x%X" % self.message.arbitration_id
            print(name, self.period, self.duration)
            self.thread = threading.Thread(target=self._run, name=name)
            self.thread.daemon = True
            self.thread.start()

    def startd(self):
        """
            Cyclic start time.

            :return:
        """
        return self.start_time

    def wait_for_reception(self, timeout=None):
        """
            Wait for the next transmit.

            :param float timeout: Max time to wait in seconds.

            :return:
        """
        if timeout is not None and timeout > 0:
            with self.cond:
                return self.cond.wait(timeout)
        else:
            with self.cond:
                return self.cond.wait(self.period * 1.5)

    def _run(self):
        dperiod = self.period * 1.5
        while not self.stopped:
            # Prevent calling bus.send from multiple threads
            # with self.lock:
            # past = time.perf_counter() - self.start_time
            # if past > dperiod:
            #     print("Sync: %s, duration: %s" % (datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f'),
            #                                       time.perf_counter() - self.start_time))
            self.start_time = time.perf_counter()
            try:
                self.bus.send(self.message)
                # with self.cond:
                #     self.cond.notify_all()
                # self.bus.send(self.message)
            except Exception as exc:
                log.exception(exc)
                break
            if self.end_time is not None and time.perf_counter() >= self.end_time:
                break
            # Compensate for the time it takes to send the message
            delay = self.period - (time.perf_counter() - self.start_time)
            if delay > 0:
                time.sleep(delay)

        # i = 0
        # self.start_time = int(time.perf_counter() * self.RATIO)
        # while not self.stopped:
        #     with self.lock:
        #         i += 1
        #         now = int(time.perf_counter() * self.RATIO)
        #         try:
        #             self.bus.send(self.message)
        #             with self.cond:
        #                 self.cond.notify_all()
        #             self.past()
        #         except Exception as exc:
        #             log.exception(exc)
        #             break
        #
        #         sleep_ms = i * self.period - (now - self.start_time)
        #         if sleep_ms > 0:
        #             time.sleep(sleep_ms / self.RATIO)
        #
        #         # if i > (1 / self.period):
        #         #     self.start_time = int(time.perf_counter() * self.RATIO)
        #         #     i = 0
        #         if self.end_time is not None and time.perf_counter() >= self.end_time:
        #             break

    def past(self):
        past = time.monotonic() - self.past_time
        gap = abs(past - self.period)
        # if abs(past - self.period) > self.period * 1.1:
        print('dt={dt}'.format(dt=round(gap, 4)))
        self.past_time = time.monotonic()


def send_periodic(bus, message, period, *args, **kwargs):
    """
    Send a :class:`~can.Message` every `period` seconds on the given bus.

    :param can.BusABC bus: A CAN bus which supports sending.
    :param can.Message message: Message to send periodically.
    :param float period: The minimum time between sending messages.
    :return: A started task instance
    """
    warnings.warn("The function `can.send_periodic` is deprecated and will " +
                  "be removed in an upcoming version. Please use `can.Bus.send_periodic` instead.", DeprecationWarning)
    return bus.send_periodic(message, period, *args, **kwargs)
