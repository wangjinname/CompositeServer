# -*- coding: utf-8 -*-
from OmniLibs.utils.error import *

EVENT_INFO = 0x0000
EVENT_FAULT = 0x0001
EVENT_COLLISION = 0x0002
EVENT_ESTOP = 0x0003
EVENT_DISCONNECTED = 0x9999


class Event:
    def __init__(self, event_type=EVENT_INFO, error_code=XIMAGING_OK, content=""):
        self.event_type = event_type
        self.error_code = error_code
        self.content = content
