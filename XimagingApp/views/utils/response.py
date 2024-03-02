# -*- coding: utf-8 -*-
# Base Web Response
class XimagingRes(object):
    def __init__(self):
        self.success = True
        self.message = ""
        self.code = ""
        self.data = {}

    def Success(self, code="", msg="", data=None):
        self.success = True
        self.message = msg
        self.code = code
        self.data = data

    def Failure(self, code="", msg="", data=None):
        self.success = False
        self.message = msg
        self.code = code
        self.data = data

    @property
    def dict(self):
        return self.__dict__
