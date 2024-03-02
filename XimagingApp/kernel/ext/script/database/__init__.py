# -*- coding: utf-8 -*-
from resources import WORKSPACE_PATH
from Utils.error import *


class _const:
  class ConstError(TypeError): pass
  class ConstCaseError(ConstError): pass

  def __setattr__(self, name, value):
      if name in self.__dict__:
          raise self.ConstError("can't change const %s" % name)
      if not name.isupper():
          raise self.ConstCaseError('const name "%s" is not all uppercase' % name)
      self.__dict__[name] = value


const = _const()


const.INFO_FILE = 'info.cbt'
const.PATH_DIR = 'Path'
const.SCRIPT_DIR = 'Script'
const.TRACK_DIR = 'Track'
const.SQL_FILE = 'data'
