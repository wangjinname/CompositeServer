import time
import OmniLibs.driver.driver as omni
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('plc')

class OMNIErrorType:
    OMNIError_SUCC = 0  # 无错误
    OMNIError_Error_Base = 1

    def __init__(self):
        pass

class OMNIError(Exception):
    def __init__(self, error_type=OMNIErrorType.OMNIError_SUCC, error_code=0, error_msg=''):
        self.error_type = error_type
        self.error_cdoe = error_code
        self.error_msg = error_msg

class OMNI(object):
    def __init__(self):
        self.__is_initialized = False
        self.__driver = omni.Driver()
        self.__name = ""

    @property
    def is_initialized(self):
        return self.__is_initialized

    def initialize(self, model, address):
        self.__name = model.split("_")[1]
        if self.__name == "ROTATE":
            parameters = address[0]
            logger.info("OMNI initialize")
            self.__driver.load(self.__name, omni.ONLINE, parameters={parameters['motor']: parameters['parameters']})
            self.__driver.power_on([1])
        else:
            raise

    def finalize(self):
        self.__driver.finalize()

    def servo_zero(self):
        if self.__name == "ROTATE":
            # self.__driver.calibrate([1])
            pass
        else:
            pass

    def read_emergency_stop(self):
        if self.__name == "ROTATE":
            ret = self.__driver.get_input([1])
            if ret[0] == 3:
                return 0
            else:
                return 1
        else:
            return 0

    def read_servo_position(self):
        if self.__name == "ROTATE":
            return self.__driver.get_joints([1])
        else:
            return 0

    def servo_set_position(self, position, velocity, acceleration, block=True):
        if self.__name == "ROTATE":
            self.__driver.move_joints([1], position, velocity, acceleration, block)
        else:
            pass

    def servo_stop(self):
        self.__driver.stop()

    def servo_reset(self):
        pass
















