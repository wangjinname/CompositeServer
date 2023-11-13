# Thirdparty
import math
import numpy

# Location
from .defines import *


# /********************************************************************************************************************/
# /**********************************************      ICollision      ************************************************/
# /********************************************************************************************************************/
class ICollision(object):
    def __init__(self, arguments):
        self.arguments = arguments

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual function
    def judge(self, context):
        """
            Judge Robot is collision or not

            :param context: Robot context

            :return:
        """
        pass

    def set_level(self, level):
        """
            Set Robot collision level

            :param level: Collision level

            :return:
        """
        pass
