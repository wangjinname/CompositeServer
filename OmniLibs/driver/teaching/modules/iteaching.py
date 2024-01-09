# Thirdparty
import math
import numpy

# Location
from .defines import *


# /********************************************************************************************************************/
# /**********************************************      ITeaching      *************************************************/
# /********************************************************************************************************************/
class ITeaching(object):
    def __init__(self, arguments):
        self.arguments = arguments

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual function
    def judge(self, context):
        """
            Judge Robot teaching variables

            :param context: Robot context

            :return:
        """
        pass
