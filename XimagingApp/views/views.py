import time
import re
import uwsgi
import json
import os
import random
import base64
import string

from django.http.response import HttpResponse
from rest_framework.response import Response
from rest_framework.views import APIView

from Utils.error import *
from .utils.response import XimagingRes
from .utils.schema import CustomSchema
from .utils.accesstoken import AccessToken
from .utils.network import Network
from .utils.version import *

from BiosenServer.biosen_server import BiosenServer, BiosenDebug
from XimagingApp.kernel.FAO import FAO
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('views')

########################################################################################################################
#                                                 Startup                                                              #
########################################################################################################################
fao = FAO()

biosen_server = BiosenServer()
if not biosen_server.isAlive:
    biosen_server.start()

biosen_debug = BiosenDebug()
if not biosen_debug.isAlive:
    biosen_debug.start()


# Using APIView.
# yaml doc demo
# ---
# desc: description of function
# ret: return data
# err: 404
# input:
#   - name: name of parameter
#     desc: description of parameter
#     type: # array / number(floating-point) / integer / string / boolean / object
#     required: true / false
#     location: path / query(for get) / form(for post) / body
#
# ...
########################################################################################################################
#                                              Initialization                                                          #
########################################################################################################################
# region 初始化
class InitializationIsInitializedView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取机器人初始化状态.

        ret:
          - name: status
            desc: 获取到的初始化状态
            type: integer

        input:
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # fao = FAO()
            data["status"] = fao.is_initialized
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class InitializationInitializeView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 机器人初始化.

        ret:

        input:
          - name: homed
            desc: 是否到全局安全位
            type: integer
            required: true
            location: form
          - name: forced
            desc: 是否强制初始化
            type: integer
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            homed = post_data.get("homed")
            forced = post_data.get("forced")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.initialize(homed, forced)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class InitializationFinalizeView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 机器人反初始化.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            forced = post_data.get("forced")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.finalize()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                              Configuration                                                           #
########################################################################################################################
# region 配置文件
class ConfigurationConfigurationsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取机器人配置.

        ret:
          - name: configurations
            desc: 获取到的机器人配置（详见飞书云文档）
            type: object

        input:
          - name: detail
            desc: 是否获取详细配置
            type: integer
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            detail = post_data.get("detail")
            # fao = FAO()
            data["configurations"] = fao.ConfigurationGetConfigurations(detail)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ConfigurationUpdateConfigurationsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 更新机器人配置.

        input:
          - name: configurations
            desc: 机器人配置
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            configurations = post_data.get("configurations")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ConfigurationSetConfigurations(configurations)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class ConfigurationRobotConfigurationsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取机械臂配置.

        ret:
          - name: configurations
            desc: 获取到的机械臂配置（详见飞书云文档）
            type: object

        input:
          - name: detail
            desc: 是否获取详细配置
            type: integer
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            detail = post_data.get("detail")
            # fao = FAO()
            data["configurations"] = fao.ConfigurationGetRobotConfigurations(detail)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class ConfigurationUpdateRobotConfigurationsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 更新机械臂配置.

        input:
          - name: configurations
            desc: 机械臂配置
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            configurations = post_data.get("configurations")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ConfigurationSetRobotConfigurations(configurations)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ConfigurationBiosenConfigurationsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取Biosen配置.

        ret:
          - name: configurations
            desc: 获取到的Biosen配置（详见飞书云文档）
            type: object
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # biosen_server = BiosenServer()
            data["configurations"] = biosen_server.biosen_config()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ConfigurationUpdateBiosenConfigurationsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 更新Biosen配置.

        input:
          - name: equipment_id
            desc: 设备ID，格式为IDXXXX
            type: string
            required: false
            location: form
          - name: url
            desc: 中控后端URL
            type: string
            required: false
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            equipment_id = post_data.get("equipment_id")
            url = post_data.get("url")
            # biosen_server = BiosenServer()
            biosen_server.update_biosen_config(equipment_id, url)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.25 sjhunag add
class ConfigurationActionDeviceConfigurationsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取动作执行设备基本配置.

        ret:
          - name: configurations
            desc: 获取到的机器人配置（详见飞书云文档）
            type: object

        input:
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # fao = FAO()
            data["configurations"] = fao.ConfigurationGetActionDeviceConfiguration()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                                Authority                                                             #
########################################################################################################################
# region 控制权
class AuthorityGenerateView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 生成Token.

        ret:
          - name: token
            desc: 生成的token
            type: string

        input:
          - name: robot
            desc: 机器人型号
            type: string
            required: true
            location: form
          - name: mode
            desc: 控制模式
            type: string
            required: true
            location: form
          - name: serial
            desc: 机器人序列号
            type: string
            required: true
            location: form
          - name: forced
            desc: 是否强制获取控制权
            type: integer
            required: false
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            # robot = post_data.get("robot")
            # mode = post_data.get("mode")
            # serial = post_data.get("serial")
            forced = post_data.get("forced")
            access_token = AccessToken()
            token = access_token.generate(forced=forced)
            data["token"] = token
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityConsumeView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 销毁Token.

        input:
          - name: token
            desc: 需要销毁的Token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            access_token.consume(token)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthoritySeizeView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 抢夺控制权.

        ret:
          - name: result
            desc: 是否抢夺成功
            type: integer

        input:
          - name: token
            desc: 需要获取控制权的Token
            type: string
            required: true
            location: form
          - name: forced
            desc: 强行获取控制权
            type: integer
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.seize(token)
            data["result"] = int(result)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityLooseView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 释放控制权.

        ret:
          - name: result
            desc: 是否释放成功
            type: integer

        input:
          - name: token
            desc: 需要释放控制权的Token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.loose(token)
            data["result"] = int(result)
            fao.Loose()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityIsControllerView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 查询是否是控制者.

        ret:
          - name: result
            desc: 是否是控制者
            type: integer

        input:
          - name: token
            desc: 需要查询的Token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.isController(token)
            data["result"] = int(result)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityIsViewerView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 查询是否是观测者.

        ret:
          - name: result
            desc: 是否是观测者
            type: integer

        input:
          - name: token
            desc: 需要查询的Token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.isViewer(token)
            data["result"] = int(result)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityIsAccessibleView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 当前用户是否有效.

        ret:
          - name: result
            desc: 用户是否有效
            type: integer

        input:
          - name: token
            desc: 需要查询的Token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.isAccessible(token)
            data["result"] = int(result)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                               Robot Control                                                          #
########################################################################################################################
# 2023.02.21 sjhunag add
# region 机械臂控制
class RobotControlSetJointsSteppingView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 设置步进模式关节运动目标，并开始运动.

        ret:

        input:
          - name: steps
            desc: 关节运动步进值
            type: array
            required: true
            location: form
          - name: velocity
            desc: 关节运动步进速度
            type: number
            required: true
            location: form
          - name: acceleration
            desc: 关节运动步进加速度
            type: number
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            steps = post_data.get("steps")
            velocity = post_data.get("velocity")
            acceleration = post_data.get("acceleration")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.RobotControlSetJointsStepping(steps, velocity, acceleration)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlSetPoseSteppingView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 设置步进模式末端目标，并开始运动.

        ret:

        input:
          - name: steps
            desc: 末端步进方向 [x, y, z, [rx, ry, rz]]，位置单位m，姿态单位°
            type: array
            required: true
            location: form
          - name: velocity
            desc: 末端步进速度
            type: number
            required: true
            location: form
          - name: acceleration
            desc: 末端步进加速度
            type: number
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            steps = post_data.get("steps")
            velocity = post_data.get("velocity")
            acceleration = post_data.get("acceleration")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.RobotControlSetPoseStepping(steps, velocity, acceleration)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlSetJointsTuningView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 设置调整模式关节运动目标，并开始运动.

        ret:

        input:
          - name: directions
            desc: 关节调整方向
            type: array
            required: true
            location: form
          - name: velocity
            desc: 关节调整速度
            type: number
            required: true
            location: form
          - name: acceleration
            desc: 关节调整加速度
            type: number
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            directions = post_data.get("directions")
            velocity = post_data.get("velocity")
            acceleration = post_data.get("acceleration")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlSetJointsTuning(directions, velocity, acceleration)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlKeepJointsTuningAliveView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 保持调整模式关节运动.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlKeepJointsTuningAlive()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlStopJointsTuningView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 停止调整模式关节运动.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlStopJointsTuning()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlSetPoseTuningView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 设置调整模式末端位姿目标，并开始运动.

        ret:

        input:
          - name: directions, [x, y, z, [rx, ry, rz]]
            desc: 末端调整方向
            type: array
            required: true
            location: form
          - name: velocity
            desc: 末端调整速度
            type: number
            required: true
            location: form
          - name: acceleration
            desc: 末端调整加速度
            type: number
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            directions = post_data.get("directions")
            velocity = post_data.get("velocity")
            acceleration = post_data.get("acceleration")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlSetPoseTuning(directions, velocity, acceleration)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.04.24 nyz add
class RobotControlShutdown(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 机械臂shutdown.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlShutdown()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.06.13 nyz add
class RobotControlSeparateAdjustPoseLevel(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 分离式调水平. 可能需要多次调整

        input:
          - name: sourceRx
            desc: 当前水平仪 rx度数
            type: string
            required: true
            location: form
          - name: sourceRy
            desc: 当前水平仪 ry度数
            type: string
            required: true
            location: form
          - name: targetRx
            desc: 目标水平仪值 rx
            type: string
            required: true
            location: form
          - name: targetRy
            desc: 目标水平仪值 ry
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            source_rx = float(post_data.get("sourceRx"))
            source_ry = float(post_data.get("sourceRy"))
            target_rx = float(post_data.get("targetRx"))
            target_ry = float(post_data.get("targetRy"))
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlAutoAdjustPoseLevel(source_rx, source_ry, target_rx, target_ry)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RobotControlIntegratedAdjustPoseLevel(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 一体式调水平. 自动迭代多次调整

        input:
          - name: targetRx
            desc: 目标水平仪值 rx
            type: string
            required: true
            location: form
          - name: targetRy
            desc: 目标水平仪值 ry
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            target_rx = float(post_data.get("targetRx"))
            target_ry = float(post_data.get("targetRy"))
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlAutoAdjustPoseLevel(target_rx, target_ry)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RobotControlGetNowRxRy(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 一体式水平仪. 读取当前 rx ry 数据

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["data"] = fao.RobotControlGetRxRy()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RobotControlSetRelativeZero(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 一体式水平仪. 设置相对0位置

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlSetRelativeZero()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RobotControlSetAbsoluteZero(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 一体式水平仪. 读取当前 rx ry 数据

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlSetAbsoluteZero()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RobotControlToRxRyZero(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 一体式水平仪. 读取当前 rx ry 数据

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlToRxRyZero()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.06.13 nyz end


# 2023.02.21 sjhunag add
class RobotControlKeepPoseTuningAliveView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 保持调整模式末端位姿运动.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlKeepPoseTuningAlive()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlStopPoseTuningView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 停止调整模式末端位姿运动.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlStopPoseTuning()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlSetMotionView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 设置调整模式末端位姿目标，并开始运动.

        ret:

        input:
          - name: waypoint
            desc: 目标关节或位姿
            type: array
            required: true
            location: form
          - name: motion
            desc: 运动模式
            type: string
            required: true
            location: form
          - name: vel
            desc: 末端调整速度
            type: number
            required: true
            location: form
          - name: acc
            desc: 末端调整加速度
            type: number
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            waypoint = post_data.get("waypoint")
            motion = post_data.get("motion")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlSetMotion(waypoint, motion, vel, acc)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlKeepMotionAliveView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 保持普通运动模式运动.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlKeepMotionAlive()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlStopMotionView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 停止普通运动模式运动.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data['success'] = fao.RobotControlStopMotion()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.24 sjhunag add
class RobotControlForwardView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 机械臂姿态正解.

        ret:
          - name: waypoint
            desc: 正解后的路点信息
            type: array

        input:
          - name: waypoint
            desc: 需要正解的路点信息
            type: array
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            waypoint = post_data.get("waypoint")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            waypoint_forward = fao.RobotControlForward(waypoint)
            data['waypoint'] = waypoint_forward
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.24 sjhunag add
class RobotControlInverseView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 机械臂姿态逆解.

        ret:
          - name: waypoint
            desc: 逆解后的路点信息
            type: array

        input:
          - name: waypoint
            desc: 需要逆解的路点信息
            type: array
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # get request data.
            post_data = request.data
            waypoint = post_data.get("waypoint")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            waypoint_inverse = fao.RobotControlInverse(waypoint)
            data['waypoint'] = waypoint_inverse
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.12.11 sjhuang add
class RobotControlSetRobotCoordinateByNameView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 根据名称设置上装机械臂坐标系.

        input:
          - name: name
            desc: 坐标系名称
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.RobotControlSetRobotCoordinateByName(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.1.11 camera相关偏移配置及计算  nyz update
class RobotControlMoveCameraToRobotOffsetView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 自动调节机器人，是的相机读标签在正中间.

        input:
          - name: vel
            desc: 末端调整速度
            type: number
            required: true
            location: form
          - name: acc
            desc: 末端调整加速度
            type: number
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.MoveCameraToRobotOffset(vel, acc)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.1.11 camera相关偏移配置及计算  nyz update end


########################################################################################################################
#                                                 Database                                                             #
########################################################################################################################
# region 数据库
# 2023.02.09 sjhunag add
class DatabaseFindAreasView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 检索区域表中的工作区域信息.

        ret:
          - name: areas
            desc: 查询到的工作区域数据
            type: string

        input:
          - name: name
            desc: 工作区域名称
            type: string
            required: false
            location: form
          - name: description
            desc: 工作区域描述
            type: string
            required: false
            location: form
          - name: rotation
            desc: 工作区域板位方向
            type: string
            required: false
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            description = post_data.get("description")
            rotation = post_data.get("rotation")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["areas"] = fao.DatabaseFindAreas(name, description, rotation)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.15 nyz add
class DatabaseGetEOATsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 检索可用的末端工具.

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ret:
          - name: EOATs
            desc: 末端工具数据
            type: string
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["EOATs"] = fao.DatabaseGetEOATs()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.15 nyz add
class DatabaseUpdateAreaView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):

        """
        ---
        desc: 更新区域信息.

        input:
          - name: areaNameList
            desc: 区域名称列
            type: string
            required: true
            location: form
          - name: editAreaEOAT
            desc: 区域末端工具名称
            type: string
            required: true
            location: form
          - name: areaForward
            desc: 工作区域板位方向
            type: string
            required: true
            location: form
          - name: areaOffsetZ
            desc: 工作区域纵向偏移量
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            areaNameList = post_data.get("areaNameList")
            editAreaEOAT = post_data.get("editAreaEOAT")
            areaForward = post_data.get("areaForward")
            areaOffsetZ = post_data.get("areaOffsetZ")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.DatabaseUpdateArea(editAreaEOAT, areaForward, areaNameList, areaOffsetZ)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.15 nyz add
class DatabaseDeleteAreaView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 删除区域信息

        input:
          - name: deleteName
            desc: 删除区域名称 RealArea
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            deleName = post_data.get("deleteName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.DatabaseDeleteArea(deleName)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.15 nyz add
class DatabaseNewAreaView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 添加区域信息

        input:
          - name: nameList
            desc: 区域名称列表
            type: string
            required: true
            location: form
          - name: eoat
            desc: EOAT
            type: string
            required: true
            location: form
          - name: pose
            desc: pose ['Base','Prepare','On']等
            type: string
            required: true
            location: form
          - name: rotation
            desc: 区域Rotation
            type: string
            required: true
            location: form
          - name: offsetZ
            desc: 区域OffsetZ
            type: string
            required: true
            location: form
          - name: type
            desc: 区域类型(普通，特殊，暂存架，标签位)
            type: string
            required: true
            location: form
          - name: AreaType
            desc: 区域属性种类(固定，动态，标签 fixed;dynamically;apriltag)
            type: string
            required: true
            location: form
          - name: TagArea
            desc: 区域标签位
            type: string
            required: true
            location: form
          - name: uplandZ
            desc: 板位内台高度
            type: string
            required: true
            location: form
          - name: teachPlateInsideZ
            desc: 该区域示教板内底边到底边的高度
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            nameList = post_data.get("nameList")
            eoat = post_data.get("eoat")
            pose = post_data.get("pose")
            rotation = post_data.get("rotation")
            offsetZ = post_data.get("offsetZ")
            uplandZ = post_data.get("uplandZ")
            teachPlateInsideZ = post_data.get("teachPlateInsideZ")
            area_type = post_data.get("AreaType")
            tag_area = post_data.get("TagArea")
            atype = post_data.get("type")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            if offsetZ is None:
                offsetZ = 0.0
            if uplandZ is None:
                uplandZ = 0.0
            if teachPlateInsideZ is None:
                teachPlateInsideZ = 0.0

            data["success"] = fao.DatabaseNewArea(nameList, eoat, pose, rotation, offsetZ,
                                                  uplandZ, teachPlateInsideZ, area_type, tag_area, atype)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseGetAllTagAreaView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取所有tagArea区域

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["tagAreas"] = fao.DatabaseGetAllTagArea()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.22 nyz add
class DatabaseGetAreasProcess(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取流程信息

        input:
          - name: areaName
            desc: 区域名称 (对应Area表中的AreaName字段)
            type: string
            required: true
            location: form
          - name: processType
            desc: 流程类型 (对应流程表中的ProcessType字段 Pick，Place，Work，Safe四个备选值)
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            areaName = post_data.get("areaName")
            processType = post_data.get("processType")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["Process"] = fao.DatabaseGetAreasProcess(areaName, processType)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.07 nyz add
class DatabaseGetLinksProcess(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取捷径流程信息

        input:
          - name: link
            desc: link名称 (对应t_links表中的Link字段)
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            link = post_data.get("link")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["Process"] = fao.DatabaseGetLinksProcess(link)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.07 nyz add
class DatabaseGetAllLinkPose(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取捷径流程信息

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["LinkPose"] = fao.DatabaseGetAllLinkPose()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.08 nyz add
class DatabaseGetAreaPose(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取区域pose

        input:
          - name: areaName
            desc: 区域名称 (对应Area表中的AreaName字段)
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area_name = post_data.get("areaName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["pose"] = fao.DatabaseGetAreaPose(area_name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.09 nyz add
class DatabaseSaveNewLink(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取区域pose

        input:
          - name: linkNmae
            desc: 捷径名称
            type: string
            required: true
            location: form
          - name: areaFrom
            desc: 起始区域名称
            type: string
            required: true
            location: form
          - name: areaTo
            desc: 结束区域名称
            type: string
            required: true
            location: form
          - name: poseFrom
            desc: 起始Pose
            type: string
            required: true
            location: form
          - name: poseTo
            desc: 结束Pose
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            linkName = post_data.get("linkName")
            areaFrom = post_data.get("areaFrom")
            areaTo = post_data.get("areaTo")
            poseFrom = post_data.get("poseFrom")
            poseTo = post_data.get("poseTo")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.DatabaseSaveNewLink(linkName, areaFrom, areaTo, poseFrom, poseTo)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.10 nyz add
class DatabaseDeleteLink(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 删除捷径

        input:
          - name: linkNmae
            desc: 捷径名称
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            linkName = post_data.get("linkName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.DatabaseDeleteLink(linkName)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.11 nyz add
class DatabaseUpdateLinkProcess(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 捷径流程更新

        input:
          - name: link
            desc: 捷径名称
            type: string
            required: true
            location: form
          - name: processList
            desc: 捷径流程
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            link = post_data.get("link")
            processList = post_data.get("processList")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.DatabaseUpdateLinkProcess(link, processList)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.22 nyz add
class DatabaseGetWaypoints(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取路点信息

        input:
          - name: areaName
            desc: 区域名称 (对应Area表中的AreaName字段)
            type: string
            required: true
            location: form
          - name: Pose
            desc: Pose (Base, Out, Prepare, On 等)
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            areaName = post_data.get("areaName")
            Pose = post_data.get("Pose")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["waypoint"] = fao.DatabaseGetWaypoints(areaName, Pose)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.23 nyz add
class DatabaseGetCacheAreaPose(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取所在区域和Pose

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form

        ret:
          - name: areaName
            desc: 所在区域名称
            type: string
            required: true
            location: form
          - name: Pose
            desc: 所在区域Pose
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["AreaPose"] = fao.DatabaseGetCacheAreaPose()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.23 nyz add
class DatabaseGetCurrentWaypoint(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取当前路点信息

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["waypoint"] = fao.DatabaseGetCurrentWaypoint()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.25 nyz add
class DatabaseStackContinuation(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 设置暂存架连番

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.DatabaseStackContinuation()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.25 nyz add
class DatabaseGetRealNameList(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取RealName列表

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["zooms"] = fao.DatabaseGetRealNameList()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.27 nyz add
class DatabaseGetLogData(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取Log数据

        input:
          - name: startDate
            desc: 查询开始时间
            type: string
            required: true
            location: form
          - name: endDate
            desc: 查询结束时间
            type: string
            required: true
            location: form
          - name: level
            desc: 查看日志的level筛选
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            startDate = post_data.get("startDate")
            endDate = post_data.get("endDate")
            level = post_data.get("level")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["logs"] = fao.DatabaseGetLogData(startDate, endDate, level)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.01 nyz add
class DatabaseUpdateProcess(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 保存修改流程

        input:
          - name: areaName
            desc: 区域名称
            type: string
            required: true
            location: form
          - name: processType
            desc: 流程类型
            type: string
            required: true
            location: form
          - name: processList
            desc: 流程列
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            areaName = post_data.get("areaName")
            processType = post_data.get("processType")
            processList = post_data.get("processList")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.DatabaseUpdateProcess(areaName, processType, processList)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.02 nyz.add
class DatabaseSaveWaypoint(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 保存修改流程

        input:
          - name: areaName
            desc: 区域名称
            type: string
            required: true
            location: form
          - name: Pose
            desc: Pose
            type: string
            required: true
            location: form
          - name: waypoint
            desc: 路点信息
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            areaName = post_data.get("areaName")
            Pose = post_data.get("Pose")
            waypoint = post_data.get("waypoint")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["success"] = fao.DatabaseSaveWaypoint(areaName, Pose, waypoint)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.06 nyz add
class DatabaseFindLinksData(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 检索捷径数据

        input:
          - name: areaName1
            desc: 区域名称1
            type: string
            required: true
            location: form
          - name: areaName2
            desc: 区域名称2
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            areaName1 = post_data.get("areaName1")
            areaName2 = post_data.get("areaName2")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["links"] = fao.DatabaseFindLinksData(areaName1, areaName2)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.04.07 nyz add
class DatabaseCheckProcess(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 流程相关数据check

        input:
          - name: area
            desc: 区域
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area = post_data.get("area")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["check"] = fao.DatabaseCheckProcess(area)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseGetConsumableData(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取耗材信息

        input:
          - name: token
            desc: token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["data"] = fao.DatabaseGetConsumableData()
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseSaveConsumableData(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 保存耗材信息

        input:
          - name: id
            desc: 耗材id
            type: string
            required: true
            location: form
          - name: consumable_type
            desc: 耗材类型
            type: string
            required: true
            location: form
          - name: name
            desc: 耗材名称
            type: string
            required: true
            location: form
          - name: wells
            desc: 孔数
            type: string
            required: true
            location: form
          - name: offset_inside_z
            desc: 内底高
            type: string
            required: true
            location: form
          - name: offset_uncover_z
            desc: 开盖偏移
            type: string
            required: true
            location: form
          - name: offset_lid_bottom
            desc: 开盖抓取位到盖子底边的高度(如果示教时没有抓底边，则与示教位做差后记录)
            type: string
            required: true
            location: form
          - name: offset_covered
            desc: 带盖搬运的抓取位置 相对于示教点的偏移，一般是向下偏移，所以一般是0或负值。
            type: string
            required: true
            location: form
          - name: cover_squeexe
            desc: 开合盖抓取时电爪数值 (纵,横版夹爪值 半角逗号分隔)
            type: string
            required: true
            location: form
          - name: offset_bottom
            desc: 距离示教位的偏移值
            type: string
            required: true
            location: form
          - name: squeeze
            desc: 抓手抓紧时的夹爪间距，抓手单位 (纵,横版夹爪值 半角逗号分隔)
            type: string
            required: true
            location: form
          - name: unsqueeze
            desc: 抓手松开时的夹爪间距，抓手单位
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            cid = post_data.get("id")
            consumable_type = post_data.get("consumable_type")
            name = post_data.get("name")
            wells = post_data.get("wells")
            offset_inside_z = post_data.get("offset_inside_z")
            offset_uncover_z = post_data.get("offset_uncover_z")
            offset_lid_bottom = post_data.get("offset_lid_bottom")
            offset_bottom = post_data.get("offset_bottom")
            offset_covered = post_data.get("offset_covered")
            cover_squeexe = post_data.get("cover_squeexe")
            squeeze = post_data.get("squeeze")
            unsqueeze = post_data.get("unsqueeze")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            # fao = FAO()
            data["result"] = fao.DatabaseSaveConsumableData(cid, consumable_type, name, wells, offset_inside_z,
                                                            offset_uncover_z, offset_lid_bottom, offset_bottom,
                                                            offset_covered, cover_squeexe, squeeze, unsqueeze)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseUpdateConsumableData(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 更新耗材信息

        input:
          - name: id
            desc: 耗材id
            type: string
            required: true
            location: form
          - name: consumable_type
            desc: 耗材类型
            type: string
            required: true
            location: form
          - name: name
            desc: 耗材名称
            type: string
            required: true
            location: form
          - name: wells
            desc: 孔数
            type: string
            required: true
            location: form
          - name: offset_inside_z
            desc: 内底高
            type: string
            required: true
            location: form
          - name: offset_uncover_z
            desc: 开盖偏移
            type: string
            required: true
            location: form
          - name: offset_lid_bottom
            desc: 开盖时抓取位到盖底部的高度
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            cid = post_data.get("id")
            consumable_type = post_data.get("consumable_type")
            name = post_data.get("name")
            wells = post_data.get("wells")
            offset_inside_z = post_data.get("offset_inside_z")
            offset_uncover_z = post_data.get("offset_uncover_z")
            offset_lid_bottom = post_data.get("offset_lid_bottom")
            offset_bottom = post_data.get("offset_bottom")
            offset_covered = post_data.get("offset_covered")
            cover_squeexe = post_data.get("cover_squeexe")
            squeeze = post_data.get("squeeze")
            unsqueeze = post_data.get("unsqueeze")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["result"] = fao.DatabaseUpdateConsumableData(cid, consumable_type, name, wells, offset_inside_z,
                                                              offset_uncover_z, offset_lid_bottom, offset_bottom,
                                                              offset_covered, cover_squeexe, squeeze, unsqueeze)

            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseDeleteConsumableData(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 更新耗材信息

        input:
          - name: id
            desc: 耗材id
            type: string
            required: true
            location: form
          - name: token
            desc: token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            cid = post_data.get("id")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data["result"] = fao.DatabaseDeleteConsumableData(cid)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                                  PeripheralControl                                                   #
########################################################################################################################
# actionControl
# 2023.03.13 nyz add
class PeripheralControl(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 外围设备控制

        input:
          - name: peripheral
            desc: 外围设备名称
            type: string
            required: true
            location: form
          - name: actionType
            desc: 动作类型
            type: string
            required: true
            location: form
          - name: value
            desc: 动作参数值
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            peripheral = post_data.get("peripheral")
            actionType = post_data.get("actionType")
            value = post_data.get("value")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.PeripheralControl(peripheral, actionType, value)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.04.26 nyz add
class VehicleMoveView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 下装移动

        input:
          - name: position
            desc: 移动目标位置
            type: string
            required: true
            location: form
          - name: velocity
            desc: 移动速度
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            position = post_data.get("position")
            velocity = post_data.get("velocity")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.VehicleSetPosition(position, velocity, 1000)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleHomeView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 下装回零

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.VehicleHome()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleStopView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 下装Stop

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.VehicleStop()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleResetView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 下装Reset

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.VehicleReset()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.04.26 nyz add end


# 2023.11.21 nyz add
class CalibrateLocationView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - CalibrateLocation - 视觉校准当前位置点.

        input:
          - name: area
            desc: 需要校准的位置区域
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area = post_data.get("area")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptCalibrateLocation(area)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetCameraJpgView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取当前定位相机的图片

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.getCameraJpg()
            data['jpg'] = "temp_file/camera.jpg"
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetCameraOffsetView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取当前定位相机的图片

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data['offset'] = fao.getCameraOffset()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.11.21 nyz add end


# 2023.12.21 nyz add
class AgvControlMotionView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: AGV手动控制移动

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
          - name: vx
            desc: X方向的速度
            type: string
            required: true
            location: form
          - name: vy
            desc: Y方向的速度
            type: string
            required: true
            location: form
          - name: vw
            desc: 转弯速度
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            vx = float(post_data.get("vx"))
            vy = float(post_data.get("vy"))
            vw = float(post_data.get("vw"))
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.vehicle_direction_motion(vx, vy, vw)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AgvControlKeepView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: AGV保持运动

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.vehicle_direction_motion_keep()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AgvControlStopView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: AGV控制运动停止

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.vehicle_direction_motion_stop()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetAgvMapListView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取仙工AGV地图列表信息

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data['maps'] = fao.getAgvMapList()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetAgvLoadMapView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取仙工AGV地图列表信息

        input:
          - name: mapName
            desc: Access token
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            map = post_data.get("mapName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            # update by nyz 2024.2.2 downloadmap
            # data['maps'] = fao.getAgvMap(map)
            # response.Success(data=data)
            fao.getAgvMap(map)
            data['maps'] = "temp_file/map.txt"
            response.Success(data=data)
            # update by nyz 2024.2.2 downloadmap end
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetAgvMoveToView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: AGV运动到某点

        input:
          - name: location
            desc: location
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            location = post_data.get("location")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptMoveTo(location)
            data['result'] = True
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.12.21 nyz add end


# 2023.07.06 nyz add
class UncoverView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 开盖

        input:
          - name: uncoverArea
            desc: 开盖的位置
            type: string
            required: true
            location: form
          - name: storeLidArea
            desc: 存放盖子的位置
            type: string
            required: true
            location: form
          - name: consumableID
            desc: 开盖耗材ID
            type: string
            required: true
            location: form
          - name: wait
            desc: wait
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            uncoverArea = post_data.get("uncoverArea")
            storeLidArea = post_data.get("storeLidArea")
            consumableID = post_data.get("consumableID")
            wait = post_data.get("wait")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.Uncover(uncoverArea, storeLidArea, consumableID, wait=wait)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CoverView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 开盖

        input:
          - name: storeLidArea
            desc: 取盖的位置
            type: string
            required: true
            location: form
          - name: coverArea
            desc: 合盖的位置
            type: string
            required: true
            location: form
          - name: consumableID
            desc: 开盖耗材ID
            type: string
            required: true
            location: form
          - name: wait
            desc: wait
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            storeLidArea = post_data.get("storeLidArea")
            coverArea = post_data.get("coverArea")
            consumableID = post_data.get("consumableID")
            wait = post_data.get("wait")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.Cover(storeLidArea, coverArea, consumableID, wait=wait)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.07.06 nyz add end


# 2023.03.14 nyz add
class GripControlView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 夹爪控制

        input:
          - name: actionType
            desc: 动作类型
            type: string
            required: true
            location: form
          - name: value
            desc: 动作参数值
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            actionType = post_data.get("actionType")
            value = post_data.get("value")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.GripControl(actionType, value)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                                  Command                                                             #
########################################################################################################################
# region 命令
# 2023.03.30 nyz add
class CommandTransfer(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 执行指令 Transfer.

        input:
          - name: source
            desc: source
            type: string
            required: true
            location: form
          - name: target
            desc: target
            type: string
            required: true
            location: form
          - name: consumable
            desc: consumable
            type: string
            required: true
            location: form
          - name: vel
            desc: vel
            type: string
            required: true
            location: form
          - name: acc
            desc: acc
            type: string
            required: true
            location: form
          - name: wait
            desc: wait
            type: string
            required: true
            location: form
          - name: covered
            desc: covered
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            source = post_data.get("source")
            target = post_data.get("target")
            consumable = post_data.get("consumable")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            wait = post_data.get("wait")
            covered = post_data.get("covered")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            if vel < 0:
                vel = None
                acc = None
            # fao = FAO()
            if consumable == 0:
                fao.Transfer(source, target, vel, acc, None, wait)
            else:
                fao.Transfer(source, target, vel, acc, consumable, wait, covered)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandPick(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 执行指令 Pick.

        input:
          - name: target
            desc: target
            type: string
            required: true
            location: form
          - name: consumable
            desc: consumable
            type: string
            required: true
            location: form
          - name: vel
            desc: vel
            type: string
            required: true
            location: form
          - name: acc
            desc: acc
            type: string
            required: true
            location: form
          - name: wait
            desc: wait
            type: string
            required: true
            location: form
          - name: covered
            desc: covered
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            target = post_data.get("target")
            consumable = post_data.get("consumable")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            wait = post_data.get("wait")
            covered = post_data.get("covered")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            if vel < 0:
                vel = None
                acc = None
            # fao = FAO()
            if consumable == 0:
                fao.Pick(target, vel, acc, None, wait)
            else:
                fao.Pick(target, vel, acc, consumable, wait, covered)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandPlace(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 执行指令 Place.

        input:
          - name: target
            desc: target
            type: string
            required: true
            location: form
          - name: consumable
            desc: consumable
            type: string
            required: true
            location: form
          - name: vel
            desc: vel
            type: string
            required: true
            location: form
          - name: acc
            desc: acc
            type: string
            required: true
            location: form
          - name: wait
            desc: wait
            type: string
            required: true
            location: form
          - name: covered
            desc: covered
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            target = post_data.get("target")
            consumable = post_data.get("consumable")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            wait = post_data.get("wait")
            covered = post_data.get("covered")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            if vel < 0:
                vel = None
                acc = None
            # fao = FAO()
            if consumable == 0:
                fao.Place(target, vel, acc, None, wait)
            else:
                fao.Place(target, vel, acc, consumable, wait, covered)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandPerform(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 执行指令 Perform.

        input:
          - name: target
            desc: target
            type: string
            required: true
            location: form
          - name: consumable
            desc: consumable
            type: string
            required: true
            location: form
          - name: vel
            desc: vel
            type: string
            required: true
            location: form
          - name: acc
            desc: acc
            type: string
            required: true
            location: form
          - name: wait
            desc: wait
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            target = post_data.get("target")
            consumable = post_data.get("consumable")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            wait = post_data.get("wait")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            if vel < 0:
                vel = None
                acc = None
            # fao = FAO()
            if consumable == 0:
                fao.Perform(target, vel, acc, None, wait)
            else:
                fao.Perform(target, vel, acc, consumable, wait)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandReturnToSafe(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 执行指令 ReturnToSafe.

        input:
          - name: target
            desc: target
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            target = post_data.get("target")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            fao.ReturnToSafe(target)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandTeachArray(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 执行指令 TeachArray.

        input:
          - name: area
            desc: area
            type: string
            required: true
            location: form
          - name: calcType
            desc: calcType
            type: string
            required: true
            location: form
          - name: poses
            desc: poses
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area = post_data.get("area")
            calc_type = post_data.get("calcType")
            poses = post_data.get("poses")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.TeachArray(area, calc_type, poses)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                                  Script                                                              #
########################################################################################################################
# region 脚本
class ScriptExecScriptView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 执行脚本.

        input:
          - name: contents
            desc: 脚本内容
            type: string
            required: true
            location: form
          - name: arguments
            desc: 脚本参数
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            contents = post_data.get("contents")
            arguments = post_data.get("arguments")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data = fao.ExecScript(contents, arguments)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptExecScriptByNameView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 根据名称执行脚本.

        input:
          - name: name
            desc: 脚本名
            type: string
            required: true
            location: form
          - name: arguments
            desc: 脚本参数
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            arguments = post_data.get("arguments")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data = fao.ExecScriptByName(name, arguments)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptStopScriptView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 停止脚本执行.

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.StopScript()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptSaveScriptView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 保存脚本.

        input:
          - name: name
            desc: 脚本名
            type: string
            required: true
            location: form
          - name: contents
            desc: 脚本内容
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            contents = post_data.get("contents")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.SaveScript(name, contents)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptDeleteScriptView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 删除脚本.
        ret:
        err: 404
        input:
          - name: name
            desc: 脚本名
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.DeleteScript(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetScriptView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取脚本内容.

        ret:
          - name: contents
            desc: 脚本内容
            type: string

        input:
          - name: name
            desc: 脚本名
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            contents = fao.GetScript(name)
            data["contents"] = contents
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetScriptListView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取脚本名称列表.

        ret:
          - name: list
            desc: 脚本名称列表
            type: array

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            script_list = fao.GetScriptList()
            data["list"] = script_list
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetScriptStatusView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取脚本状态.

        ret:
          - name: status
            desc: 获取到的当前脚本执行状态
            type: integer

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            status = fao.GetScriptStatus()
            data["status"] = status
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


# region 脚本API
# 2023.02.25 sjhunag modify
class ScriptGripActionView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GripAction - 抓手控制.

        input:
          - name: action_type
            desc: 抓手动作名称
            type: string
            required: true
            location: form
          - name: value
            desc: 动作参数
            type: string
            required: true
            location: form
          - name: grasp
            desc: 是否抓取到物体
            type: integer
            required: false
            location: form
          - name: access
            desc: 是否不做检查
            type: integer
            required: false
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            action_type = post_data.get("action_type")
            value = post_data.get("value")
            grasp = post_data.get("grasp")
            access = post_data.get("access")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptGripAction(action_type, value, grasp, access)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.25 sjhunag add
class ScriptPeripheralActionView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - PeripheralAction - 外围设备控制.

        ret:
          - name: result
            desc: 动作执行完后获取到的数据
            type: string

        input:
          - name: peripheral
            desc: 外围设备名称
            type: string
            required: true
            location: form
          - name: action_type
            desc: 动作类型
            type: string
            required: true
            location: form
          - name: value
            desc: 参数
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            peripheral = post_data.get("peripheral")
            action_type = post_data.get("action_type")
            value = post_data.get("value")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            result = fao.ScriptPeripheralAction(peripheral, action_type, value)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetCurLocationView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GetCurLocation - 获取当前下装移动工具位置点.

        ret:
          - name: location
            desc: 当前位置点
            type: string/number

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            cur_location = fao.ScriptGetCurLocation()
            data["location"] = cur_location
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetCurLockView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GetCurLock - 获取当前下装移动工具控制权.

        ret:
          - name: lock
            desc: 当前下装移动工具控制权
            type: string

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            cur_lock = fao.ScriptGetCurLock()
            data["lock"] = cur_lock
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetBatteryView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GetBattery - 获取当前下装移动工具电池信息.

        ret:
          - name: battery
            desc: 当前下装移动工具电池信息
            type: string

        input:

        ...
        """

        response = XimagingRes()
        data = {}
        try:
            battery = fao.ScriptGetBattery()
            data["battery"] = battery
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptMoveToView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - MoveTo - 控制下装移动工具运动.

        input:
          - name: location
            desc: 下装移动工具位置点
            type: string
            required: true
            location: form
          - name: vel
            desc: 运动速度
            type: number
            required: true
            location: form
          - name: acc
            desc: 运动加速度
            type: number
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            location = post_data.get("location")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptMoveTo(location, vel, acc)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptCalibrateLocationView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - CalibrateLocation - 视觉校准当前位置点.

        input:
          - name: area
            desc: 需要校准的位置区域
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area = post_data.get("area")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptCalibrateLocation(area)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetLocationOffsetView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GetLocationOffset - 获取视觉定位偏差.

        ret:
          - name: offset
            desc: 定位偏差 [x, y, rz, depth]
            type: array

        input:
          - name: area
            desc: 需要获取的位置区域
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area = post_data.get("area")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            offset = fao.ScriptGetLocationOffset(area)
            data["offset"] = offset
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptSetCurLocationOffsetView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - SetCurLocationOffset.

        input:
          - name: location
            desc: 当前定位点
            type: string
            required: true
            location: form
          - name: name
            desc: 标签名称
            type: string
            required: true
            location: form
          - name: location_offset
            desc: 当前定位偏差
            type: array
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            location = post_data.get("location")
            name = post_data.get("name")
            location_offset = post_data.get("location_offset")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptSetCurLocationOffset(location, name, location_offset)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetCurLocationOffsetView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GetCurLocationOffset - 获取当前下装移动工具定位点定位偏差.

        ret:
          - name: offset
            desc: 当前下装移动工具定位点定位偏差
            type: string

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            offset = fao.ScriptGetCurLocationOffset()
            data["offset"] = offset
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptClearCurLocationOffsetView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - ClearCurLocationOffset - 清除定位点定位偏差.

        ret:

        input:
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptClearCurLocationOffset()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptAlignLocationView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - AlignLocation - 标签对齐.

        ret:

        input:
          - name: area
            desc: 需要对齐的目标校准点名称
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area = post_data.get("area")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptAlignLocation(area)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptCalcPoseBaseLocationView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - CalcPoseBaseLocation - 计算位置偏移.

        ret:
          - name: pos
            desc: 计算后的目标位姿
            type: array

        input:
          - name: current_pos
            desc: 对齐后的视觉校准点位姿
            type: array
            required: true
            location: form
          - name: base_pos
            desc: 示教的视觉校准点位姿
            type: array
            required: true
            location: form
          - name: target_pos
            desc: 需要计算的目标位姿
            type: array
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            current_pos = post_data.get("current_pos")
            base_pos = post_data.get("base_pos")
            target_pos = post_data.get("target_pos")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            pos = fao.ScriptCalcPoseBaseLocation(current_pos, base_pos, target_pos)
            data["pos"] = pos
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptTeachView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - Teach - 示教机械臂位姿.

        input:
          - name: pose
            desc: 示教动作名称
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            pose = post_data.get("pose")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptTeach(pose)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetPoseView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GetPose - 获取机械臂位姿.

        ret:
          - name: waypoint
            desc: 机械臂位姿
            type: array

        input:
          - name: area
            desc: 动作所属区域
            type: string
            required: true
            location: form
          - name: pose
            desc: 动作名称
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area = post_data.get("area")
            pose = post_data.get("pose")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            waypoint = fao.ScriptGetPose(area, pose)
            data["waypoint"] = waypoint
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.14 sjhunag add
class ScriptGetCurrentPoseView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GetCurrentPose - 获取当前机械臂位姿.

        ret:
          - name: waypoint
            desc: 当前机械臂位姿
            type: array

        input:
          - name: model
            desc: 位姿格式 (目前支持旋转矩阵ROTATION_MATRIX、四元数QUATERNION、欧拉角EULER)
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            model = post_data.get("model")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            waypoint = fao.ScriptGetCurrentPose(model)
            data["waypoint"] = waypoint
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptMoveView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - Move - 控制机械臂运动.
        ret:
        err: 404
        input:
          - name: waypoint
            desc: 机械臂位姿参数
            type: array
            required: true
            location: form
          - name: motion
            desc: 运动模式
            type: string
            required: true
            location: form
          - name: vel
            desc: 运动速度
            type: number
            required: true
            location: form
          - name: acc
            desc: 运动加速度
            type: number
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            waypoint = post_data.get("waypoint")
            motion = post_data.get("motion")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptMove(waypoint, motion, vel, acc)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptForwardView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - Forward - 正解.

        ret:
          - name: waypoint
            desc: 机械臂正解后的位姿
            type: array

        input:
          - name: waypoint
            desc: 需要正解的机械臂位姿
            type: array
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            waypoint = post_data.get("waypoint")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            waypoint_forward = fao.ScriptForward(waypoint)
            data["waypoint"] = waypoint_forward
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptInverseView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - Inverse - 逆解.

        ret:
          - name: waypoint
            desc: 机械臂逆解后的位姿
            type: array

        input:
          - name: waypoint
            desc: 需要逆解的机械臂位姿
            type: array
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            waypoint = post_data.get("waypoint")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            waypoint_inverse = fao.ScriptInverse(waypoint)
            data["waypoint"] = waypoint_inverse
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptResetRobotView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - Reset Robot - 重置机械臂错误.

        input:
          - name: recover
            desc: Access token
            type: integer
            required: true
            location: form
          - name: clear
            desc: Access token
            type: integer
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            recover = post_data.get("recover")
            clear = post_data.get("clear")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ScriptResetRobot(recover, clear)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetConsumableView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Script API - GetConsumable - 获取耗材数据.

        ret:
          - name: consumable_data
            desc: 耗材数据
            type: array

        input:
          - name: consumable
            desc: 耗材标号
            type: integer
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            consumable = post_data.get("consumable")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            consumable_data = fao.ScriptGetConsumable(consumable)
            data["consumable_data"] = consumable_data
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                                App Manager                                                           #
########################################################################################################################
# 2023.10.16 sjhuang add
class AppStartView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 启动对应名称的App.

        input:
          - name: name
            desc: App名
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.AppStart(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppRestartView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 重新启动对应名称的App.

        input:
          - name: name
            desc: App名
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.AppRestart(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppStopView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 停止对应名称的App.

        input:
          - name: name
            desc: App名
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.AppStop(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppStateView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取App运行状态

        input:
          - name: name
            desc: App名
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form

        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data['state'] = fao.AppState(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppErrorView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取App的错误

        input:
          - name: name
            desc: App名
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form

        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            data['error'] = fao.AppError(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppAppsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取当前的App名称列表

        input:
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            data['list'] = fao.AppGetList()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppEmitSignalView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 执行App对应的方法

        input:
          - name: name
            desc: App名
            type: string
            required: true
            location: form
          - name: func
            desc: 目标方法名
            type: string
            required: true
            location: form
          - name: args
            desc: 目标方法参数
            type: string
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form

        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            func = post_data.get("func")
            args = post_data.get("args")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data['result'] = fao.AppEmitSignal(name, func, args)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.10.16 sjhuang end


########################################################################################################################
#                                                  Access                                                              #
########################################################################################################################
# 2023.02.22 sjhunag add
# region Access
class AccessGetEnumView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取相关枚举值.

        ret:
          - name: enum
            desc: 枚举值
            type: array

        input:
          - name: key
            desc: 枚举关键字（可缺省，获取所有枚举）
            type: string
            required: false
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            key = post_data.get("key")
            # fao = FAO()
            enum_dict = fao.GetEnum(key)
            data["enum"] = enum_dict
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AccessResetRobotView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 重置机器人事件.

        input:
          - name: recover
            desc: Access token
            type: integer
            required: true
            location: form
          - name: clear
            desc: Access token
            type: integer
            required: true
            location: form
          - name: token
            desc: Access token
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            recover = post_data.get("recover")
            clear = post_data.get("clear")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # fao = FAO()
            fao.ResetRobot(recover, clear)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                                 Network                                                              #
########################################################################################################################
# 2023.03.08 sjhunag add
class NetworkIfconfigView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Ifconfig指令.

        ret:
          - name: ifconfig
            desc: 执行返回的消息
            type: string

        input:
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            result = Network.ifconfig()
            data["ifconfig"] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class NetworkPingView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: Ping指令.

        ret:
          - name: ping
            desc: 执行返回的消息
            type: string

        input:
          - name: ip
            desc: 目标ip
            type: integer
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            ip = post_data.get("ip")
            result = Network.ping(ip)
            data["ping"] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.08 sjhunag add end


# 2023.07.10 sjhunag add
class NetworkNetcardsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取网卡信息.

        ret:
          - name: netcards
            desc: 包含网卡信息的json内容
            type: array

        input:
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            result = Network.netcards()
            data["netcards"] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class NetworkSetNetcardToDHCPView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 设置网卡为默认DHCP模式

        ret:

        input:
          - name: netcard
            desc: 网卡名称
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            netcard = post_data.get("netcard")
            Network.set_netcard_to_dhcp(netcard)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class NetworkSetNetcardView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 设置网卡信息（地址，网关）

        ret:

        input:
          - name: netcard
            desc: 网卡名称
            type: string
            required: true
            location: form
          - name: ip
            desc: IP地址
            type: string
            required: true
            location: form
          - name: mask
            desc: 子网掩码
            type: string
            required: true
            location: form
          - name: gateway
            desc: 网关地址
            type: string
            required: true
            location: form
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            netcard = post_data.get("netcard")
            ip = post_data.get("ip")
            mask = post_data.get("mask")
            gateway = post_data.get("gateway")
            Network.set_netcard(netcard, ip, mask, gateway)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.07.10 sjhunag add end


# 2023.07.11 sjhunag add
class NetworkClientsView(APIView):
    schema = CustomSchema()

    def post(self, request, *args, **kwargs):
        """
        ---
        desc: 获取当前客户端信息

        ret:
          - name: clients
            desc: 返回当前连接的客户端信息
            type: string

        input:

        ...
        """

        response = XimagingRes()
        data = {}
        try:
            data['clients'] = biosen_server.clients
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


########################################################################################################################
#                                                   Test                                                               #
########################################################################################################################
# region 测试接口
# 区域点位同步
class SynchronizationAreaView(APIView):
    schema = CustomSchema()

    def get(self, request, *args, **kwargs):
        """
        ---
        desc: 区域点位同步.

        ret:
          - name: vehicle_id
            desc: 下装移动工具在调度系统中的id（无接入或者非AGV下装该字段为空）
            type: string
          - name: vehicle_name
            desc: 下装移动工具在调度系统中的名称（无接入或者非AGV下装该字段为空）
            type: string
          - name: group
            desc: 下装移动工具在调度系统中的组名称（无接入或者非AGV下装该字段为空）
            type: string
          - name: areas
            desc: 点位信息
            type: array

        input:
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            # fao = FAO()
            data = fao.TrySyncAreas()
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                                WebSocket                                                             #
########################################################################################################################
# 2023.02.14 sjhunag add
# region WebSocket
# 监视器
def WebSocketMonitor(request):
    uwsgi.websocket_handshake()
    try:
        # fao = FAO()
        data = {"waypoint": None}
        while True:
            message = uwsgi.websocket_recv_nb()
            if message:
                if message.decode('utf-8') == "quit":
                    break
            # 获取机器人姿态
            try:
                pose = fao.current_pose
            except Exception as err:
                print("websockets 'current_pose' error: ", XIMAGING_ERROR_UNKNOWN, repr(err))
                time.sleep(2)
            else:
                data["waypoint"] = pose

            uwsgi.websocket_send(json.dumps(data))
            time.sleep(0.1)
    except Exception as err:
        print("websockets error: ", XIMAGING_ERROR_UNKNOWN, repr(err))
    return HttpResponse(None)


# 日志推送
def WebSocketLogger(request):
    uwsgi.websocket_handshake()
    logger = LoggerManager()
    random_payload = random.sample(string.ascii_letters + string.digits, 8)
    payload = "%s#%s" % (str(time.monotonic()), random_payload)
    uid = base64.b64encode(payload.encode("utf-8")).decode("utf-8")
    try:
        logger.tail.register(uid)
        while True:
            message = uwsgi.websocket_recv_nb()
            if message:
                if message.decode('utf-8') == "quit":
                    break
            data = logger.tail.seek(uid)
            if data:
                uwsgi.websocket_send(json.dumps(data))
            time.sleep(0.1)
    except Exception as err:
        print("websockets error: ", XIMAGING_ERROR_UNKNOWN, repr(err))
    finally:
        logger.tail.unregister(uid)
    return HttpResponse(None)


# 事件推送
def WebSocketEvent(request):
    uwsgi.websocket_handshake()
    events = []
    try:
        while True:
            message = uwsgi.websocket_recv_nb()
            if message:
                if message.decode('utf-8') == "quit":
                    break
            cur_events = fao.events

            # update by nyz 2023.04.01
            if len(events) > 0 and len(list(cur_events.keys())) < 1:
                uwsgi.websocket_send("Events Clear")
            # update end by nyz 2023.04.01

            for timestamp in cur_events.keys():
                if timestamp not in events:
                    uwsgi.websocket_send(cur_events[timestamp])
            events = list(cur_events.keys())
            time.sleep(0.1)
    except Exception as err:
        print("websockets error: ", XIMAGING_ERROR_UNKNOWN, repr(err))
    return HttpResponse(None)
# endregion
