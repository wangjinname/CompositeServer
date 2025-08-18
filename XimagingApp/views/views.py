import os
import shutil
import subprocess
import time
import uwsgi
import json
import random
import base64
import string

from django.http.response import HttpResponse
from rest_framework.response import Response
from rest_framework.views import APIView

from .utils.response import XimagingRes
from .utils.schema import CustomSchema, schema_decorator
from .utils.accesstoken import AccessToken
from .utils.network import Network
from .utils.upgrade import Upgrade
from .utils.version import *

from BiosenServer.biosen_server import BiosenServer

from XimagingApp.kernel.FAO import FAO

from resources import UPGRADE_PATH
from resources import BACKUP_PATH

from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('views')

########################################################################################################################
#                                                 Startup                                                              #
########################################################################################################################
# 系统更新组件
upgrade = Upgrade()
# 接口模块（Function access object）
fao = FAO()
# Biosen驱动
biosen_server = BiosenServer()
if not biosen_server.isAlive:
    biosen_server.start()


########################################################################################################################
#                                                 APIView                                                              #
########################################################################################################################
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
#                                                 Version                                                              #
########################################################################################################################
class VersionBackendView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def get(self, request):
        """
        ---
        summary: |
            获取后台版本信息

        desc: |
            获取后台版本信息

        ret:
          - name: version
            desc: 后台版本信息
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            data['version'] = XIMAGING_SERVICE_VERSION
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


########################################################################################################################
#                                              Initialization                                                          #
########################################################################################################################
# region 初始化
class InitializationIsInitializedView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取机器人初始化状态

        desc: |
            获取机器人初始化状态。
            NO_INITIALIZED = 0
            INITIALIZING = 1
            INITIALIZED = 2

        ret:
          - name: status
            desc: 获取到的初始化状态
            type: integer
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            data["status"] = fao.is_initialized
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class InitializationInitializeView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            机器人初始化

        desc: |
            机器人初始化，接口阻塞，直到初始化指令结束。

        input:
          - name: homed
            desc: 机器人是否运动到全局安全位（初始化时自动运动到全局安全位）
            type: integer
            required: false
            location: form
          - name: forced
            desc: 是否强制初始化（忽略当前初始化状态，再次进行初始化）
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            homed = post_data.get("homed")
            forced = post_data.get("forced")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            # 非必须参数，设置默认参数值
            if homed is None:
                homed = 0
            if forced is None:
                forced = 0
            fao.Initialize(homed, forced)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class InitializationFinalizeView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            机器人反初始化

        desc: |
            机器人反初始化，接口阻塞，直到反初始化指令结束。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            fao.Finalize()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                              Configuration                                                           #
########################################################################################################################
# region 配置文件
class ConfigurationConfigurationsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取机器人配置

        desc: |
            获取机器人配置。

        input:
          - name: detail
            desc: 是否获取详细配置
            type: integer
            required: false
            location: form

        ret:
          - name: configurations
            desc: 获取到的机器人配置（详见飞书云文档）
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            detail = post_data.get("detail")
            # 非必须参数，设置默认参数值
            if detail is None:
                detail = 0
            data["configurations"] = fao.ConfigurationGetConfigurations(detail)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ConfigurationUpdateConfigurationsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            更新机器人配置

        desc: |
            更新机器人配置。

        input:
          - name: configurations
            desc: 机器人配置
            type: object
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.ConfigurationSetConfigurations(configurations)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class ConfigurationRobotConfigurationsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取上装机械臂配置

        desc: |
            获取上装机械臂配置。

        input:
          - name: detail
            desc: 是否获取详细配置
            type: integer
            required: false
            location: form

        ret:
          - name: configurations
            desc: 获取到的机械臂配置（详见飞书云文档）
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            detail = post_data.get("detail")
            # 非必须参数，设置默认参数值
            if detail is None:
                detail = 0
            data["configurations"] = fao.ConfigurationGetRobotConfigurations(detail)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class ConfigurationUpdateRobotConfigurationsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            更新上装机械臂配置

        desc: |
            更新上装机械臂配置（暂不支持）。

        input:
          - name: configurations
            desc: 机械臂配置
            type: object
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.ConfigurationSetRobotConfigurations(configurations)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ConfigurationBiosenConfigurationsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取Biosen（驱动） v2.x配置

        desc: |
            获取Biosen（驱动） v2.x配置。

        ret:
          - name: configurations
            desc: 获取到的Biosen配置（详见飞书云文档）
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            data["configurations"] = biosen_server.biosen_config()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ConfigurationUpdateBiosenConfigurationsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            更新Biosen（驱动） v2.x配置

        desc: |
            更新Biosen（驱动） v2.x配置。

        input:
          - name: equipment_id
            desc: 设备ID，格式为IDXXXX
            type: string
            required: true
            location: form
          - name: url
            desc: 中控后端URL（推送地址）
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            equipment_id = post_data.get("equipment_id")
            url = post_data.get("url")
            biosen_server.update_biosen_config(equipment_id, url)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.25 sjhunag add
class ConfigurationActionDeviceConfigurationsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取动作执行设备的基本配置

        desc: |
            获取动作执行设备的基本配置。

        ret:
          - name: configurations
            desc: 获取到的动作执行设备配置（详见飞书云文档）
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            data["configurations"] = fao.ConfigurationGetActionDeviceConfiguration()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# endregion


########################################################################################################################
#                                                Authority                                                             #
########################################################################################################################
# region 控制权
class AuthorityGenerateView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            生成接口令牌（控制权）

        desc: |
            生成接口令牌，分配令牌对应的控制权。

        input:
          - name: robot
            desc: 机器人型号（暂不生效）
            type: string
            required: false
            location: form
          - name: mode
            desc: 控制模式（暂不生效）
            type: string
            required: false
            location: form
          - name: serial
            desc: 机器人序列号（暂不生效）
            type: string
            required: false
            location: form
          - name: forced
            desc: 是否强制获取控制权
            type: integer
            required: false
            location: form

        ret:
          - name: token
            desc: 生成的令牌
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            # robot = post_data.get("robot")
            # mode = post_data.get("mode")
            # serial = post_data.get("serial")
            forced = post_data.get("forced")
            if forced is None:
                forced = 0
            access_token = AccessToken()
            token = access_token.generate(forced=forced)
            # update by nyz 2024.2.22 state manager
            if access_token.isController(token):
                fao.SetStates(EQUIP_STATUS_TEACHING_READY)
            # update by nyz 2024.2.22 state manager end
            data["token"] = token
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityConsumeView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            销毁令牌（控制权）

        desc: |
            销毁令牌，释放令牌对应的控制权。

        input:
          - name: token
            desc: 需要销毁的令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            access_token.consume(token)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthoritySeizeView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            抢夺控制权

        desc: |
            抢夺控制权。

        input:
          - name: token
            desc: 需要获取控制权的令牌
            type: string
            required: true
            location: form
          - name: forced
            desc: 强行获取控制权（强制使之前令牌的控制权失效，且赋予当前令牌控制权）
            type: integer
            required: false
            location: form

        ret:
          - name: result
            desc: 是否抢夺成功
            type: integer
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            forced = post_data.get("forced")
            if forced is None:
                forced = 0
            access_token = AccessToken()
            result = access_token.seize(token, forced)
            data["result"] = int(result)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityLooseView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            释放控制权

        desc: |
            释放控制权。

        input:
          - name: token
            desc: 需要释放控制权的令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 是否释放成功
            type: integer
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.loose(token)
            data["result"] = int(result)
            fao.Loose()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityIsControllerView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            查询令牌是否是控制者

        desc: |
            查询令牌是否是控制者。

        input:
          - name: token
            desc: 需要查询的令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 是否是控制者
            type: integer
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.isController(token)
            data["result"] = int(result)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityIsViewerView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            查询令牌是否是观测者

        desc: |
            查询令牌是否是观测者。

        input:
          - name: token
            desc: 需要查询的令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 是否是观测者
            type: integer
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.isViewer(token)
            data["result"] = int(result)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AuthorityIsAccessibleView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            当前令牌是否有效

        desc: |
            当前令牌是否有效。

        input:
          - name: token
            desc: 需要查询的令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 用户是否有效
            type: integer
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            result = access_token.isAccessible(token)
            data["result"] = int(result)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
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

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置上装机械臂关节步进目标

        desc: |
            步进模式下，设置上装机械臂关节运动目标，并开始运动。

        input:
          - name: steps
            desc: 关节运动步进值，长度匹配关节数量 e.g. [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            type: array
            required: true
            location: form
          - name: velocity
            desc: 关节运动步进速度，速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: acceleration
            desc: 关节运动步进加速度，速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            steps = post_data.get("steps")
            velocity = post_data.get("velocity")
            acceleration = post_data.get("acceleration")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            fao.RobotControlSetJointsStepping(steps, velocity, acceleration)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlSetPoseSteppingView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置上装机械臂末端步进目标

        desc: |
            步进模式下，设置上装机械臂末端目标，并开始运动。

        input:
          - name: steps
            desc: 末端步进方向 [x, y, z, [rx, ry, rz]]，位置单位m，姿态单位°
            type: array
            required: true
            location: form
          - name: velocity
            desc: 末端步进速度，速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: acceleration
            desc: 末端步进加速度，加速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            steps = post_data.get("steps")
            velocity = post_data.get("velocity")
            acceleration = post_data.get("acceleration")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            fao.RobotControlSetPoseStepping(steps, velocity, acceleration)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlSetJointsTuningView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置上装机械臂关节调整目标

        desc: |
            调整模式下，设置上装机械臂关节运动目标，并开始运动。

        input:
          - name: directions
            desc: 关节调整方向，长度匹配关节数量（数值为1，符号表示方向） e.g. [1, 0, 0, 0, 0, 0]
            type: array
            required: true
            location: form
          - name: velocity
            desc: 关节调整速度，速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: acceleration
            desc: 关节调整加速度，加速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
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
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlKeepJointsTuningAliveView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        summary: |
            保持上装机械臂关节调整运动

        ---
        desc: |
            调整模式下，保持上装机械臂关节运动（持续发送，停止保持后，运动会在一定时间内自动停止）。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlKeepJointsTuningAlive()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlStopJointsTuningView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            停止上装机械臂关节调整运动

        desc: |
            调整模式下，停止上装机械臂关节运动。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlStopJointsTuning()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlSetPoseTuningView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置上装机械臂末端位姿调整目标

        desc: |
            调整模式下，设置上装机械臂末端位姿目标，并开始运动。

        input:
          - name: directions
            desc: 末端调整方向，[x, y, z, rx, ry, rz] + [+ , -]， e.g. x+
            type: array
            required: true
            location: form
          - name: velocity
            desc: 末端调整速度，速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: acceleration
            desc: 末端调整加速度，加速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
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
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlKeepPoseTuningAliveView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保持上装机械臂末端位姿调整运动

        desc: |
            调整模式下，保持上装机械臂末端位姿运动（持续发送，停止保持后，运动会在一定时间内自动停止）。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlKeepPoseTuningAlive()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlStopPoseTuningView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            停止上装机械臂末端位姿调整运动

        desc: |
            调整模式下，停止上装机械臂末端位姿运动。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlStopPoseTuning()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlSetMotionView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置末端位姿目标运动

        desc: |
            普通运动模式下，设置末端位姿目标，并开始运动。

        input:
          - name: waypoint
            desc: |
                目标关节，长度与关节数量相等（单位°）与目标位姿，[x, y, z, [rx, ry, rz]]（位置单位m，姿态单位°）
                e.g. {"joint": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "pose": [x, y, z, [rx, ry, rz]]}
            type: object
            required: true
            location: form
          - name: motion
            desc: |
                运动模式
                JMove：下装移动工具先移动到位后，上装机械臂关节运动到位
                LMove：下装移动工具先移动到位后，上装机械臂直线运动到位
                JMoveFirst：上装机械臂关节运动到位后，下装移动工具移动到位
                LMoveFirst：上装机械臂直线运动到位后，下装移动工具移动到位
            type: string
            required: true
            location: form
          - name: vel
            desc: 末端调整速度，速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: acc
            desc: 末端调整加速度，加速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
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
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlKeepMotionAliveView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保持上装机械臂运动

        desc: |
            普通运动模式下，保持上装机械臂运动（持续发送，停止保持后，运动会在一定时间内自动停止）.

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlKeepMotionAlive()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.21 sjhunag add
class RobotControlStopMotionView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            停止上装机械臂运动

        desc: |
            普通运动模式下，停止上装机械臂运动。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data['success'] = fao.RobotControlStopMotion()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.24 sjhunag add
class RobotControlForwardView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            上装机械臂姿态正解

        desc: |
            上装机械臂姿态正解。

        input:
          - name: waypoint
            desc: |
                需要正解的路点信息
                目标关节，长度与关节数量相等（单位°）与目标位姿，[x, y, z, [rx, ry, rz]]（位置单位m，姿态单位°）
                e.g. {"joint": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "pose": [x, y, z, [rx, ry, rz]]}
            type: object
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: waypoint
            desc: |
                正解后的路点信息
                目标关节，长度与关节数量相等（单位°）与目标位姿，[x, y, z, [rx, ry, rz]]（位置单位m，姿态单位°）
                e.g. {"joint": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "pose": [x, y, z, [rx, ry, rz]]}
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            waypoint = post_data.get("waypoint")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            waypoint_forward = fao.RobotControlForward(waypoint)
            data['waypoint'] = waypoint_forward
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.24 sjhunag add
class RobotControlInverseView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            上装机械臂姿态逆解

        desc: |
            上装机械臂姿态逆解。

        input:
          - name: waypoint
            desc: |
                需要逆解的路点信息
                目标关节，长度与关节数量相等（单位°）与目标位姿，[x, y, z, [rx, ry, rz]]（位置单位m，姿态单位°）
                e.g. {"joint": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "pose": [x, y, z, [rx, ry, rz]]}
            type: object
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: waypoint
            desc: |
                逆解后的路点信息
                目标关节，长度与关节数量相等（单位°）与目标位姿，[x, y, z, [rx, ry, rz]]（位置单位m，姿态单位°）
                e.g. {"joint": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "pose": [x, y, z, [rx, ry, rz]]}
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            waypoint = post_data.get("waypoint")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            waypoint_inverse = fao.RobotControlInverse(waypoint)
            data['waypoint'] = waypoint_inverse
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.04.24 nyz add
class RobotControlShutdown(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            上装机械臂急停

        desc: |
            上装机械臂停止（急停）。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlShutdown()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.07.13 sjhuang add
class RobotControlCalibrate(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            上装机械臂校准

        desc: |
            上装机械臂校准

        input:
          - name: forced
            desc: 强制校准
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            forced = post_data.get("forced")
            if forced is None:
                forced = 0
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlCalibrate(forced)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.07.22 sjhuang add
class RobotControlRelease(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            上装机械臂关节解锁

        desc: |
            上装机械臂关节解锁-开启示教模式

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlRelease()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.07.22 sjhuang add
class RobotControlHold(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            上装机械臂关节上锁

        desc: |
            上装机械臂关节上锁-关闭示教模式

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlHold()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.07.22 sjhuang add
class RobotControlTeachingIdentify(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            拖拽示教模型参数自整定

        desc: |
            拖拽示教模型参数自整定

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlTeachingIdentify()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.07.22 sjhuang add
class RobotControlCollisionIdentify(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            碰撞模型参数自整定

        desc: |
            碰撞模型参数自整定

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            # 获取请求数据
            post_data = request.data
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.RobotControlCollisionIdentify()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.12.11 sjhuang add
class RobotControlSetRobotCoordinateByNameView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            根据名称设置上装机械臂坐标系

        desc: |
            根据名称设置上装机械臂坐标系。

        input:
          - name: name
            desc: 坐标系名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.RobotControlSetRobotCoordinateByName(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RobotControlGetRobotCoordinateNameView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            根据名称获取上装机械臂坐标系信息

        desc: |
            根据名称获取上装机械臂坐标系信息。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: name
            desc: 坐标系名称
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

            data["name"] = fao.RobotControlGetRobotCoordinateName()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.1.11 camera相关偏移配置及计算  nyz update
class RobotControlMoveCameraToRobotOffsetView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            视觉伺服，调节上装机械臂位姿

        desc: |
            自动调节上装机械臂，使得相机读标签在正中间。

        input:
          - name: vel
            desc: 末端调整速度，速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: acc
            desc: 末端调整加速度，加速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否调整成功
            type: string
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
            # TODO 这里的返回值比较奇怪
            data["success"] = fao.MoveCameraToRobotOffset(vel, acc)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.03.29 auto teaching by NYZ start
class RobotControlAutoTeachView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            自动示教

        desc: |
            自动示教（暂不支持）。

        input:
          - name: forward_type
            desc: 要示教的版位方向
            type: string
            required: true
            location: form
          - name: camera_height
            desc: 初步调整高度(6cm ~ 15cm)
            type: string
            required: true
            location: form
          - name: teach_height
            desc: 示教到目标位置上方的距离(0cm ~ 5cm)
            type: string
            required: true
            location: form
          - name: move_type
            desc: 初步示教的运动方式(LMove 或 JMove)
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            forward_type = post_data.get("forward_type")
            camera_height = post_data.get("camera_height")
            teach_height = post_data.get("teach_height")
            move_type = post_data.get("move_type")
            speed = post_data.get("speed")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # TODO 自动示教功能
            # data = fao.auto_teach(forward_type, camera_height, teach_height, move_type, speed)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RobotControlFindBoardGetPoseView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取标定板位姿

        desc: |
            获取标定板位姿（暂不支持）。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            forward_type = post_data.get("forward_type")
            camera_height = post_data.get("camera_height")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            # TODO 自动示教功能
            # data = fao.FindBoardGetPose(forward_type, camera_height)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RobotControlP2BoardGetPoseView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取标定板位姿

        desc: |
            获取标定板位姿（暂不支持）。

        input:
          - name: token
            desc: 接口令牌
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
            # TODO 自动示教功能
            # data = fao.P2BoardGetPose()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.03.29 auto teaching by NYZ end

# 2024.1.11 camera相关偏移配置及计算  nyz update end
# 2023.06.13 nyz add （水平仪相关功能）（暂不支持）
# class RobotControlSeparateAdjustPoseLevel(APIView):
#     schema = CustomSchema()
#
#     @schema_decorator
#     def post(self, request):
#         """
#         ---
#         summary: |
#             分离式调水平
#
#         desc: |
#             分离式调水平，可能需要多次调整（暂不支持）。
#
#         input:
#           - name: sourceRx
#             desc: 当前水平仪 rx度数
#             type: string
#             required: true
#             location: form
#           - name: sourceRy
#             desc: 当前水平仪 ry度数
#             type: string
#             required: true
#             location: form
#           - name: targetRx
#             desc: 目标水平仪值 rx
#             type: string
#             required: true
#             location: form
#           - name: targetRy
#             desc: 目标水平仪值 ry
#             type: string
#             required: true
#             location: form
#           - name: token
#             desc: 接口令牌
#             type: string
#             required: true
#             location: form
#         ...
#         """
#         response = XimagingRes()
#         data = {}
#         try:
#             # 获取请求数据
#             post_data = request.data
#             token = post_data.get("token")
#             source_rx = float(post_data.get("sourceRx"))
#             source_ry = float(post_data.get("sourceRy"))
#             target_rx = float(post_data.get("targetRx"))
#             target_ry = float(post_data.get("targetRy"))
#             access_token = AccessToken()
#             if not access_token.isController(token):
#                 response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
#                 return Response(response.dict)
#
#             data["success"] = fao.RobotControlAutoAdjustPoseLevel(source_rx, source_ry, target_rx, target_ry)
#             response.Success(data=data)
#         except BaseError as err:
#             logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
#             response.Failure(err.message_code, err.message_text, data)
#         except Exception as err:
#             logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
#             response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
#         return Response(response.dict)
#
#
# class RobotControlIntegratedAdjustPoseLevel(APIView):
#     schema = CustomSchema()
#
#     @schema_decorator
#     def post(self, request):
#         """
#         ---
#         summary: |
#             一体式调水平
#
#         desc: |
#             一体式调水平. 自动迭代多次调整（暂不支持）
#
#         input:
#           - name: targetRx
#             desc: 目标水平仪值 rx
#             type: string
#             required: true
#             location: form
#           - name: targetRy
#             desc: 目标水平仪值 ry
#             type: string
#             required: true
#             location: form
#           - name: token
#             desc: 接口令牌
#             type: string
#             required: true
#             location: form
#         ...
#         """
#         response = XimagingRes()
#         data = {}
#         try:
#             # 获取请求数据
#             post_data = request.data
#             token = post_data.get("token")
#             target_rx = float(post_data.get("targetRx"))
#             target_ry = float(post_data.get("targetRy"))
#             access_token = AccessToken()
#             if not access_token.isController(token):
#                 response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
#                 return Response(response.dict)
#
#             data["success"] = fao.RobotControlAutoAdjustPoseLevel(target_rx, target_ry)
#             response.Success(data=data)
#         except BaseError as err:
#             logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
#             response.Failure(err.message_code, err.message_text, data)
#         except Exception as err:
#             logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
#             response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
#         return Response(response.dict)
#
#
# class RobotControlGetNowRxRy(APIView):
#     schema = CustomSchema()
#
#     @schema_decorator
#     def post(self, request):
#         """
#         ---
#         summary: |
#             读取水平仪数据
#
#         desc: |
#             一体式水平仪. 读取当前 rx ry 数据（暂不支持）。
#
#         ret:
#
#         input:
#           - name: token
#             desc: 接口令牌
#             type: string
#             required: true
#             location: form
#         ...
#         """
#         response = XimagingRes()
#         data = {}
#         try:
#             # 获取请求数据
#             post_data = request.data
#             token = post_data.get("token")
#             access_token = AccessToken()
#             if not access_token.isController(token):
#                 response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
#                 return Response(response.dict)
#
#             data["data"] = fao.RobotControlGetRxRy()
#             response.Success(data=data)
#         except BaseError as err:
#             logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
#             response.Failure(err.message_code, err.message_text, data)
#         except Exception as err:
#             logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
#             response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
#         return Response(response.dict)
#
#
# class RobotControlSetRelativeZero(APIView):
#     schema = CustomSchema()
#
#     @schema_decorator
#     def post(self, request):
#         """
#         ---
#         summary: |
#             读取水平仪相对0位置
#
#         desc: |
#             一体式水平仪. 设置相对0位置（暂不支持）
#
#         ret:
#
#         input:
#           - name: token
#             desc: 接口令牌
#             type: string
#             required: true
#             location: form
#         ...
#         """
#
#         response = XimagingRes()
#         data = {}
#         try:
#             # 获取请求数据
#             post_data = request.data
#             token = post_data.get("token")
#             access_token = AccessToken()
#             if not access_token.isController(token):
#                 response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
#                 return Response(response.dict)
#
#             data["success"] = fao.RobotControlSetRelativeZero()
#             response.Success(data=data)
#         except BaseError as err:
#             logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
#             response.Failure(err.message_code, err.message_text, data)
#         except Exception as err:
#             logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
#             response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
#         return Response(response.dict)
#
#
# class RobotControlSetAbsoluteZero(APIView):
#     schema = CustomSchema()
#
#     @schema_decorator
#     def post(self, request):
#         """
#         ---
#         summary: |
#             读取水平仪当前数据
#
#         desc: |
#             一体式水平仪. 读取当前 rx ry 数据（暂不支持）
#
#         ret:
#
#         input:
#           - name: token
#             desc: 接口令牌
#             type: string
#             required: true
#             location: form
#         ...
#         """
#         response = XimagingRes()
#         data = {}
#         try:
#             # 获取请求数据
#             post_data = request.data
#             token = post_data.get("token")
#             access_token = AccessToken()
#             if not access_token.isController(token):
#                 response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
#                 return Response(response.dict)
#
#             data["success"] = fao.RobotControlSetAbsoluteZero()
#             response.Success(data=data)
#         except BaseError as err:
#             logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
#             response.Failure(err.message_code, err.message_text, data)
#         except Exception as err:
#             logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
#             response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
#         return Response(response.dict)
#
#
# class RobotControlToRxRyZero(APIView):
#     schema = CustomSchema()
#
#     @schema_decorator
#     def post(self, request):
#         """
#         ---
#         summary: |
#             一体式水平仪. 读取当前 rx ry 数据
#
#         desc: |
#             一体式水平仪. 读取当前 rx ry 数据（暂不支持）
#
#         ret:
#
#         input:
#           - name: token
#             desc: 接口令牌
#             type: string
#             required: true
#             location: form
#         ...
#         """
#         response = XimagingRes()
#         data = {}
#         try:
#             # 获取请求数据
#             post_data = request.data
#             token = post_data.get("token")
#             access_token = AccessToken()
#             if not access_token.isController(token):
#                 response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
#                 return Response(response.dict)
#
#             data["success"] = fao.RobotControlToRxRyZero()
#             response.Success(data=data)
#         except BaseError as err:
#             logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
#             response.Failure(err.message_code, err.message_text, data)
#         except Exception as err:
#             logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
#             response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
#         return Response(response.dict)
# 2023.06.13 nyz end


########################################################################################################################
#                                                 Database                                                             #
########################################################################################################################
# region 数据库
# 2023.02.09 sjhunag add
class DatabaseFindAreasView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            检索区域表中的工作区域信息

        desc: |
            检索区域表中的工作区域信息。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: areas
            desc: 查询到的工作区域数据
            type: string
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

            data["areas"] = fao.DatabaseFindAreas(name, description, rotation)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.15 nyz add
class DatabaseGetEOATsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            检索可用的末端工具

        desc: |
            检索可用的末端工具。

        input:
          - name: token
            desc: 接口令牌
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

            data["EOATs"] = fao.DatabaseGetEOATs()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.15 nyz add
class DatabaseUpdateAreaView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            更新区域信息

        desc: |
            更新区域信息。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否更新成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area_name_list = post_data.get("areaNameList")
            edit_area_eoat = post_data.get("editAreaEOAT")
            area_forward = post_data.get("areaForward")
            area_offset_z = post_data.get("areaOffsetZ")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseUpdateArea(edit_area_eoat, area_forward, area_name_list, area_offset_z)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.15 nyz add
class DatabaseDeleteAreaView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            删除区域信息

        desc: |
            删除区域信息。

        input:
          - name: deleteName
            desc: 删除区域名称 RealArea
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否更新成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            dele_name = post_data.get("deleteName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseDeleteArea(dele_name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.15 nyz add
class DatabaseNewAreaView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            添加区域信息

        desc: |
            添加区域信息。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否更新成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name_list = post_data.get("nameList")
            eoat = post_data.get("eoat")
            pose = post_data.get("pose")
            rotation = post_data.get("rotation")
            offset_z = post_data.get("offsetZ")
            upland_z = post_data.get("uplandZ")
            teach_plate_inside_z = post_data.get("teachPlateInsideZ")
            area_type = post_data.get("AreaType")
            tag_area = post_data.get("TagArea")
            atype = post_data.get("type")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            if offset_z is None:
                offset_z = 0.0
            if upland_z is None:
                upland_z = 0.0
            if teach_plate_inside_z is None:
                teach_plate_inside_z = 0.0

            data["success"] = fao.DatabaseNewArea(name_list, eoat, pose, rotation, offset_z,
                                                  upland_z, teach_plate_inside_z, area_type, tag_area, atype)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseGetAllTagAreaView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取所有标签区域信息

        desc: |
            获取所有标签区域信息。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: tagAreas
            desc: 标签区域信息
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

            data["tagAreas"] = fao.DatabaseGetAllTagArea()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.22 nyz add
class DatabaseGetAreasProcess(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取流程信息

        desc: |
            获取流程信息。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: Process
            desc: 流程信息
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area_name = post_data.get("areaName")
            process_type = post_data.get("processType")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["Process"] = fao.DatabaseGetAreasProcess(area_name, process_type)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.07 nyz add
class DatabaseGetLinksProcess(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取捷径流程信息

        desc: |
            获取捷径流程信息。

        input:
          - name: link
            desc: link名称 (对应t_links表中的Link字段)
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: Process
            desc: 捷径流程信息
            type: string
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

            data["Process"] = fao.DatabaseGetLinksProcess(link)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.07 nyz add
class DatabaseGetAllLinkPose(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取所有捷径动作

        desc: |
            获取所有捷径动作。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: LinkPose
            desc: 捷径动作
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

            data["LinkPose"] = fao.DatabaseGetAllLinkPose()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.08 nyz add
class DatabaseGetAreaPose(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取获取区域动作

        desc: |
            获取区域动作

        input:
          - name: areaName
            desc: 区域名称 (对应Area表中的AreaName字段)
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: pose
            desc: 区域动作
            type: string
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

            data["pose"] = fao.DatabaseGetAreaPose(area_name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.06.04 nyz add
class DatabaseGetPoseByRealName(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取获取区域组动作

        desc: |
            获取区域组动作

        input:
          - name: realName
            desc: 区域组名称 (对应Area表中的RealName字段)
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: pose
            desc: 区域组动作
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            real_name = post_data.get("realName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["pose"] = fao.DatabaseGetPoseByRealName(real_name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseSaveInsideLink(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            批量建立组内捷径

        desc: |
            批量建立组内捷径

        input:
          - name: realName
            desc: 区域组名称 (对应Area表中的RealName字段)
            type: string
            required: true
            location: form
          - name: pose
            desc: 捷径的pose
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否建立成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            real_name = post_data.get("realName")
            pose = post_data.get("pose")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseSaveInsideLink(real_name, pose)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseSaveGroupLink(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            批量保存群组捷径

        desc: |
            批量保存群组捷径

        input:
          - name: fromRealName
            desc: from区域组名称 (对应Area表中的RealName字段)
            type: string
            required: true
            location: form
          - name: fromPose
            desc: from区域Pose
            type: string
            required: true
            location: form
          - name: toRealName
            desc: to区域组名称 (对应Area表中的RealName字段)
            type: string
            required: true
            location: form
          - name: toPose
            desc: to区域Pose
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否保存成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            from_real_name = post_data.get("fromRealName")
            from_pose = post_data.get("fromPose")
            to_real_name = post_data.get("toRealName")
            to_pose = post_data.get("toPose")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseSaveGroupLink(from_real_name, from_pose, to_real_name, to_pose)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseGroupLinksDelete(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            批量删除捷径

        desc: |
            批量删除捷径
            fromRealName,toRealName都为空：全捷径删除
            fromRealName,toRealName其中一个为空，一个不为空：删除指令RealName下区域的所有的捷径
            fromRealName,toRealName都不为空：删除两个区域组 每个区域之间的所有捷径

        input:
          - name: fromRealName
            desc: from的区域组名称 (对应Area表中的RealName字段)
            type: string
            required: true
            location: form
          - name: toRealName
            desc: to的区域组名称 (对应Area表中的RealName字段)
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否删除成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            from_real_name = post_data.get("fromRealName")
            to_real_name = post_data.get("toRealName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseGroupLinksDelete(from_real_name, to_real_name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.09 nyz add
class DatabaseSaveNewLink(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保存新的捷径

        desc: |
            保存新的捷径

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否保存成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            link_name = post_data.get("linkName")
            area_from = post_data.get("areaFrom")
            area_to = post_data.get("areaTo")
            pose_from = post_data.get("poseFrom")
            pose_to = post_data.get("poseTo")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseSaveNewLink(link_name, area_from, area_to, pose_from, pose_to)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.10 nyz add
class DatabaseDeleteLink(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            删除捷径

        desc: |
            删除捷径

        input:
          - name: linkNmae
            desc: 捷径名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否删除成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            link_name = post_data.get("linkName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseDeleteLink(link_name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.11 nyz add
class DatabaseUpdateLinkProcess(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            捷径流程更新

        desc: |
            捷径流程更新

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否更新成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            link = post_data.get("link")
            process_list = post_data.get("processList")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseUpdateLinkProcess(link, process_list)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseSaveGroupProcess(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            捷径流程批量更新

        desc: |
            捷径流程批量更新
            根据输入的捷径说对应的 from 和 to 的区域，查找各自的区域组，
            再查看各自的区域组的子区域之间是否存在捷径，
            若存在则更新为processList的捷径流程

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否更新成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            link = post_data.get("link")
            process_list = post_data.get("processList")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseSaveGroupProcess(link, process_list)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.22 nyz add
class DatabaseGetWaypoints(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取路点信息

        desc: |
            获取路点信息。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: waypoint
            desc: |
                路点信息
                e.g. {"joint": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "pose": [x, y, z, [rx, ry, rz]], "location": 0.0}
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area_name = post_data.get("areaName")
            pose = post_data.get("Pose")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["waypoint"] = fao.DatabaseGetWaypoints(area_name, pose)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.23 nyz add
class DatabaseGetCacheAreaPose(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前所在区域和动作

        desc: |
            获取当前所在区域和动作。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: areaName
            desc: 所在区域名称
            type: string
          - name: Pose
            desc: 所在区域Pose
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

            data["AreaPose"] = fao.DatabaseGetCacheAreaPose()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2024.06.28 update by NYZ start
class GetCurrentEndPosView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前末端坐标

        desc: |
            获取当前末端坐标。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: pos
            desc: 末端坐标 [x, y, z]
            type: array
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

            data["pos"] = fao.GetCurrentEndPos()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2024.06.28 update by NYZ end

# 2025.08.12 update by NYZ start
class VisualGuidanceTaskView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前末端坐标

        desc: |
            获取当前末端坐标。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: pos
            desc: 末端坐标 [x, y, z]
            type: array
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            area = post_data.get("area")
            task = post_data.get("task")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["ret"] = fao.VisualGuidanceTask(area, task)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2025.08.12 update by NYZ


# 2023.02.23 nyz add
class DatabaseGetCurrentWaypoint(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前路点信息

        desc: |
            获取当前路点信息。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: waypoint
            desc: |
                路点信息
                e.g. {"joint": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "pose": [x, y, z, [rx, ry, rz]], "location": 0.0}
            type: object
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

            data["waypoint"] = fao.DatabaseGetCurrentWaypoint()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.25 nyz add
class DatabaseStackContinuation(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置暂存架连番

        desc: |
            设置暂存架连番。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否设置成功
            type: string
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

            data["success"] = fao.DatabaseStackContinuation()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.25 nyz add
class DatabaseGetRealNameList(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取RealName列表

        desc: |
            获取RealName列表。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: zooms
            desc: RealName列表
            type: array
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

            data["zooms"] = fao.DatabaseGetRealNameList()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.27 nyz add
class DatabaseGetLogData(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取日志数据

        desc: |
            获取日志数据。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: logs
            desc: 日志数据
            type: array
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            start_date = post_data.get("startDate")
            end_date = post_data.get("endDate")
            level = post_data.get("level")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["logs"] = fao.DatabaseGetLogData(start_date, end_date, level)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.01 nyz add
class DatabaseUpdateProcess(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保存修改流程

        desc: |
            保存修改流程。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否保存成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area_name = post_data.get("areaName")
            process_type = post_data.get("processType")
            process_list = post_data.get("processList")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseUpdateProcess(area_name, process_type, process_list)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.02 nyz.add
class DatabaseSaveWaypoint(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保存点位

        desc: |
            保存点位。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: success
            desc: 是否保存成功
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area_name = post_data.get("areaName")
            pose = post_data.get("Pose")
            waypoint = post_data.get("waypoint")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["success"] = fao.DatabaseSaveWaypoint(area_name, pose, waypoint)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.03.06 nyz add
class DatabaseFindLinksData(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            检索捷径数据

        desc: |
            检索捷径数据。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: logs
            desc: 捷径数据
            type: array
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            area_name1 = post_data.get("areaName1")
            area_name2 = post_data.get("areaName2")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            data["links"] = fao.DatabaseFindLinksData(area_name1, area_name2)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.04.07 nyz add
class DatabaseCheckProcess(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            流程相关数据检查

        desc: |
            流程相关数据检查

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

        ret:
          - name: check
            desc: 检查结果
            type: array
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

            data["check"] = fao.DatabaseCheckProcess(area)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseGetConsumableData(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取耗材信息

        desc: |
            获取耗材信息

        input:
          - name: token
            desc: token
            type: string
            required: true
            location: form

        ret:
          - name: data
            desc: 耗材信息
            type: array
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

            data["data"] = fao.DatabaseGetConsumableData()
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseSaveConsumableData(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保存耗材信息

        desc: |
            保存耗材信息。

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

        ret:
          - name: result
            desc: 保存结果
            type: string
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

            data["result"] = fao.DatabaseSaveConsumableData(cid, consumable_type, name, wells, offset_inside_z,
                                                            offset_uncover_z, offset_lid_bottom, offset_bottom,
                                                            offset_covered, cover_squeexe, squeeze, unsqueeze)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseUpdateConsumableData(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            更新耗材信息

        desc: |
            更新耗材信息。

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

        ret:
          - name: result
            desc: 更新结果
            type: string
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

            data["result"] = fao.DatabaseUpdateConsumableData(cid, consumable_type, name, wells, offset_inside_z,
                                                              offset_uncover_z, offset_lid_bottom, offset_bottom,
                                                              offset_covered, cover_squeexe, squeeze, unsqueeze)

            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DatabaseDeleteConsumableData(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            删除耗材信息

        desc: |
            删除耗材信息。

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

        ret:
          - name: result
            desc: 删除结果
            type: string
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

            data["result"] = fao.DatabaseDeleteConsumableData(cid)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)

class DatabaseGetRobotConfig(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取机器人系统配置信息。

        desc: |
            获取机器人系统配置信息。

        input:
          - name: token
            desc: token
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 机器人系统配置信息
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

            data["result"] = fao.DatabaseGetRobotConfig()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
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

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            外围设备控制

        desc: |
            外围设备控制。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 外围设备动作返回值
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            peripheral = post_data.get("peripheral")
            action_type = post_data.get("actionType")
            value = post_data.get("value")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            result = fao.PeripheralAction(peripheral, action_type, value)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.04.26 nyz add
class VehicleMoveView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            下装移动工具控制

        desc: |
            下装移动工具控制。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 下装移动工具动作返回值
            type: string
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

            result = fao.VehicleSetPosition(position, velocity, velocity * 1.5)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleHomeView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            下装移动工具回零

        desc: |
            下装移动工具回零。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 下装移动工具归零返回值
            type: string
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

            result = fao.VehicleHome()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleStopView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            下装移动工具运动停止

        desc: |
            下装移动工具运动停止。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 下装移动工具运动停止结果
            type: string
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

            result = fao.VehicleStop()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleResetView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            下装移动工具重置错误

        desc: |
            下装移动工具重置错误

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 下装移动工具运动重置错误结果
            type: string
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

            result = fao.VehicleReset()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2023.04.26 nyz add end


# 2023.11.21 nyz add
class CalibrateLocationView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            视觉校准当前位置点

        desc: |
            视觉校准当前位置点。

        input:
          - name: area
            desc: 需要校准的位置区域
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.ScriptCalibrateLocation(area)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetCameraJpgView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前定位相机的图片

        desc: |
            获取当前定位相机的图片。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: jpg
            desc: 照片名称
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

            fao.GetCameraJPG()
            data['jpg'] = "temp_file/camera.jpg"
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetCameraOffsetView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取相机定位偏差

        desc: |
            获取相机定位偏差。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: offset
            desc: 定位偏差数据
            type: array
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

            data['offset'] = fao.GetCameraOffset()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.11.21 nyz add end


# 2023.12.21 nyz add
class VehicleControlMotionView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            下装移动工具手动控制移动

        desc: |
            下装移动工具手动控制移动。

        input:
          - name: token
            desc: 接口令牌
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

        ret:
          - name: result
            desc: 下装移动工具手动控制移动结果
            type: string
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

            result = fao.VehicleControlMotion(vx, vy, vw)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleControlKeepView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保持下装移动工具运动

        desc: |
            保持下装移动工具运动

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 保持下装移动工具运动结果
            type: string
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

            result = fao.VehicleControlKeep()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleControlStopView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            下装移动工具运动停止

        desc: |
            下装移动工具运动停止。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 下装移动工具运动停止结果
            type: string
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

            result = fao.VehicleControlStop()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleGetMapListView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取下装移动工具地图列表信息

        desc: |
            获取下装移动工具地图列表信息。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: maps
            desc: 地图列表信息
            type: array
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

            data['maps'] = fao.VehicleGetMapList()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleGetLoadMapView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取下装移动工具地图信息

        desc: |
            获取下装移动工具地图信息。

        input:
          - name: mapName
            desc: 地图名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: maps
            desc: 地图信息
            type: array
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            map_name = post_data.get("mapName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isAccessible(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            # update by nyz 2024.2.2 downloadmap
            # data['maps'] = fao.getAgvMap(map)
            # response.Success(data=data)
            fao.VehicleGetLoadMap(map_name)
            data['maps'] = "temp_file/map.txt"
            response.Success(data=data)
            # update by nyz 2024.2.2 downloadmap end
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class VehicleGotoLocationView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            下装移动工具运动到对应站点

        desc: |
            下装移动工具运动到对应站点。

        input:
          - name: location
            desc: location
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 下装移动工具运动结果
            type: string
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

            fao.VehicleSetPosition(location)
            data['result'] = True
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2023.12.21 nyz add end


# 2023.07.06 nyz add
class UncoverView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            开盖

        desc: |
            开盖。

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
          - name: vel
            desc: 流程运行速度，速度百分比（1-100）
            type: string
            required: false
            location: form
          - name: acc
            desc: 流程运行加速度，加速度百分比（1-100）
            type: string
            required: false
            location: form
          - name: wait
            desc: wait
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 开盖结果
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            uncover_area = post_data.get("uncoverArea")
            store_lid_area = post_data.get("storeLidArea")
            consumable = post_data.get("consumableID")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            wait = post_data.get("wait")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            if consumable is None:
                consumable = None
            if vel is None:
                vel = None
            if acc is None:
                acc = None
            result = fao.Uncover(uncover_area, store_lid_area,
                                 vel=vel, acc=acc, consumable=consumable, wait=wait)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CoverView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            关盖

        desc: |
            关盖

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
          - name: vel
            desc: 流程运行速度，速度百分比（1-100）
            type: string
            required: false
            location: form
          - name: acc
            desc: 流程运行加速度，加速度百分比（1-100）
            type: string
            required: false
            location: form
          - name: wait
            desc: wait
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 关盖结果
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            store_lid_area = post_data.get("storeLidArea")
            cover_area = post_data.get("coverArea")
            consumable = post_data.get("consumableID")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            wait = post_data.get("wait")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            if consumable is None:
                consumable = None
            if vel is None:
                vel = None
            if acc is None:
                acc = None

            result = fao.Cover(store_lid_area, cover_area,
                               vel=vel, acc=acc, consumable=consumable, wait=wait)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2023.07.06 nyz add end


# 2024.03.26 nyz update
# FIXME 该接口功能不规范，由ReadyTo替代
class GoToBase(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            预先去下一个目标区等待

        desc: |
            预先去下一个目标区等待

        input:
          - name: area
            desc: 目标区域名
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 运动结果
            type: string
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

            result = fao.GoToBase(area)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2024.03.26 nyz update end


# 2024.06.28 update by NYZ start
class PickBacteriaView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            挑菌

        desc: |
            挑菌

        input:
          - name: target
            desc: 目标区域名
            type: string
            required: true
            location: form
          - name: point_list
            desc: 挑菌点list
            type: string
            required: true
            location: form
          - name: vel
            desc: 流程运行速度，速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: acc
            desc: 流程运行加速度，加速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 挑菌运行结果
            type: string
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            target = post_data.get("target")
            vel = post_data.get("vel")
            acc = post_data.get("acc")
            point_list = post_data.get("point_list")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            if vel is None:
                vel = None
            if acc is None:
                acc = None
            if vel is not None and acc is not None and (vel < 0 or acc < 0):
                vel = None
                acc = None
            result = fao.PickBacteria(target, point_list, vel, acc)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2024.06.28 update by NYZ end


# 2024.06.19 军科院离心机 jaka专用 画8字接口（研磨糊状试剂） NYZ
# class CommandCircular8(APIView):
#     schema = CustomSchema()
#
#     @schema_decorator
#     def post(self, request):
#         """
#         ---
#         summary: |
#             特殊区域 画8字
#
#         desc: |
#             特殊区域 画8字
#
#         input:
#           - name: area_name
#             desc: 目标区域名
#             type: string
#             required: true
#             location: form
#           - name: vel
#             desc: 速度
#             type: string
#             required: true
#             location: form
#           - name: acc
#             desc: 加速度
#             type: string
#             required: true
#             location: form
#           - name: cnt
#             desc: 重复次数
#             type: string
#             required: true
#             location: form
#           - name: token
#             desc: 接口令牌
#             type: string
#             required: true
#             location: form
#
#         ret:
#           - name: result
#             desc: 挑菌运行结果
#             type: string
#         """
#         response = XimagingRes()
#         data = {}
#         try:
#             post_data = request.data
#             area_name = post_data.get("area_name")
#             vel = post_data.get("vel")
#             acc = post_data.get("acc")
#             cnt = post_data.get("cnt")
#             token = post_data.get("token")
#             access_token = AccessToken()
#             if not access_token.isController(token):
#                 response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
#                 return Response(response.dict)
#
#             result = fao.move_circular_8(area_name, vel, acc, cnt=cnt)
#             data['result'] = result
#             response.Success(data=data)
#         except BaseError as err:
#             logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
#             response.Failure(err.message_code, err.message_text, data)
#         except Exception as err:
#             logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
#             response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
#         return Response(response.dict)


# 2024.04.15 nyz add
class SaveProgramXmlTxt(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保存blockly程序

        desc: |
            保存blockly程序

        input:
          - name: programName
            desc: 程序名称
            type: string
            required: true
            location: form
          - name: xmlTxt
            desc: dom内容 xml文本格式字符串
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 保存结果
            type: string
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            programName = post_data.get("programName")
            xmlTxt = post_data.get("xmlTxt")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            result = fao.BlocklySaveProgramXMLTXT(programName, xmlTxt)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetAllProgramName(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取所有blockly程序的名称

        desc: |
            获取所有blockly程序的名称

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 所有blockly程序名称
            type: array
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

            result = fao.BlocklyGetAllProgramName()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ShowProgramByName(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            根据名称显示blockly程序的内容

        desc: |
            根据名称显示blockly程序的内容

        input:
          - name: programName
            desc: 程序名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 程序内容
            type: string
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            programName = post_data.get("programName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            result = fao.BlocklyShowProgramByName(programName)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class DeleteProgramByName(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            根据名称删除blockly程序

        desc: |
            根据名称删除blockly程序

        input:
          - name: programName
            desc: 程序名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 删除结果
            type: string
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            programName = post_data.get("programName")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            result = fao.BlocklyDeleteProgram(programName)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetExecuteState(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前运行的blockly脚本的状态

        desc: |
            获取当前运行的blockly脚本的状态

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 运行状态
            type: string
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

            result = fao.get_execute_state()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class PauseScript(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            暂停当前运行的blockly脚本

        desc: |
            暂停当前运行的blockly脚本

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 运行状态
            type: string
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            token = post_data.get("token")
            pause = int(post_data.get("pause"))
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            if pause == 1:
                pause = True
            else:
                pause = False
            result = fao.pause_script(pause)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2024.04.15 nyz update end


# 2024.07.12 show system info add by NYZ start
class GetRobotInfo(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取机器人信息

        desc: |
            获取机器人信息。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 机器人信息
            type: object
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

            result = fao.get_robot_info()
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetNetWorkInfo(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取network信息

        desc: |
            获取network信息。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: client
            desc: 客户端信息
            type: object
          - name: config
            desc: Biosen（驱动） v2.0配置信息
            type: object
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
            data = {"client": biosen_server.clients, "config": biosen_server.biosen_config()}
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2024.07.12 show system info add by NYZ end


# 2024.09.06 nyz add
class RestartView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            重启服务

        desc: |
            重启服务。

        ret:
          - name: restart
            desc: 重启结果
            type: object
        ...
        """
        response = XimagingRes()
        try:
            upgrade.restart()
            data = {"restart": "ok"}
            response.Success(data=data)
        except Exception as err:
            data = {"restart": "error"}
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ClrUpgradeView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            清空版本更新文件夹

        desc: |
            清空版本更新文件夹。

        ret:
          - name: clrUpgrade
            desc: 清空结果
            type: object
        ...
        """
        response = XimagingRes()
        try:
            # # 清空指定文件夹下的内容
            # for filename in os.listdir(UPGRADE_PATH):
            #     delete_path = os.path.join(UPGRADE_PATH, filename)
            #     if os.path.isfile(delete_path) or os.path.islink(delete_path):
            #         os.unlink(delete_path)
            #     else:
            #         os.rmdir(delete_path)
            subprocess.run(['sudo', 'rm', '-r', UPGRADE_PATH])
            data = {"clrUpgrade": "ok"}
            response.Success(data=data)
        except Exception as err:
            data = {"clrUpgrade": "error"}
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class GetBackupFilesView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            查看当前备份的版本文件

        desc: |
            查看当前备份的版本文件

        ret:
          - name: clrUpgrade
            desc: 当前备份的全部版本文件
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            data['result'] = os.listdir(BACKUP_PATH)
            response.Success(data=data)
        except Exception as err:
            print("GetBackupFilesView error: %s" % repr(err))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class RollbackSystemView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            版本还原

        desc: |
            版本还原。

        ret:
          - name: name
            desc: 已备份的版本文件名称
            type: object
        ...
        """

        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            name = post_data.get("name")
            subprocess.run(['sudo', 'rm', '-r', UPGRADE_PATH])
            if not os.path.exists(UPGRADE_PATH):
                os.makedirs(UPGRADE_PATH)
            subprocess.run(['sudo', 'mv', BACKUP_PATH + "/" + name, UPGRADE_PATH + "/" + name])
        except Exception as err:
            print("RollbackSystemView error: %s" % repr(err))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class UploadSourceZipFileView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            上传更新文件

        desc: |
            上传更新文件。

        ret:
          - name: chunkNumber
            desc: 分包索引
            type: object
          - name: upload
            desc: 上传状态
            type: object
        ...
        """
        response = XimagingRes()
        try:
            print("UploadSourceZipFileView")
            chunk_index = request.POST.get("chunkNumber")
            upload_file = request.FILES["chunk"]  # 二进制数据
            file_path = os.path.join(UPGRADE_PATH, "XimagingUpdate_" + str(chunk_index))
            print("file_path : {0}".format(file_path))
            if not os.path.exists(UPGRADE_PATH):
                os.makedirs(UPGRADE_PATH)

            # 保存上传的文件
            with open(file_path, 'wb+') as destination:
                for chunk in upload_file.chunks():
                    destination.write(chunk)
                destination.close()

            data = {"chunkNumber": chunk_index, "upload": "ok"}
            response.Success(data=data)
        except Exception as err:
            print("UploadSourceZipFileView error: %s" % repr(err))
            data = {"chunkNumber": chunk_index, "upload": "error"}
            response.Success(data=data)
        return Response(response.dict)


class MergeSourceZipFileView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            合并上传的更新文件

        desc: |
            合并上传的更新文件。

        ret:
          - name: total_chunk
            desc: 分包数量
            type: object
          - name: merge
            desc: 合并状态
            type: object
        ...
        """
        response = XimagingRes()
        try:
            post_data = request.data
            total_chunks = post_data.get("totalChunks")
            total_chunk = int(total_chunks)
            print("MergeSourceFiles total_chunk:{0}".format(total_chunk))
            zip_file_path = os.path.join(UPGRADE_PATH, "XimagingUpdate.ximaging")
            with open(zip_file_path, 'wb+') as destination:
                for index in range(0, total_chunk):
                    file_path = os.path.join(UPGRADE_PATH, "XimagingUpdate_" + str(index))
                    print("MergeSourceFiles file_path: {0}".format(file_path))
                    with open(file_path, 'rb') as source:
                        shutil.copyfileobj(source, destination)
                        source.close()

            data = {"total_chunk": total_chunk, "merge": "ok"}
            response.Success(data=data)
        except Exception as err:
            print("MergeSourceFiles error: %s" % repr(err))
            data = {"total_chunk": total_chunk, "merge": "error"}
            response.Success(data=data)
        return Response(response.dict)
# 2024.09.06 nyz end


# 2023.03.14 nyz add
class GripControlView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            夹爪控制

        desc: |
            夹爪控制。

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
          - name: check_flag
            desc: 是否检测夹爪执行结果状态 1检测(默认)  0不检测
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 抓手控制结果
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            action_type = post_data.get("actionType")
            value = post_data.get("value")
            check_flag = post_data.get("check_flag")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            if check_flag is None:
                check_flag = 1

            result = fao.GripAction(action_type, value, check_flag=check_flag)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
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

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            执行转运指令

        desc: |
            执行转运指令-Transfer。

        input:
          - name: source
            desc: 转运的起始区域（抓取）
            type: string
            required: true
            location: form
          - name: target
            desc: 转运的目标区域（放置）
            type: string
            required: true
            location: form
          - name: consumable
            desc: 耗材类型ID
            type: string
            required: false
            location: form
          - name: vel
            desc: 流程运行速度，速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: acc
            desc: 流程运行加速度，加速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: wait
            desc: 是否在捷径点等待
            type: integer
            required: false
            location: form
          - name: covered
            desc: 耗材是否带盖，影响耗材抓取位置
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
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
            if consumable is None:
                consumable = None
            if vel is None:
                vel = None
            if acc is None:
                acc = None
            if wait is None:
                wait = 0
            if covered is None:
                covered = 0
            if vel is not None and acc is not None and (vel < 0 or acc < 0):
                vel = None
                acc = None
            fao.Transfer(source, target, vel, acc, consumable, wait, covered)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandPick(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            执行抓取指令

        desc: |
            执行抓取指令-Pick。

        input:
          - name: target
            desc: 需要抓取的目标位置
            type: string
            required: true
            location: form
          - name: consumable
            desc: 耗材类型ID
            type: string
            required: false
            location: form
          - name: vel
            desc: 流程运行速度，速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: acc
            desc: 流程运行加速度，加速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: wait
            desc: 是否在捷径点等待
            type: integer
            required: false
            location: form
          - name: covered
            desc: 耗材是否带盖，影响耗材抓取位置
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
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
            if consumable is None:
                consumable = None
            if vel is None:
                vel = None
            if acc is None:
                acc = None
            if wait is None:
                wait = 0
            if covered is None:
                covered = 0
            if vel is not None and acc is not None and (vel < 0 or acc < 0):
                vel = None
                acc = None
            fao.Pick(target, vel, acc, consumable, wait, covered)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandPlace(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            执行放置指令

        desc: |
            执行放置指令-Place。

        input:
          - name: target
            desc: 需要放置的目标位置
            type: string
            required: true
            location: form
          - name: consumable
            desc: 耗材类型ID
            type: string
            required: false
            location: form
          - name: vel
            desc: 流程运行速度，速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: acc
            desc: 流程运行加速度，加速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: wait
            desc: 是否在捷径点等待
            type: integer
            required: false
            location: form
          - name: covered
            desc: 耗材是否带盖，影响耗材抓取位置
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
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
            if consumable is None:
                consumable = None
            if vel is None:
                vel = None
            if acc is None:
                acc = None
            if wait is None:
                wait = 0
            if covered is None:
                covered = 0
            if vel is not None and acc is not None and (vel < 0 or acc < 0):
                vel = None
                acc = None
            fao.Place(target, vel, acc, consumable, wait, covered)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandPerform(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            执行操作指令

        desc: |
            执行操作指令-Perform。

        input:
          - name: target
            desc: 需要操作的目标位置
            type: string
            required: true
            location: form
          - name: consumable
            desc: 耗材类型ID
            type: string
            required: false
            location: form
          - name: vel
            desc: 流程运行速度，速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: acc
            desc: 流程运行加速度，加速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: wait
            desc: 是否在捷径点等待
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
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
            if consumable is None:
                consumable = None
            if vel is None:
                vel = None
            if acc is None:
                acc = None
            if wait is None:
                wait = 0
            if vel is not None and acc is not None and (vel < 0 or acc < 0):
                vel = None
                acc = None
            fao.Perform(target, vel, acc, consumable, wait)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandReadyTo(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            执行回安全位指令

        desc: |
            执行回安全位指令-ReturnToSafe。

        input:
          - name: target
            desc: 回到指定目标区域的安全位
            type: string
            required: true
            location: form
          - name: vel
            desc: 流程运行速度，速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: acc
            desc: 流程运行加速度，加速度百分比（1-100）
            type: integer
            required: false
            location: form
          - name: consumable
            desc: 耗材类型ID
            type: string
            required: false
            location: form
          - name: token
            desc: 接口令牌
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
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            if consumable is None:
                consumable = None
            if vel is None:
                vel = None
            if acc is None:
                acc = None
            if vel is not None and acc is not None and (vel < 0 or acc < 0):
                vel = None
                acc = None
            fao.ReadyTo(target, vel, acc, consumable)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandTeachArray(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            暂存架阵列计算

        desc: |
            暂存架阵列计算-TeachArray。

        input:
          - name: area
            desc: 需要计算的暂存架区域真实名称（RealName）
            type: string
            required: true
            location: form
          - name: calcType
            desc: 计算类型
            type: string
            required: true
            location: form
          - name: poses
            desc: 需要计算的动作组
            type: array
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.TeachArray(area, calc_type, poses)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandEmergencyStop(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            紧急停止

        desc: |
            紧急停止。

        input:
          - name: token
            desc: 接口令牌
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

            fao.EmergencyStop()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class CommandSwitchEOAT(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            换末端工具

        desc: |
            换末端工具。

        input:
          - name: eoat
            desc: 末端工具名称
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
            eoat = post_data.get("eoat")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            fao.SwitchEOAT(eoat)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# endregion


########################################################################################################################
#                                                  Script                                                              #
########################################################################################################################
# region 脚本
class ScriptExecScriptView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            执行脚本

        desc: |
            执行脚本。

        input:
          - name: contents
            desc: 脚本内容
            type: string
            required: true
            location: form
          - name: arguments
            desc: 脚本参数，执行脚本内容时传入的动态参数
            type: string
            required: false
            location: form
          - name: token
            desc: 接口令牌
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

            data = fao.ExecScript(contents, arguments)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptExecScriptByNameView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            根据名称执行脚本

        desc: |
            根据名称执行脚本。

        input:
          - name: name
            desc: 脚本名
            type: string
            required: true
            location: form
          - name: arguments
            desc: 脚本参数，执行脚本内容时传入的动态参数
            type: string
            required: false
            location: form
          - name: token
            desc: 接口令牌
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

            data = fao.ExecScriptByName(name, arguments)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptStopScriptView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            停止脚本执行

        desc: |
            停止脚本执行。

        input:
          - name: token
            desc: 接口令牌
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

            fao.StopScript()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptSaveScriptView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            保存脚本

        desc: |
            保存脚本。

        input:
          - name: name
            desc: 需要保存的脚本名
            type: string
            required: true
            location: form
          - name: contents
            desc: 需要保存的脚本内容
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.SaveScript(name, contents)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptDeleteScriptView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            删除脚本

        desc: |
            删除脚本。

        input:
          - name: name
            desc: 需要删除的脚本名
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.DeleteScript(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetScriptView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取脚本内容

        desc: |
            获取脚本内容。

        input:
          - name: name
            desc: 脚本名
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: contents
            desc: 脚本内容
            type: string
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

            contents = fao.GetScript(name)
            data["contents"] = contents
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetScriptListView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取脚本名称列表

        desc: |
            获取脚本名称列表。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: list
            desc: 脚本名称列表
            type: array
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

            script_list = fao.GetScriptList()
            data["list"] = script_list
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetScriptStatusView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取脚本运行状态

        desc: |
            获取脚本运行状态。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: status
            desc: 获取到的当前脚本执行状态，状态信息包含正在运行标志及运行错误信息
            type: integer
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

            status = fao.GetScriptStatus()
            data["status"] = status
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# endregion


# region 脚本API
# 2023.02.25 sjhunag modify
class ScriptGripActionView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            抓手控制

        desc: |
            Script API - GripAction - 抓手控制。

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
            desc: 是否安全等待返回(是否安全阻塞运动) 0安全(默认)  1不安全
            type: integer
            required: false
            location: form
          - name: check_flag
            desc: 是否检测夹爪执行结果状态 1检测(默认)  0不检测
            type: integer
            required: false
            location: form
          - name: token
            desc: 接口令牌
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
            check_flag = post_data.get("check_flag")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)
            if grasp is None:
                grasp = 0
            if access is None:
                access = False
            fao.ScriptGripAction(action_type, value, grasp=grasp, access=access, check_flag=check_flag)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.25 sjhunag add
class ScriptPeripheralActionView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            外围设备控制

        desc: |
            Script API - PeripheralAction - 外围设备控制。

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
            desc: 参数值
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 动作执行完后获取到的数据
            type: string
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

            result = fao.ScriptPeripheralAction(peripheral, action_type, value)
            data['result'] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetCurLocationView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前下装移动工具位置点

        desc: |
            Script API - GetCurLocation - 获取当前下装移动工具位置点。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: location
            desc: 当前位置点
            type: string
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

            cur_location = fao.ScriptGetCurLocation()
            data["location"] = cur_location
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetCurLockView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前下装移动工具控制权

        desc: |
            Script API - GetCurLock - 获取当前下装移动工具控制权。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: lock
            desc: 当前下装移动工具控制权
            type: string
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

            cur_lock = fao.ScriptGetCurLock()
            data["lock"] = cur_lock
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetBatteryView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前下装移动工具电池信息

        desc: |
            Script API - GetBattery - 获取当前下装移动工具电池信息。

        ret:
          - name: battery
            desc: 当前下装移动工具电池信息
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            battery = fao.ScriptGetBattery()
            data["battery"] = battery
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptMoveToView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            控制下装移动工具运动

        desc: |
            Script API - move_to - 控制下装移动工具运动。

        input:
          - name: location
            desc: 下装移动工具位置点
            type: string
            required: true
            location: form
          - name: vel
            desc: 运动速度，速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: acc
            desc: 运动加速度，加速度百分比（1-100）
            type: number
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.ScriptMoveTo(location, vel, acc)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptCalibrateLocationView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            视觉校准当前位置点

        desc: |
            Script API - CalibrateLocation - 视觉校准当前位置点。

        input:
          - name: area
            desc: 需要校准的位置区域
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.ScriptCalibrateLocation(area)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetLocationOffsetView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取视觉定位偏差

        desc: |
            Script API - GetLocationOffset - 获取视觉定位偏差。

        input:
          - name: area
            desc: 需要获取的位置区域
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: offset
            desc: 定位偏差 [x, y, rz, depth]
            type: array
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

            offset = fao.ScriptGetLocationOffset(area)
            data["offset"] = offset
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptSetCurLocationOffsetView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置当前定位偏差

        desc: |
            Script API - SetCurLocationOffset - 设置当前定位偏差。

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
            desc: 接口令牌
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

            fao.ScriptSetCurLocationOffset(location, name, location_offset)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetCurLocationOffsetView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前下装移动工具定位点定位偏差

        desc: |
            Script API - GetCurLocationOffset - 获取当前下装移动工具定位点定位偏差。

        input:
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: offset
            desc: 当前下装移动工具定位点定位偏差
            type: string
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

            offset = fao.ScriptGetCurLocationOffset()
            data["offset"] = offset
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptClearCurLocationOffsetView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            清除定位点定位偏差

        desc: |
            Script API - ClearCurLocationOffset - 清除定位点定位偏差。

        input:
          - name: token
            desc: 接口令牌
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

            fao.ScriptClearCurLocationOffset()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptAlignLocationView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            标签对齐

        desc: |
            Script API - AlignLocation - 标签对齐。

        input:
          - name: area
            desc: 需要对齐的目标校准点名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.ScriptAlignLocation(area)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptCalcPoseBaseLocationView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            计算位置偏移

        desc: |
            Script API - CalcPoseBaseLocation - 计算位置偏移。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: pos
            desc: 计算后的目标位姿
            type: array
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

            pos = fao.ScriptCalcPoseBaseLocation(current_pos, base_pos, target_pos)
            data["pos"] = pos
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptTeachView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            示教机械臂位姿

        desc: |
            Script API - Teach - 示教机械臂位姿。

        input:
          - name: pose
            desc: 示教动作名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.ScriptTeach(pose)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetPoseView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取机械臂位姿

        desc: |
            Script API - GetPose - 获取机械臂位姿。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: waypoint
            desc: 机械臂位姿
            type: object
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

            waypoint = fao.ScriptGetPose(area, pose)
            data["waypoint"] = waypoint
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


# 2023.02.14 sjhunag add
class ScriptGetCurrentPoseView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前机械臂位姿

        desc: |
            Script API - GetCurrentPose - 获取当前机械臂位姿。

        input:
          - name: model
            desc: 位姿格式 (目前支持旋转矩阵ROTATION_MATRIX、四元数QUATERNION、欧拉角EULER)
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: waypoint
            desc: 当前机械臂位姿
            type: object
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

            waypoint = fao.ScriptGetCurrentPose(model)
            data["waypoint"] = waypoint
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptMoveView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            控制机械臂运动

        desc: |
            Script API - Move - 控制机械臂运动。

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
            desc: 接口令牌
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

            fao.ScriptMove(waypoint, motion, vel, acc)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptForwardView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            正解

        desc: |
            Script API - Forward - 正解。

        input:
          - name: waypoint
            desc: 需要正解的机械臂位姿
            type: object
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: waypoint
            desc: 机械臂正解后的位姿
            type: object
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

            waypoint_forward = fao.ScriptForward(waypoint)
            data["waypoint"] = waypoint_forward
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptInverseView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            逆解

        desc: |
            Script API - Inverse - 逆解。

        input:
          - name: waypoint
            desc: 需要逆解的机械臂位姿
            type: object
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: waypoint
            desc: 机械臂逆解后的位姿
            type: object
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

            waypoint_inverse = fao.ScriptInverse(waypoint)
            data["waypoint"] = waypoint_inverse
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptResetRobotView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            重置机械臂错误

        desc: |
            Script API - Reset Robot - 重置机械臂错误。

        input:
          - name: recover
            desc: 是否自动回当前区域安全位，1-自动回位，0-不自动回位。非特殊情况设置为 0-不自动回安全位
            type: integer
            required: true
            location: form
          - name: clear
            desc: 是否清除当前信息记录，1-清除，0-不清除。非特殊情况设置为 1-清除
            type: integer
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.ScriptResetRobot(recover, clear)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class ScriptGetConsumableView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取耗材数据

        desc: |
            Script API - GetConsumable - 获取耗材数据。

        input:
          - name: consumable
            desc: 耗材标号
            type: integer
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: consumable_data
            desc: 耗材数据
            type: array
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

            consumable_data = fao.ScriptGetConsumable(consumable)
            data["consumable_data"] = consumable_data
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# endregion


########################################################################################################################
#                                                App Manager                                                           #
########################################################################################################################
# 2023.10.16 sjhuang add
class AppStartView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            启动对应名称的App

        desc: |
            启动对应名称的App。

        input:
          - name: name
            desc: App名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.AppStart(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppRestartView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            重新启动对应名称的App

        desc: |
            重新启动对应名称的App。

        input:
          - name: name
            desc: App名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.AppRestart(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppStopView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            停止对应名称的App

        desc: |
            停止对应名称的App。

        input:
          - name: name
            desc: App名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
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

            fao.AppStop(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppStateView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取App运行状态

        desc: |
            获取App运行状态。

        input:
          - name: name
            desc: App名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: state
            desc: App运行状态
            type: string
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

            data['state'] = fao.AppState(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppErrorView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取App的错误

        desc: |
            获取App的错误。

        input:
          - name: name
            desc: App名称
            type: string
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: error
            desc: App错误信息
            type: string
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

            data['error'] = fao.AppError(name)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppAppsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前的App名称列表

        desc: |
            获取当前的App名称列表

        ret:
          - name: list
            desc: App名称列表
            type: array
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            data['list'] = fao.AppGetList()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AppEmitSignalView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            执行App对应的方法

        desc: |
            执行App对应的方法。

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
            desc: 接口令牌
            type: string
            required: true
            location: form

        ret:
          - name: result
            desc: 执行结果
            type: string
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
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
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

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取相关枚举值

        desc: |
            获取相关枚举值。

        input:
          - name: key
            desc: 枚举关键字（可缺省，获取所有枚举）
            type: string
            required: false
            location: form

        ret:
          - name: enum
            desc: 枚举值
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            key = post_data.get("key")

            enum_dict = fao.GetEnum(key)
            data["enum"] = enum_dict
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AccessResetRobotView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            重置机器人事件

        desc: |
            重置机器人事件。

        input:
          - name: recover
            desc: 是否自动回当前区域安全位，1-自动回位，0-不自动回位。非特殊情况设置为 0-不自动回安全位
            type: integer
            required: true
            location: form
          - name: clear
            desc: 是否清除当前信息记录，1-清除，0-不清除。非特殊情况设置为 1-清除
            type: integer
            required: true
            location: form
          - name: token
            desc: 接口令牌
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
            if recover is None:
                recover = 0
            if clear is None:
                clear = 1
            fao.ResetRobot(recover, clear)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class AccessClearJakaZu3View(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            清除jaka机器人异常信息 !!! just for 挑菌项目的那台jakazu3 !!!

        desc: |
            清除jaka机器人异常信息 !!! just for 挑菌项目的那台jakazu3 !!!

        input:
          - name: token
            desc: 接口令牌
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
            fao.ClearJakaZu3()
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# endregion


########################################################################################################################
#                                                 Network                                                              #
########################################################################################################################
# 2023.03.08 sjhunag add
class NetworkIfconfigView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            Ifconfig指令

        desc: |
            Ifconfig指令。

        ret:
          - name: ifconfig
            desc: 执行返回的消息
            type: string
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            result = Network.ifconfig()
            data["ifconfig"] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class NetworkPingView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            Ping指令

        desc: |
            Ping指令。

        input:
          - name: ip
            desc: 目标ip
            type: string
            required: true
            location: form

        ret:
          - name: ping
            desc: 执行返回的消息
            type: string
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
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2023.03.08 sjhunag add end


# 2023.07.10 sjhunag add
class NetworkNetcardsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取网卡信息

        desc: |
            获取网卡信息。

        ret:
          - name: netcards
            desc: 包含网卡信息的json内容
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            result = Network.netcards()
            data["netcards"] = result
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class NetworkSetNetcardToDHCPView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置网卡为默认DHCP模式

        desc: |
            设置网卡为默认DHCP模式。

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
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


class NetworkSetNetcardView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置网卡信息（地址，网关）

        desc: |
            设置网卡信息（地址，网关）。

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
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# 2023.07.10 sjhunag add end


# 2023.07.11 sjhunag add
class NetworkClientsView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            获取当前客户端信息

        desc: |
            获取当前客户端信息

        ret:
          - name: clients
            desc: 返回当前连接的客户端信息
            type: object
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            data['clients'] = biosen_server.clients
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


########################################################################################################################
#                                                   Test                                                               #
########################################################################################################################
# region 测试接口
# 区域点位同步
class SynchronizationAreaView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def get(self, request):
        """
        ---
        summary: |
            区域点位同步

        desc: |
            区域点位同步。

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
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            data = fao.TrySyncAreas()
            response.Success(data=data)
        except BaseError as err:
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)
# endregion


########################################################################################################################
#                                                   Other                                                              #
########################################################################################################################
# 2024.05.22 sjhunag add
class OtherSetLightView(APIView):
    schema = CustomSchema()

    @schema_decorator
    def post(self, request):
        """
        ---
        summary: |
            设置状态灯颜色
            
        desc: |
            设置状态灯颜色

        input:
          - name: r
            desc: 红色值
            type: integer
            required: true
            location: form
          - name: g
            desc: 绿色值
            type: integer
            required: true
            location: form
          - name: b
            desc: 蓝色值
            type: integer
            required: true
            location: form
          - name: w
            desc: 白色值
            type: integer
            required: true
            location: form
          - name: token
            desc: 接口令牌
            type: string
            required: true
            location: form
        ...
        """
        response = XimagingRes()
        data = {}
        try:
            post_data = request.data
            r = post_data.get("r")
            g = post_data.get("g")
            b = post_data.get("b")
            w = post_data.get("w")
            token = post_data.get("token")
            access_token = AccessToken()
            if not access_token.isController(token):
                response.Failure(XIMAGING_ERROR_TOKEN, "Illegal token", data)
                return Response(response.dict)

            if w is None:
                w = 0x00
            fao.SetLight(r, g, b, w)
            response.Success(data=data)
        except BaseError as err:
            logger.error("%s raise base error: %s" % (self.__class__.__name__, err.message))
            response.Failure(err.message_code, err.message_text, data)
        except Exception as err:
            logger.error("%s raise exception error: %s" % (self.__class__.__name__, repr(err)))
            response.Failure(XIMAGING_ERROR_UNKNOWN, repr(err), data)
        return Response(response.dict)


########################################################################################################################
#                                                WebSocket                                                             #
########################################################################################################################
# 2023.02.14 sjhunag add
# region WebSocket
# 监视器
def websocket_monitor(request):
    uwsgi.websocket_handshake()
    try:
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
            # update by nyz 2024.2.6 state manager
            data["status"] = fao.GetStatusTXT()
            # update by nyz 2024.2.6 state manager end
            uwsgi.websocket_send(json.dumps(data, ensure_ascii=False))
            time.sleep(0.1)
    except Exception as err:
        print("websockets error: ", XIMAGING_ERROR_UNKNOWN, repr(err))
    return HttpResponse(None)


# 日志推送
def websocket_logger(request):
    uwsgi.websocket_handshake()
    logger_manager = LoggerManager()
    random_payload = random.sample(string.ascii_letters + string.digits, 8)
    payload = "%s#%s" % (str(time.monotonic()), random_payload)
    uid = base64.b64encode(payload.encode("utf-8")).decode("utf-8")
    try:
        logger_manager.tail.register(uid)
        while True:
            message = uwsgi.websocket_recv_nb()
            if message:
                if message.decode('utf-8') == "quit":
                    break
            data = logger_manager.tail.seek(uid)
            if data:
                uwsgi.websocket_send(json.dumps(data, ensure_ascii=False))
            time.sleep(0.1)
    except Exception as err:
        print("websockets error: ", XIMAGING_ERROR_UNKNOWN, repr(err))
    finally:
        logger_manager.tail.unregister(uid)
    return HttpResponse(None)


# 事件推送
def websocket_event(request):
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
                    uwsgi.websocket_send(str(cur_events[timestamp]))
            events = list(cur_events.keys())
            time.sleep(0.1)
    except Exception as err:
        print("websockets error: ", XIMAGING_ERROR_UNKNOWN, repr(err))
    return HttpResponse(None)
# endregion
