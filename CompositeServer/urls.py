# -*- coding: utf-8 -*-
"""
URL configuration for CompositeServer project.

Examples:
Function views
    1. Add an import:  from my_app import views
    2. Add a URL to urlpatterns:  path('', views.home, name='home')
Class-based views
    1. Add an import:  from other_app.views import Home
    2. Add a URL to urlpatterns:  path('', Home.as_view(), name='home')
Including another URLconf
    1. Import the include() function: from django.urls import include, path
    2. Add a URL to urlpatterns:  path('blog/', include('blog.urls'))
"""
import sys
from django.contrib import admin
from django.urls import path, include, re_path
from django.views.static import serve
from django import __version__

from Utils.tools import compare_versions

if sys.version_info > (3, 10) and compare_versions(__version__, "5.0.0") == 1:
    from rest_framework import permissions
    from drf_yasg.views import get_schema_view
    from drf_yasg import openapi

    schema_view = get_schema_view(
       openapi.Info(
          title="X-Imaging API",
          default_version='v1',
          description="API for X-Imaging robot teaching system",
          terms_of_service="https://www.x-imaging.com/",
          contact=openapi.Contact(email="sjhuang@x-imaging.com"),
          # license=openapi.License(name="BSD License"),
       ),
       public=True,
       permission_classes=(permissions.AllowAny,),
    )
else:
    from rest_framework_swagger.views import get_swagger_view

from XimagingApp.views.views import *

from resources import DATA_PATH

# Wire up our API using automatic URL routing.
# Additionally, we include login URLs for the browsable API.
urlpatterns = [
    # # API urls
    ######################################################################
    # 2024.03.04 sjhunag add
    path('version/backend/', VersionBackendView.as_view()),

    ######################################################################
    # 2023.01.19 add
    path('authority/generate/', AuthorityGenerateView.as_view()),
    path('authority/consume/', AuthorityConsumeView.as_view()),
    path('authority/seize/', AuthoritySeizeView.as_view()),
    path('authority/loose/', AuthorityLooseView.as_view()),
    path('authority/isController/', AuthorityIsControllerView.as_view()),
    path('authority/isViewer/', AuthorityIsViewerView.as_view()),
    path('authority/isAccessible/', AuthorityIsAccessibleView.as_view()),

    ######################################################################
    # 2023.01.30 add
    path('configuration/configurations/', ConfigurationConfigurationsView.as_view()),
    path('configuration/updateConfigurations/', ConfigurationUpdateConfigurationsView.as_view()),
    path('configuration/biosenConfigurations/', ConfigurationBiosenConfigurationsView.as_view()),
    path('configuration/updateBiosenConfigurations/', ConfigurationUpdateBiosenConfigurationsView.as_view()),
    # 2023.02.21 sjhunag add
    path('configuration/robotConfigurations/', ConfigurationRobotConfigurationsView.as_view()),
    path('configuration/updateRobotConfigurations/', ConfigurationUpdateRobotConfigurationsView.as_view()),
    # 2023.02.25 sjhunag add
    path('configuration/actionDeviceConfigurations/', ConfigurationActionDeviceConfigurationsView.as_view()),

    ######################################################################
    # 2023.02.01 add
    path('initialization/isInitialized/', InitializationIsInitializedView.as_view()),
    path('initialization/initialize/', InitializationInitializeView.as_view()),
    path('initialization/finalize/', InitializationFinalizeView.as_view()),

    ######################################################################
    # 2023.02.21 sjhunag add
    path('robotControl/setJointsStepping/', RobotControlSetJointsSteppingView.as_view()),
    path('robotControl/setPoseStepping/', RobotControlSetPoseSteppingView.as_view()),
    path('robotControl/setJointsTuning/', RobotControlSetJointsTuningView.as_view()),
    path('robotControl/keepJointsTuningAlive/', RobotControlKeepJointsTuningAliveView.as_view()),
    path('robotControl/stopJointsTuning/', RobotControlStopJointsTuningView.as_view()),
    path('robotControl/setPoseTuning/', RobotControlSetPoseTuningView.as_view()),
    path('robotControl/keepPoseTuningAlive/', RobotControlKeepPoseTuningAliveView.as_view()),
    path('robotControl/stopPoseTuning/', RobotControlStopPoseTuningView.as_view()),

    path('robotControl/setMotion/', RobotControlSetMotionView.as_view()),
    path('robotControl/keepMotionAlive/', RobotControlKeepMotionAliveView.as_view()),
    path('robotControl/stopMotion/', RobotControlStopMotionView.as_view()),
    # 2023.02.24 sjhunag add
    path('robotControl/forward/', RobotControlForwardView.as_view()),
    path('robotControl/inverse/', RobotControlInverseView.as_view()),
    # 2023.04.24 nyz add
    path('robotControl/shutdown/', RobotControlShutdown.as_view()),
    # 2024.07.13 sjhuang add
    path('robotControl/calibrate/', RobotControlCalibrate.as_view()),
    # 2024.07.22 sjhuang add
    path('robotControl/release/', RobotControlRelease.as_view()),
    path('robotControl/hold/', RobotControlHold.as_view()),
    path('robotControl/teachingIdentify/', RobotControlTeachingIdentify.as_view()),
    path('robotControl/collisionIdentify/', RobotControlCollisionIdentify.as_view()),
    # 2023.06.13 nyz add
    # path('robotControl/separateAdjustPoseLevel/', RobotControlSeparateAdjustPoseLevel.as_view()),
    # path('robotControl/integratedAdjustPoseLevel/', RobotControlIntegratedAdjustPoseLevel.as_view()),
    # path('robotControl/getNowRxRy/', RobotControlGetNowRxRy.as_view()),
    # path('robotControl/setRelativeZero/', RobotControlSetRelativeZero.as_view()),
    # path('robotControl/setAbsoluteZero/', RobotControlSetAbsoluteZero.as_view()),
    # path('robotControl/robotToRxRyZero/', RobotControlToRxRyZero.as_view()),
    # 2023.12.11 sjhuang add
    path('robotControl/setRobotCoordinateByName/', RobotControlSetRobotCoordinateByNameView.as_view()),
    path('robotControl/getRobotCoordinateName/', RobotControlGetRobotCoordinateNameView.as_view()),
    # 2024.1.11 camera相关偏移配置及计算  nyz update
    path('robotControl/moveCameraToRobotOffset/', RobotControlMoveCameraToRobotOffsetView.as_view()),
    # 2024.1.11 camera相关偏移配置及计算  nyz update end
    # 2024.03.29 auto teaching by NYZ start
    path('robotControl/autoTeach/', RobotControlAutoTeachView.as_view()),
    path('robotControl/findBoardGetPose/', RobotControlFindBoardGetPoseView.as_view()),
    path('robotControl/p2BoardGetPose/', RobotControlP2BoardGetPoseView.as_view()),
    # 2024.03.29 auto teaching by NYZ end
    # 2024.06.28 update by NYZ start
    path('robotControl/getCurrentEndPos/', GetCurrentEndPosView.as_view()),
    path('robotControl/visualGuidanceTask/', VisualGuidanceTaskView.as_view()),

    # 2025.08.26 视觉示教修正 by NYZ start
    path('robotControl/viewTeach/', RobotControlViewTeachView.as_view()),
    # 2025.08.26 视觉示教修正 by NYZ end

    # 2024.06.28 update by NYZ end

    ######################################################################
    # 2023.02.09 sjhunag add
    path('database/findAreas/', DatabaseFindAreasView.as_view()),
    # 2023.02.15 nyz add
    path('database/getEOATs/', DatabaseGetEOATsView.as_view()),
    path('database/updateArea/', DatabaseUpdateAreaView.as_view()),
    path('database/deleteArea/', DatabaseDeleteAreaView.as_view()),
    path('database/newArea/', DatabaseNewAreaView.as_view()),
    path('database/getAllTagArea/', DatabaseGetAllTagAreaView.as_view()),

    # 2023.02.22 nyz add
    path('database/getAreasProcess/', DatabaseGetAreasProcess.as_view()),
    path('database/getWaypoints/', DatabaseGetWaypoints.as_view()),
    # 2023.02.23 nyz add
    path('database/getCacheAreaPose/', DatabaseGetCacheAreaPose.as_view()),
    path('database/getCurrentWaypoint/', DatabaseGetCurrentWaypoint.as_view()),
    path('database/stackContinuation/', DatabaseStackContinuation.as_view()),
    path('database/getRealNameList/', DatabaseGetRealNameList.as_view()),
    # 2023.02.27 nyz add
    path('database/getLogData/', DatabaseGetLogData.as_view()),
    # 2023.03.01 nyz add
    path('database/updateProcess/', DatabaseUpdateProcess.as_view()),
    # 2023.03.02 nyz add
    path('database/saveWaypoint/', DatabaseSaveWaypoint.as_view()),
    # 2023.03.06 nyz add
    path('database/findLinksData/', DatabaseFindLinksData.as_view()),
    # 2023.03.07 nyz add
    path('database/getLinksProcess/', DatabaseGetLinksProcess.as_view()),
    # 2023.03.07 nyz add
    path('database/getAllLinkPose/', DatabaseGetAllLinkPose.as_view()),
    # 2023.03.08 nyz add
    path('database/getAreaPose/', DatabaseGetAreaPose.as_view()),
    # 2024.06.04 nyz add
    path('database/getPoseByRealName/', DatabaseGetPoseByRealName.as_view()),
    path('database/saveInsideLink/', DatabaseSaveInsideLink.as_view()),
    path('database/saveGroupLink/', DatabaseSaveGroupLink.as_view()),
    path('database/groupLinksDelete/', DatabaseGroupLinksDelete.as_view()),
    path('database/saveGroupProcess/', DatabaseSaveGroupProcess.as_view()),
    # 2023.03.08 nyz add
    path('database/saveNewLink/', DatabaseSaveNewLink.as_view()),
    # 2023.03.10 nyz add
    path('database/deleteLink/', DatabaseDeleteLink.as_view()),
    # 2023.03.11 nyz add
    path('database/updateLinkProcess/', DatabaseUpdateLinkProcess.as_view()),
    # 2023.04.07 nyz add
    path('database/checkProcess/', DatabaseCheckProcess.as_view()),
    # 2023.11.1 nyz add
    path('database/getConsumable/', DatabaseGetConsumableData.as_view()),
    path('database/saveConsumable/', DatabaseSaveConsumableData.as_view()),
    path('database/updateConsumable/', DatabaseUpdateConsumableData.as_view()),
    path('database/deleteConsumable/', DatabaseDeleteConsumableData.as_view()),

    # 2025.03.19 nyz add
    path('database/getRobotConfig/', DatabaseGetRobotConfig.as_view()),
    # 2025.03.19 nyz end

    ######################################################################
    # 2023.03.13 nyz add
    path('actionControl/peripheralControl/', PeripheralControl.as_view()),
    path('actionControl/gripControl/', GripControlView.as_view()),
    path('actionControl/vehicleMove/', VehicleMoveView.as_view()),
    path('actionControl/vehicleHome/', VehicleHomeView.as_view()),
    path('actionControl/vehicleStop/', VehicleStopView.as_view()),
    path('actionControl/vehicleReset/', VehicleResetView.as_view()),
    # 2023.11.21 nyz add
    path('actionControl/getCameraJpg/', GetCameraJpgView.as_view()),
    path('actionControl/getCameraOffset/', GetCameraOffsetView.as_view()),
    path('actionControl/calibrateLocation/', CalibrateLocationView.as_view()),
    # 2023.11.21 nyz add end
    # 2023.12.21 nyz add
    path('actionControl/agvControlMotion/', VehicleControlMotionView.as_view()),
    path('actionControl/agvControlKeep/', VehicleControlKeepView.as_view()),
    path('actionControl/agvControlStop/', VehicleControlStopView.as_view()),
    path('actionControl/agvGetMapList/', VehicleGetMapListView.as_view()),
    path('actionControl/agvLoadMap/', VehicleGetLoadMapView.as_view()),
    path('actionControl/agvGotoLocation/', VehicleGotoLocationView.as_view()),
    # 2023.12.21 nyz add end

    ######################################################################
    # 2023.03.30 nyz add
    path('command/transfer/', CommandTransfer.as_view()),
    path('command/pick/', CommandPick.as_view()),
    path('command/place/', CommandPlace.as_view()),
    path('command/perform/', CommandPerform.as_view()),
    path('command/readyTo/', CommandReadyTo.as_view()),
    path('command/teachArray/', CommandTeachArray.as_view()),
    # 2023.07.06 nyz add
    # 开盖
    path('command/uncover/', UncoverView.as_view()),
    # 关盖
    path('command/cover/', CoverView.as_view()),
    # 2023.07.06 nyz end
    # 2024.03.26 nyz update
    path('command/gotobase/', GoToBase.as_view()),
    # 2024.03.26 nyz update end
    # 2024.06.19 军科院离心机 jaka专用 画8字接口（研磨糊状试剂） NYZ
    # path('command/circular8/', CommandCircular8.as_view()),

    # 2024.06.28 update by NYZ start
    path('command/pickBacteria/', PickBacteriaView.as_view()),
    path('command/switchEOAT/', CommandSwitchEOAT.as_view()),
    # 2024.06.28 update by NYZ end

    # 2024.05.22 sjhuang update
    path('command/emergencyStop/', CommandEmergencyStop.as_view()),
    # 2024.05.22 sjhuang update end

    # 2024.04.15 nyz add
    path('program/saveProgramXmlTxt/', SaveProgramXmlTxt.as_view()),
    path('program/getAllProgramName/', GetAllProgramName.as_view()),
    path('program/showProgramByName/', ShowProgramByName.as_view()),
    path('program/deleteProgram/', DeleteProgramByName.as_view()),
    path('program/getExecutState/', GetExecuteState.as_view()),
    path('program/pauseScript/', PauseScript.as_view()),
    # 2024.04.15 nyz update end

    # 2024.07.12 show system info add by NYZ start
    path('system/getRobotInfo/', GetRobotInfo.as_view()),
    path('system/getNetworkInfo/', GetNetWorkInfo.as_view()),
    # 2024.07.12 show system info add by NYZ end

    # 2024.09.06 nyz add
    path('system/uploadSourceZipFile/', UploadSourceZipFileView.as_view()),
    path('system/mergeSourceZipFile/', MergeSourceZipFileView.as_view()),
    path('system/clrUpgrade/', ClrUpgradeView.as_view()),
    path('system/restart/', RestartView.as_view()),
    path('system/getBackupFiles/', GetBackupFilesView.as_view()),
    path('system/rollbackSystem/', RollbackSystemView.as_view()),
    # 2024.09.06 nyz end

    ######################################################################
    # 2023.02.21 sjhunag add
    path('access/enum/', AccessGetEnumView.as_view()),
    # 2023.03.04 sjhunag add
    path('access/resetRobot/', AccessResetRobotView.as_view()),
    # 2024.12.09 nyz add just for 挑菌项目的那台jakazu3
    path('access/clearJakaZu3/', AccessClearJakaZu3View.as_view()),

    ######################################################################
    # 2023.03.09 sjhunag add
    path('network/ifconfig/', NetworkIfconfigView.as_view()),
    path('network/ping/', NetworkPingView.as_view()),
    # 2023.07.10 sjhuang add
    path('network/netcards/', NetworkNetcardsView.as_view()),
    path('network/setNetcardToDHCP/', NetworkSetNetcardToDHCPView.as_view()),
    path('network/setNetcard/', NetworkSetNetcardView.as_view()),
    path('network/clients/', NetworkClientsView.as_view()),

    ######################################################################
    # 2023.02.21 sjhunag add
    path('synchronization/area/', SynchronizationAreaView.as_view()),

    ######################################################################
    # 2020.07.17 add
    path('script/execScript/', ScriptExecScriptView.as_view()),
    path('script/execScriptByname/', ScriptExecScriptByNameView.as_view()),
    path('script/stopScript/', ScriptStopScriptView.as_view()),
    path('script/saveScript/', ScriptSaveScriptView.as_view()),
    path('script/deleteScript/', ScriptDeleteScriptView.as_view()),
    path('script/script/', ScriptGetScriptView.as_view()),
    path('script/scriptList/', ScriptGetScriptListView.as_view()),
    path('script/scriptStatus/', ScriptGetScriptStatusView.as_view()),

    # 2023.02.21 sjhunag modify
    path('script-api/gripAction/', ScriptGripActionView.as_view()),
    # 2023.02.25 sjhunag add
    path('script-api/peripheralAction/', ScriptPeripheralActionView.as_view()),
    path('script-api/curLocation/', ScriptGetCurLocationView.as_view()),
    path('script-api/curLock/', ScriptGetCurLockView.as_view()),
    path('script-api/battery/', ScriptGetBatteryView.as_view()),
    path('script-api/moveTo/', ScriptMoveToView.as_view()),
    path('script-api/calibrateLocation/', ScriptCalibrateLocationView.as_view()),
    path('script-api/locationOffset/', ScriptGetLocationOffsetView.as_view()),
    path('script-api/setCurLocationOffset/', ScriptSetCurLocationOffsetView.as_view()),
    path('script-api/curLocationOffset/', ScriptGetCurLocationOffsetView.as_view()),
    path('script-api/clearCurLocationOffset/', ScriptClearCurLocationOffsetView.as_view()),
    path('script-api/alignLocation/', ScriptAlignLocationView.as_view()),
    path('script-api/calcPoseBaseLocation/', ScriptCalcPoseBaseLocationView.as_view()),
    path('script-api/teach/', ScriptTeachView.as_view()),
    path('script-api/pose/', ScriptGetPoseView.as_view()),
    # 2023.02.14 sjhunag add
    path('script-api/currentPose/', ScriptGetCurrentPoseView.as_view()),
    path('script-api/move/', ScriptMoveView.as_view()),
    path('script-api/forward/', ScriptForwardView.as_view()),
    path('script-api/inverse/', ScriptInverseView.as_view()),
    path('script-api/resetRobot/', ScriptResetRobotView.as_view()),
    path('script-api/getConsumable/', ScriptGetConsumableView.as_view()),

    # 2023.10.16 sjhuang add
    path('app/start/', AppStartView.as_view()),
    path('app/restart/', AppRestartView.as_view()),
    path('app/stop/', AppStopView.as_view()),
    path('app/state/', AppStateView.as_view()),
    path('app/error/', AppErrorView.as_view()),
    path('app/apps/', AppAppsView.as_view()),
    path('app/emitSignal/', AppEmitSignalView.as_view()),

    # 2023.02.14 sjhunag add
    path('monitor/', websocket_monitor),
    path('logger/', websocket_logger),
    path('event/', websocket_event),

    # 2023.11.21 nyz add
    re_path(r'temp_file/(?P<path>.*)$', serve, {'document_root': DATA_PATH}),

    # 2024.05.22 sjhuang update
    path('other/setLight/', OtherSetLightView.as_view()),
    # 2024.05.22 sjhuang update end

    path('robotControl/wav/', RobotControlWavView.as_view()),
    path('robotControl/loopwork/', RobotControlLoopWorkView.as_view()),
]

if sys.version_info > (3, 10) and compare_versions(__version__, "5.0.0") == 1:
    urlpatterns.extend([
        path('admin/', admin.site.urls),

        # Swagger power by drf-yasg
        path('docs<format>/', schema_view.without_ui(cache_timeout=0), name='schema-json'),
        path('docs/', schema_view.with_ui('swagger', cache_timeout=0), name='schema-swagger-ui'),
        # path('redoc/', schema_view.with_ui('redoc', cache_timeout=0), name='schema-redoc'),
    ])
else:
    urlpatterns.extend([
        # path('admin/', admin.site.urls),

        # swagger API docs
        path('docs/', get_swagger_view(title='API Docs')),

        # rest framework router
        # path('', include(router.urls)),

        # django rest framework login
        path('auth/', include('rest_framework.urls', namespace='rest_framework')),
    ])
