# -*- coding: utf-8 -*-
import sys
from django.apps import AppConfig
from django import __version__
from Utils.tools import compare_versions

if sys.version_info > (3, 12) and compare_versions(__version__, "5.0.0") == 1:
    class XimagingappConfig(AppConfig):
        default_auto_field = 'django.db.models.BigAutoField'
        name = 'XimagingApp'
else:
    class XimagingAppConfig(AppConfig):
        name = 'XimagingApp'
