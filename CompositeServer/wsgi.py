# -*- coding: utf-8 -*-
"""
WSGI config for CompositeServer project.

It exposes the WSGI callable as a module-level variable named ``application``.

For more information on this file, see
https://docs.djangoproject.com/en/2.2/howto/deployment/wsgi/
"""

import os
from django.core.wsgi import get_wsgi_application
os.environ.setdefault('DJANGO_SETTINGS_MODULE', 'CompositeServer.settings')

djangoapp = get_wsgi_application()


def application(env, start_response):
    def fake_response(status, headers, *args, **kwargs):
        pass

    if "monitor/" in env['PATH_INFO']:
        djangoapp(env, fake_response)
        return []

    if "logger/" in env['PATH_INFO']:
        djangoapp(env, fake_response)
        return []

    if "event/" in env['PATH_INFO']:
        djangoapp(env, fake_response)
        return []

    return djangoapp(env, start_response)
