# -*- coding: utf-8 -*-
import sys
import yaml
import coreapi
from urllib.parse import urljoin
from rest_framework.schemas import AutoSchema
from django import __version__
from Utils.tools import compare_versions


def schema_decorator(func):
    yaml_doc = None
    method_doc_string = func.__doc__
    if method_doc_string:
        method_doc_content = method_doc_string.split('\n')[1:-1]

        yaml_begin_index = 0
        method_doc_indentation = 0
        for line in range(len(method_doc_content)):
            indentation = method_doc_content[line].find('---')
            if indentation != -1:
                yaml_begin_index = line
                method_doc_indentation = indentation

        new_method_doc_string = ""
        for line in range(len(method_doc_content)):
            if line >= yaml_begin_index:
                method_doc_content[line] = method_doc_content[line][method_doc_indentation:]
                new_method_doc_string = new_method_doc_string + method_doc_content[line] + "\n"

        try:
            yaml_doc = yaml.safe_load(new_method_doc_string)
        except Exception as err:
            print("%s raise an error %s in schema_decorator" % (func.__name__, err))
            yaml_doc = None

    if (sys.version_info > (3, 12) and compare_versions(__version__, "5.0.0") == 1) and func.__name__ == 'get':
        from drf_yasg.utils import swagger_auto_schema
        from drf_yasg import openapi

        IN_TYPE = [
            openapi.IN_BODY,
            openapi.IN_PATH,
            openapi.IN_QUERY,
            openapi.IN_FORM,
            openapi.IN_HEADER
        ]

        TYPE_TYPE = [
            openapi.TYPE_OBJECT,
            openapi.TYPE_STRING,
            openapi.TYPE_NUMBER,
            openapi.TYPE_INTEGER,
            openapi.TYPE_BOOLEAN,
            openapi.TYPE_ARRAY,
            openapi.TYPE_FILE,
        ]

        operation_description = None
        operation_summary = None
        manual_parameters = None
        responses = None

        if yaml_doc is not None:
            _summary = yaml_doc.get('summary', '')
            _desc = yaml_doc.get('desc', '')
            _method_desc = str(_desc) + '\n\n' + 'parameters: '
            _inputs = yaml_doc.get('input', [])
            _params = list()
            if _inputs is not None:
                for i in _inputs:
                    _name = i.get('name')
                    _desc = i.get('desc')
                    _required = i.get('required', False)
                    _type = i.get('type', 'string')
                    for type_type in TYPE_TYPE:
                        if _type in type_type:
                            _type = type_type
                    _location = i.get('location', 'query')
                    for in_type in IN_TYPE:
                        if _location in in_type:
                            _location = in_type
                    _method_desc += '\n  - name: ' + str(_name) + \
                                    '\n    desc: ' + str(_desc) + \
                                    '\n    type: ' + str(_type) + \
                                    '\n    required: ' + str(_required)
                    _param = openapi.Parameter(_name, _location, description=_desc, type=_type, required=_required)
                    _params.append(_param)

            _ret = ''
            _returns = yaml_doc.get('ret', [])
            _datas = dict()
            if _returns is not None:
                for i in _returns:
                    _ret_name = i.get('name')
                    _ret_desc = i.get('desc')
                    _ret_type = i.get('type', 'string')
                    for type_type in TYPE_TYPE:
                        if _ret_type in type_type:
                            _ret_type = type_type
                    _ret += '\n  - name: ' + str(_ret_name) + \
                            '\n    desc: ' + str(_ret_desc) + \
                            '\n    type: ' + str(_ret_type)
                    if _ret_type == openapi.TYPE_ARRAY:
                        _data = openapi.Schema(type=_ret_type, description=_ret_desc,
                                               items=openapi.Schema(type=openapi.TYPE_STRING))
                    elif _ret_type == openapi.TYPE_OBJECT:
                        _data = openapi.Schema(type=_ret_type, description=_ret_desc,
                                               properties=dict())
                    else:
                        _data = openapi.Schema(type=_ret_type, description=_ret_desc)
                    _datas[_ret_name] = _data

            if _ret:
                _method_desc += '\n\n' + 'return: ' + str(_ret)

            _responses = {
                200: openapi.Schema(
                    type=openapi.TYPE_OBJECT,
                    properties={
                        'success': openapi.Schema(type=openapi.TYPE_BOOLEAN, description="请求是否成功"),
                        'message': openapi.Schema(type=openapi.TYPE_STRING, description="请求错误信息"),
                        'code': openapi.Schema(type=openapi.TYPE_STRING, description="请求错误代码"),
                        'data': openapi.Schema(type=openapi.TYPE_OBJECT, description="请求返回数据",
                                               properties=_datas),
                    }
                )
            }

            operation_description = _method_desc
            operation_summary = _summary
            manual_parameters = _params
            responses = _responses

        @swagger_auto_schema(
            operation_description=operation_description,
            operation_summary=operation_summary,
            manual_parameters=manual_parameters,
            responses=responses
        )
        def _wrapped_get(*args, **kwargs):
            return func(*args, **kwargs)
        return _wrapped_get
    elif (sys.version_info > (3, 12) and compare_versions(__version__, "5.0.0") == 1) and func.__name__ == 'post':
        from drf_yasg.utils import swagger_auto_schema
        from drf_yasg import openapi

        IN_TYPE = [
            openapi.IN_BODY,
            openapi.IN_PATH,
            openapi.IN_QUERY,
            openapi.IN_FORM,
            openapi.IN_HEADER
        ]

        TYPE_TYPE = [
            openapi.TYPE_OBJECT,
            openapi.TYPE_STRING,
            openapi.TYPE_NUMBER,
            openapi.TYPE_INTEGER,
            openapi.TYPE_BOOLEAN,
            openapi.TYPE_ARRAY,
            openapi.TYPE_FILE,
        ]

        operation_description = None
        operation_summary = None
        request_body = None
        responses = None

        if yaml_doc is not None:
            _summary = yaml_doc.get('summary', '')
            _desc = yaml_doc.get('desc', '')
            _method_desc = str(_desc) + '\n\n' + 'parameters: '
            _inputs = yaml_doc.get('input', [])
            _params = dict()
            if _inputs is not None:
                for i in _inputs:
                    _name = i.get('name')
                    _desc = i.get('desc')
                    _required = i.get('required', False)
                    _type = i.get('type', 'string')
                    for type_type in TYPE_TYPE:
                        if _type in type_type:
                            _type = type_type
                    _location = i.get('location', 'formData')
                    for in_type in IN_TYPE:
                        if _location in in_type:
                            _location = in_type
                    _method_desc += '\n  - name: ' + str(_name) + \
                                    '\n    desc: ' + str(_desc) + \
                                    '\n    type: ' + str(_type) + \
                                    '\n    required: ' + str(_required)
                    if _type == openapi.TYPE_ARRAY:
                        _param = openapi.Schema(type=_type, description=_desc,
                                                items=openapi.Schema(type=openapi.TYPE_STRING))
                    elif _type == openapi.TYPE_OBJECT:
                        _param = openapi.Schema(type=_type, description=_desc,
                                                properties=dict())
                    else:
                        _param = openapi.Schema(type=_type, description=_desc)
                    _params[_name] = _param

            _ret = ''
            _returns = yaml_doc.get('ret', [])
            _datas = dict()
            if _returns is not None:
                for i in _returns:
                    _ret_name = i.get('name')
                    _ret_desc = i.get('desc')
                    _ret_type = i.get('type', 'string')
                    for type_type in TYPE_TYPE:
                        if _ret_type in type_type:
                            _ret_type = type_type
                    _ret += '\n  - name: ' + str(_ret_name) + \
                            '\n    desc: ' + str(_ret_desc) + \
                            '\n    type: ' + str(_ret_type)
                    if _ret_type == openapi.TYPE_ARRAY:
                        _data = openapi.Schema(type=_ret_type, description=_ret_desc,
                                               items=openapi.Schema(type=openapi.TYPE_STRING))
                    elif _ret_type == openapi.TYPE_OBJECT:
                        _data = openapi.Schema(type=_ret_type, description=_ret_desc,
                                               properties=dict())
                    else:
                        _data = openapi.Schema(type=_ret_type, description=_ret_desc)
                    _datas[_ret_name] = _data

            if _ret:
                _method_desc += '\n\n' + 'return: ' + str(_ret)

            _responses = {
                200: openapi.Schema(
                    type=openapi.TYPE_OBJECT,
                    properties={
                        'success': openapi.Schema(type=openapi.TYPE_BOOLEAN, description="请求是否成功"),
                        'message': openapi.Schema(type=openapi.TYPE_STRING, description="请求错误信息"),
                        'code': openapi.Schema(type=openapi.TYPE_STRING, description="请求错误代码"),
                        'data': openapi.Schema(type=openapi.TYPE_OBJECT, description="请求返回数据",
                                               properties=_datas),
                    }
                )
            }

            operation_description = _method_desc
            operation_summary = _summary
            if _params:
                request_body = openapi.Schema(
                        type=openapi.TYPE_OBJECT,
                        required=list(_params.keys()),
                        properties=_params,
                    )
            else:
                request_body = None
            responses = _responses

        @swagger_auto_schema(
            operation_description=operation_description,
            operation_summary=operation_summary,
            request_body=request_body,
            responses=responses
        )
        def _wrapped_post(*args, **kwargs):
            return func(*args, **kwargs)
        return _wrapped_post
    else:
        def _wrapped_func(*args, **kwargs):
            return func(*args, **kwargs)
        return _wrapped_func


class CustomSchema(AutoSchema):
    def get_link(self, path, method, base_url):
        view = self.view
        fields = self.get_path_fields(path, method)
        _method_desc = ''

        try:
            method_name = getattr(view, 'action', method.lower())
            method_doc_string = getattr(view, method_name, None).__doc__
            if method_doc_string:
                method_doc_content = method_doc_string.split('\n')[1:-1]

                yaml_begin_index = 0
                method_doc_indentation = 0
                for line in range(len(method_doc_content)):
                    indentation = method_doc_content[line].find('---')
                    if indentation != -1:
                        yaml_begin_index = line
                        method_doc_indentation = indentation

                new_method_doc_string = ""
                for line in range(len(method_doc_content)):
                    if line >= yaml_begin_index:
                        method_doc_content[line] = method_doc_content[line][method_doc_indentation:]
                        new_method_doc_string = new_method_doc_string + method_doc_content[line] + "\n"

                try:
                    yaml_doc = yaml.safe_load(new_method_doc_string)
                except Exception as err:
                    print(err)
                    yaml_doc = None

                if yaml_doc:
                    _desc = yaml_doc.get('desc', '')
                    _method_desc = str(_desc) + '\n\n' + 'parameters: '
                    params = yaml_doc.get('input', [])
                    if params is not None:
                        for i in params:
                            _name = i.get('name')
                            _desc = i.get('desc')
                            _required = i.get('required', False)
                            _type = i.get('type', 'string')
                            _location = i.get('location', 'form')
                            _method_desc += '\n  - name: ' + str(_name) + \
                                            '\n    desc: ' + str(_desc) + \
                                            '\n    type: ' + str(_type) + \
                                            '\n    required: ' + str(_required)
                            field = coreapi.Field(
                                name=_name,
                                location=_location,
                                required=_required,
                                description=_desc,
                                type=_type
                            )
                            fields.append(field)

                    _ret = ''
                    returns = yaml_doc.get('ret', [])
                    if returns is not None:
                        for i in returns:
                            _ret_name = i.get('name')
                            _ret_desc = i.get('desc')
                            _ret_type = i.get('type', 'string')
                            _ret += '\n  - name: ' + str(_ret_name) + \
                                    '\n    desc: ' + str(_ret_desc) + \
                                    '\n    type: ' + str(_ret_type)
                    if _ret:
                        _method_desc += '\n\n' + 'return: ' + str(_ret)
                else:
                    fields += self.get_serializer_fields(path, method)
        except Exception as err:
            print(err)
            fields += self.get_serializer_fields(path, method)

        fields += self.get_pagination_fields(path, method)
        fields += self.get_filter_fields(path, method)

        manual_fields = self.get_manual_fields(path, method)
        fields = self.update_fields(fields, manual_fields)

        if fields and any([field.location in ('form', 'body') for field in fields]):
            encoding = self.get_encoding(path, method)
        else:
            encoding = None

        if base_url and path.startswith('/'):
            path = path[1:]

        return coreapi.Link(
            url=urljoin(base_url, path),
            action=method.lower(),
            encoding=encoding,
            fields=fields,
            description=_method_desc
        )
