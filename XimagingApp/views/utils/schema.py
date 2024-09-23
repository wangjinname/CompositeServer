# -*- coding: utf-8 -*-
import yaml
import coreapi
from urllib.parse import urljoin
from rest_framework.schemas import AutoSchema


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
