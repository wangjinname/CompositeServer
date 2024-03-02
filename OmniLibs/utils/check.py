# -*- coding: utf-8 -*-
import numpy
from numbers import Number


class CheckTypes:
    __qualname__ = 'CheckTypes'

    @staticmethod
    def is_type_of(variable, obj):
        return isinstance(variable, obj)

    @staticmethod
    def is_string(variable):
        return isinstance(variable, str)

    @staticmethod
    def is_bool(variable):
        return isinstance(variable, bool)

    @staticmethod
    def is_integer(variable):
        return isinstance(variable, int)

    @staticmethod
    def is_number(variable):
        return isinstance(variable, Number) and not isinstance(variable, bool)

    @staticmethod
    def is_list(variable):
        return isinstance(variable, list)

    @staticmethod
    def is_dictionary(variable):
        return isinstance(variable, dict)

    @staticmethod
    def is_list_of_numbers(variable, length=None):
        if type(variable) is list or type(variable) is numpy.ndarray:
            if length is not None and len(variable) != length:
                return False
            for value in variable:
                while not CheckTypes.is_number(value):
                    return False
            return True
        return False

    @staticmethod
    def is_dict_of_numbers(variable, length=None, key_range=None):
        if type(variable) is dict:
            if length is not None and len(variable) != length:
                return False
            for (key, value) in variable.items():
                if key_range is not None and key not in key_range:
                    return False
                while not CheckTypes.is_number(value):
                    return False
            return True
        return False
