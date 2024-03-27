# -*- coding: utf-8 -*-
import binascii
import struct
import re

from binascii import unhexlify
from crcmod import mkCrcFun


TIME_FORMAT = '%Y-%m-%d %H:%M:%S.%f'


####################################################################################################################
# Modbus TCP工具
def write_int(value, bit):
    return int(hex((value + (1 << bit)) % (1 << bit)), 16)


def read_int(value, bit):
    if (value & (1 << (bit - 1))) != 0:
        value = value - (1 << bit)
    return value


def read_float(*args, reverse=False):
    for n, m in args:
        n, m = '%04x' % n, '%04x' % m
    if reverse:
        v = n + m
    else:
        v = m + n
    y_bytes = bytes.fromhex(v)
    y = struct.unpack('!f', y_bytes)[0]
    y = round(y, 6)
    return y


def write_float(value, reverse=False):
    y_bytes = struct.pack('!f', value)
    # y_hex = bytes.hex(y_bytes)
    y_hex = ''.join(['%02x' % i for i in y_bytes])
    n, m = y_hex[:-4], y_hex[-4:]
    n, m = int(n, 16), int(m, 16)
    if reverse:
        v = [n, m]
    else:
        v = [m, n]
    return v


def read_hex_dint(*args, reverse=False):
    for n, m in args:
        n, m = '%04x' % n, '%04x' % m
    if reverse:
        v = n + m
    else:
        v = m + n
    y_bytes = bytes.fromhex(v)
    y = struct.unpack('!i', y_bytes)[0]
    return y


def read_dint(*args, reverse=False):
    for n, m in args:
        if not reverse:
            return (m << 16) | n
        else:
            return (n << 16) | m


def write_dint(value, reverse=False):
    y_bytes = struct.pack('!i', value)
    y_hex = ''.join(['%02x' % i for i in y_bytes])
    n, m = y_hex[:-4], y_hex[-4:]
    n, m = int(n, 16), int(m, 16)
    if reverse:
        v = [n, m]
    else:
        v = [m, n]
    return v


def read_multi_int(raw, reverse=False):
    value = 0
    if reverse:
        for i in range(len(raw)):
            value = (raw[i] << 8 * i) | value
    else:
        for i in range(len(raw), 0, -1):
            value = (raw[i - 1] << (8 * (len(raw) - i))) | value
    return value


def write_multi_int(value, byte_num=1, unsigned=False, reverse=False):
    if unsigned:
        value = hex(value)
        value = value.replace("0x", "")
    else:
        bits = 8 * byte_num
        if value > 2 ** (bits - 1) - 1:
            raise Exception("Input data is too big, can not transform to %s bytes hex number" % str(byte_num))
        if value < -2 ** (bits - 1):
            raise Exception("Input data is too small, can not transform to %s bytes hex number" % str(byte_num))

        if value < 0:
            value = 2 ** bits + value
            binary_value = bin(value)
            binary_value = binary_value[2:len(binary_value)]
            value = hex(int(binary_value, 2))
            value = value.replace("0x", "")
        else:
            binary_value = bin(value)
            binary_value = binary_value[2:len(binary_value)]
            for i in range(0, bits - len(binary_value)):
                binary_value = '0' + binary_value
            value = hex(int(binary_value, 2))
            value = value[2:len(value)]

    value = value.replace(" ", "").rjust(byte_num * 2, '0').upper()
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i*2-2:i*2]
        value = raw_value

    raw_value = list()
    for i in range(byte_num):
        raw_value.append(int(value[i*2:i*2+2], base=16))
    value = raw_value
    return value


def write_multi_float(value, byte_num=1, reverse=False):
    if byte_num not in [1, 2, 4, 8]:
        raise Exception("Illegal byte number")
    bits = 8 * byte_num
    if value > 2 ** (bits - 1) - 1:
        raise Exception("Input data is too big, can not transform to %s bytes hex number" % str(byte_num))
    if value < -2 ** (bits - 1):
        raise Exception("Input data is too small, can not transform to %s bytes hex number" % str(byte_num))

    y_bytes = struct.pack('!f', value)
    y_hex = ''.join(['%02x' % i for i in y_bytes])
    raw_value = list()
    dev = int(len(y_hex) / byte_num)
    for i in range(byte_num):
        raw_value.append(int(y_hex[i*dev:i*dev+dev], base=16))
    if reverse:
        value = list()
        for i in range(len(raw_value), 0, -1):
            value.append(raw_value[i - 1])
    else:
        value = raw_value
    return value


# CRC16/MODBUS
def crc16_modbus(hexs, reversal=False):
    crc16 = mkCrcFun(0x18005, rev=True, initCrc=0xFFFF, xorOut=0x0000)
    return get_crc_value(hexs, crc16, reversal)


# CRC16/IBM
def crc16_ibm(hexs, reversal=False):
    crc16 = mkCrcFun(0x18005, rev=True, initCrc=0x0000, xorOut=0x0000)
    return get_crc_value(hexs, crc16, reversal)


# common func
def get_crc_value(s, crc16, reversal):
    data = s.replace(' ', '')
    crc_out = hex(crc16(unhexlify(data))).upper()
    str_list = list(crc_out)
    if len(str_list) == 3:
        str_list.insert(2, '0')
        str_list.insert(2, '0')
        str_list.insert(2, '0')
    if len(str_list) == 4:
        str_list.insert(2, '0')
        str_list.insert(2, '0')
    if len(str_list) == 5:
        str_list.insert(2, '0')  # 位数不足补0
    crc_data = ''.join(str_list[2:])
    if reversal:
        return crc_data[2:] + crc_data[:2]
    else:
        return crc_data


####################################################################################################################
# Modbus RTU工具
# FORMAT
def HEXS2HEXB(value):
    value = value.replace(" ", "")
    return bytes.fromhex(value)


def HEXB2HEXS(value):
    return value.hex().upper()


def HEXS2FLOAT(value, byte_num=4, little=True, reverse=False):
    value = value.replace(" ", "").rjust(byte_num * 2, '0')
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i*2-2:i*2]
        value = raw_value

    if little:
        value = struct.unpack('>f', bytes.fromhex(value))[0]
    else:
        value = struct.unpack('<f', bytes.fromhex(value))[0]
    return value


def HEXS2INT(value, byte_num=1, unsigned=True, reverse=False):
    value = value.replace(" ", "").rjust(byte_num * 2, '0')
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i*2-2:i*2]
        value = raw_value

    if unsigned:
        value = int(value, 16)
    else:
        bit = 8 * byte_num
        value = int(value, 16)
        if value > 2 ** (bit - 1) - 1:
            value = 2 ** bit - value
            value = 0 - value
    return value


def INT2HEXS(value, byte_num=1, unsigned=True, reverse=False):
    if unsigned:
        value = hex(value)
        value = value.replace("0x", "")
    else:
        bits = 8 * byte_num
        if value > 2 ** (bits - 1) - 1:
            raise Exception("Input data is too big, can not transform to %s bytes hex number" % str(byte_num))
        if value < -2 ** (bits - 1):
            raise Exception("Input data is too small, can not transform to %s bytes hex number" % str(byte_num))

        if value < 0:
            value = 2 ** bits + value
            binary_value = bin(value)
            binary_value = binary_value[2:len(binary_value)]
            value = hex(int(binary_value, 2))
            value = value.replace("0x", "")
        else:
            binary_value = bin(value)
            binary_value = binary_value[2:len(binary_value)]
            for i in range(0, bits - len(binary_value)):
                binary_value = '0' + binary_value
            value = hex(int(binary_value, 2))
            value = value[2:len(value)]

    value = value.replace(" ", "").rjust(byte_num * 2, '0').upper()
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i*2-2:i*2]
        value = raw_value
    return value


def HEXS2STR(value):
    str_bin = binascii.unhexlify(value)
    return str_bin.decode('utf-8')


if __name__ == "__main__":
    arg = []
    print(read_multi_int(arg, reverse=False))
