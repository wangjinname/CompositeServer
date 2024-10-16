# -*- coding: utf-8 -*-
import binascii
import re
import struct
import datetime
import uuid
from binascii import unhexlify
from crcmod import mkCrcFun
from distutils.version import StrictVersion

from Utils.defines import TIME_FORMAT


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


def read_dint(*args, reverse=False):
    for n, m in args:
        n, m = '%04x' % n, '%04x' % m
    if reverse:
        v = n + m
    else:
        v = m + n
    y_bytes = bytes.fromhex(v)
    y = struct.unpack('!i', y_bytes)[0]
    return y


def write_dint(value, reverse=False):
    y_bytes = struct.pack('!i', value)
    # y_hex = bytes.hex(y_bytes)
    y_hex = ''.join(['%02x' % i for i in y_bytes])
    n, m = y_hex[:-4], y_hex[-4:]
    n, m = int(n, 16), int(m, 16)
    if reverse:
        v = [n, m]
    else:
        v = [m, n]
    return v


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


def STR2HEXS(value):
    hexs = binascii.b2a_hex(str(value).encode("utf-8")).decode("utf-8")
    return hexs.upper()


########################################################################################################################
# 时间工具
def GetBeforeDay(day, before):
    today = datetime.datetime.strptime(day, TIME_FORMAT)
    offset = datetime.timedelta(days=-before)
    result = (today + offset).strftime("%Y-%m-%d")
    return result


########################################################################################################################
# 通用工具
def OrientationFilter(orientation):
    if isinstance(orientation, int) or isinstance(orientation, float):
        orientation = [orientation]
    if isinstance(orientation, list):
        for i in range(len(orientation)):
            if orientation[i] > 180.0:
                orientation[i] = orientation[i] - 360
            if orientation[i] < -180.0:
                orientation[i] = orientation[i] + 360
        return orientation


def GetUUID(timestamp=True):
    if timestamp:
        get_timestamp_uuid = uuid.uuid1()
        return get_timestamp_uuid
    else:
        get_random_number_uuid = uuid.uuid4()
        return get_random_number_uuid


# IP检查
def CheckIP(ipAddr):
    compile_ip = re.compile(r'^(1\d{2}|2[0-4]\d|25[0-5]|[1-9]\d|[1-9])\.(1\d{2}|2[0-4]\d|25[0-5]|[1-9]\d|\d)\.'
                            r'(1\d{2}|2[0-4]\d|25[0-5]|[1-9]\d|\d)\.(1\d{2}|2[0-4]\d|25[0-5]|[1-9]\d|\d)$')
    if compile_ip.match(ipAddr):
        return True
    else:
        return False


# 整型转换为子网掩码
def ExchangeMaskint(mask_int):
    bin_arr = ['0' for i in range(32)]
    for i in range(mask_int):
        bin_arr[i] = '1'
    tmpmask = [''.join(bin_arr[i * 8:i * 8 + 8]) for i in range(4)]
    tmpmask = [str(int(tmpstr, 2)) for tmpstr in tmpmask]
    return '.'.join(tmpmask)


# 子网掩码转换为整型
def ExchangeMask(mask):
    # 计算二进制字符串中 ‘1’ 的个数
    count_bit = lambda bin_str: len([i for i in bin_str if i == '1'])
    # 分割字符串格式的子网掩码为四段列表
    mask_splited = mask.split('.')
    # 转换各段子网掩码为二进制, 计算十进制
    mask_count = [count_bit(bin(int(i))) for i in mask_splited]
    return sum(mask_count)


# 版本比较
def compare_versions(version1, version2):
    v1 = StrictVersion(version1)
    v2 = StrictVersion(version2)
    if v1 > v2:
        return 1
    elif v1 < v2:
        return -1
    else:
        return 0


if __name__ == "__main__":
    import time
    time_format = '%Y-%m-%d %H:%M:%S'
    print(GetBeforeDay(time.strftime(time_format, time.localtime()), 30))
