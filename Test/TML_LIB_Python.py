# -*- coding: utf-8 -*-
import ctypes
import _ctypes
import os

from .defines import *


_TML_LIB_Python = _PCAN_BASIC = _TML_COMM = None


def create():
    global _TML_LIB_Python, _PCAN_BASIC, _TML_COMM
    if _TML_LIB_Python:
        return

    _TML_COMM = ctypes.CDLL(os.path.join("/usr/lib", 'libtmlcomm.so'))
    _TML_LIB_Python = ctypes.CDLL(os.path.join("/usr/lib", 'libTML_lib.so'))


def destroy():
    global _TML_LIB_Python
    if not _TML_LIB_Python:
        return

    _ctypes.dlclose(_TML_LIB_Python._handle)
    _ctypes.dlclose(_TML_COMM._handle)

    _TML_LIB_Python = None


def toLPCSTR(msg):
    return bytes(msg, encoding="utf8")


# ****************************************************************************
# Callback function used by client application for handling unsolicited
# messages which this driver receives in unexpected places
# ****************************************************************************

# /*******************************************************************************************
#  Function: Returns a text related to the last occurred error when one of the library functions
#            was called.
#  Input arguments:
# 	-
#  Output arguments:
# 	return: A text related to the last occurred error
# *******************************************************************************************/
def TS_GetLastErrorText():
    get_last_error_text = _TML_LIB_Python.TS_GetLastErrorText
    get_last_error_text.restype = LPCSTR
    return get_last_error_text().decode()


# /*******************************************************************/
# /*******************Parametrization*********************************/
# /*******************************************************************/

# /*******************************************************************************************
#  Function: Load setup information from a zip archive or a directory containing setup.cfg and variables.cfg files.
#  Input arguments:
# 	setupPath:		path to the zip archive or directory that contains setup.cfg and variables.cfg of the given setup
#  Output arguments:
# 	return:		>=0 index of the loaded setup; -1 if error
# *******************************************************************************************/
def TS_LoadSetup(setup_path):
    load_setup = _TML_LIB_Python.TS_LoadSetup
    load_setup.argtypes = [LPCSTR]
    load_setup.restype = INT
    return load_setup(toLPCSTR(setup_path))


# /*******************************************************************/
# /******************* Communication channels ************************/
# /*******************************************************************/

# /*******************************************************************************************
#  Function: Open a communication channel.
#  Input arguments:
# 	pszDevName:	communication device name
# 			RS232, RS485 and CHANNEL_LAWICEL_USBCAN: COM port number or COM port name
# 			("1","2","3"... -> "COM1", "COM2", "COM3"...)
# 			CHANNEL_IXXAT_CAN: "1" .. "4"
# 			CHANNEL_SYS_TEC_USBCAN and CHANNEL_ESD_CAN: "0" .. "10"
# 			CHANNEL_PEAK_SYS_PCAN_PCI: "1" or "2"
# 			CHANNEL_LAWICEL_USBCAN: "" for the first device found or the serial number of the device
# 			CHANNEL_XPORT_IP: "IP" or "hostname"
# 	btType: channel type (CHANNEL_*) with an optional protocol (PROTOCOL_*, default is PROTOCOL_TMLCAN)
# 	nHostID: Is the address of your PC computer. A value between 1 and 255
# 			For RS232: axis ID of the drive connected to the PC serial port (usually 255)
# 			For RS485 or CAN devices: must be an unused axis ID! It is the address of your PC computer on
# 						the RS485 network.
# 			For XPORT: "IP:port"
# 	BaudRate:	Baud rate
# 			serial ports: 9600, 19200, 38400, 56000 or 115200
# 			CAN devices: 125000, 250000, 500000, 800000 (not supported by ESD drivers) or 1000000
#  Output arguments:
# 	return:		channel's file descriptor or -1 if error
# *******************************************************************************************/
def TS_OpenChannel(psz_dev_name, bt_type, host_id, baudrate):
    open_channel = _TML_LIB_Python.TS_OpenChannel
    open_channel.argtypes = [LPCSTR, BYTE, BYTE, DWORD]
    open_channel.restype = INT
    return open_channel(toLPCSTR(psz_dev_name), bt_type, host_id, baudrate)


# /*******************************************************************************************
#  Function: Select active communication channel. If you use only one channel there is no need to call this function.
#  Input arguments:
# 	fd: channel file descriptor (-1 means selected communication channel)
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SelectChannel(fd):
    select_channel = _TML_LIB_Python.TS_SelectChannel
    select_channel.argtypes = [INT]
    select_channel.restype = BOOL
    return select_channel(fd)


# /*******************************************************************************************
#  Function: Close the communication channel.
#  Input arguments:
#   fd: channel file descriptor (-1 means selected communication channel)
# *******************************************************************************************/
def TS_CloseChannel(fd):
    close_channel = _TML_LIB_Python.TS_CloseChannel
    close_channel.argtypes = [ctypes.c_int]
    close_channel(fd)


# /*******************************************************************/
# /*******************Drive Administration ***************************/
# /*******************************************************************/
# /*******************************************************************************************
#  Function: Select setup configuration for the drive with axis ID.
#  Input arguments:
# 	axisID:		axis ID. It must be a value between 1 and 255;
# 	idxSetup:	Index of previously loaded setup,
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetupAxis(axis_id, idx_setup):
    setup_axis = _TML_LIB_Python.TS_SetupAxis
    setup_axis.argtypes = [BYTE, INT]
    setup_axis.restype = BOOL
    return setup_axis(axis_id, idx_setup)


# /*******************************************************************************************
#  Function: Selects the active axis.
#  Input arguments:
# 	axisID:		The ID of the axis to become the active one. It must be a value between 1 and 255;
# 					For RS485/CAN communication, this value must be different than nHostID parameter
# 					defined at TS_OpenChannel function call.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SelectAxis(axis_id):
    select_axis = _TML_LIB_Python.TS_SelectAxis
    select_axis.argtypes = [BYTE]
    select_axis.restype = BOOL
    return select_axis(axis_id)


# /*******************************************************************************************
#  Function: Select setup configuration for the drives within group.
#  Input arguments:
# 	groupID:		group ID. It must be a value between 1 and 8;
# 	idxSetup:		Index of previously loaded setup,
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetupGroup(group_id, idx_setup):
    setup_group = _TML_LIB_Python.TS_SetupGroup
    setup_group.argtypes = [BYTE, INT]
    setup_group.restype = BOOL
    return setup_group(group_id, idx_setup)


# /*******************************************************************************************
#  Function: Selects the active group.
#  Input arguments:
# 	groupID:		The ID of the group of axes to become the active ones. It must be a value
# 					between 1 and 8.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SelectGroup(group_id):
    select_group = _TML_LIB_Python.TS_SelectGroup
    select_group.argtypes = [BYTE]
    select_group.restype = BOOL
    return select_group(group_id)


# /*******************************************************************************************
#  Function: Select setup configuration for all drives on the active channel.
#  Input arguments:
# 	idxSetup:		Index of previously loaded setup,
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetupBroadcast(idxSetup):
    setup_broadcast = _TML_LIB_Python.TS_SetupBroadcast
    setup_broadcast.argtypes = [INT]
    setup_broadcast.restype = BOOL
    return setup_broadcast(idxSetup)


# /*******************************************************************************************
#  Function: Selects all axis on the active channel.
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SelectBroadcast():
    select_broadcast = _TML_LIB_Python.TS_SelectBroadcast
    select_broadcast.restype = BOOL
    return select_broadcast()


# /*******************************************************************************************
#  Function: Resets selected drives.
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_Reset():
    reset = _TML_LIB_Python.TS_Reset
    reset.restype = BOOL
    return reset()


# /*******************************************************************************************
#  Function: This function clears most of the errors bits from Motion Error Register (MER).
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_ResetFault():
    reset_fault = _TML_LIB_Python.TS_ResetFault
    reset_fault.restype = BOOL
    return reset_fault()


# /*******************************************************************************************
#  Function: Controls the power stage (ON/OFF).
#  Input arguments:
# 	Enable:		TRUE -> Power ON the drive; FALSE -> Power OFF the drive
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_Power(enable):
    power = _TML_LIB_Python.TS_Power
    power.argtypes = [BOOL]
    power.restype = BOOL
    return power(enable)


# /*******************************************************************************************
#  Function: Returns drive status information.
#  Input arguments:
# 	SelIndex:
# 		REG_MCR -> read Motion Control Register
# 		REG_MSR -> read Motion Status Register
# 		REG_ISR -> read Interrupt Status Register
# 		REG_SRL -> read Status Register Low
# 		REG_SRH -> read Status Register High
# 		REG_MER -> read Motion Error Register
# 		REG_DER -> read Detailed Error Register
#  Output arguments:
# 	Status:	drive status information (value of the selected register)
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_ReadStatus(sel_index):
    read_status = _TML_LIB_Python.TS_ReadStatus
    read_status.argtypes = [SHORT, POINTER]
    read_status.restype = BOOL
    value = ctypes.pointer(WORD())
    result = read_status(sel_index, value)
    return result, value.contents.value


# /*******************************************************************************************
#  Function: Saves actual values of all the parameters from the drive/motor working memory into
#            the EEPROM setup table.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_Save():
    save = _TML_LIB_Python.TS_Save
    save.restype = BOOL
    return save()


# /*******************************************************************************************
#  Function: Update the motion mode immediately.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_UpdateImmediate():
    update_immediate = _TML_LIB_Python.TS_UpdateImmediate
    update_immediate.restype = BOOL
    return update_immediate()


# /*******************************************************************************************
#  Function: Update the motion mode on next event occurence.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_UpdateOnEvent():
    update_on_event = _TML_LIB_Python.TS_UpdateOnEvent
    update_on_event.restype = BOOL
    return update_on_event()


# /*******************************************************************************************
#  Function: Set actual position value.
#  Input arguments:
# 	PosValue:	Value at which the position is set
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetPosition(pos_value):  # TODO WIN32
    set_position = _TML_LIB_Python.TS_SetPosition
    set_position.argtypes = [LONG]
    set_position.restype = BOOL
    return set_position(pos_value)


# /*******************************************************************************************
#  Function: Set actual current value.
#  Input arguments:
# 	CrtValue:	Value at which the motor current is set
# 					REMARK: this command can be used only for step motor drives
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetCurrent(crt_value):  # TODO WIN32
    set_current = _TML_LIB_Python.TS_SetCurrent
    set_current.argtypes = [SHORT]
    set_current.restype = BOOL
    return set_current(crt_value)


# /*******************************************************************************************
#  Function: Set the target position value equal to the actual position value.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetTargetPositionToActual():
    set_target_position_to_actual = _TML_LIB_Python.TS_SetTargetPositionToActual
    set_target_position_to_actual.restype = BOOL
    return set_target_position_to_actual()


# /*******************************************************************************************
#  Function: Returns the variable address. The address is read from setup file
#  Input arguments:
# 	pszName:	Variable name
#  Output arguments:
# 	address:	Variable address
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetVariableAddress(psz_name):
    get_variable_address = _TML_LIB_Python.TS_GetVariableAddress
    get_variable_address.argtypes = [LPCSTR, POINTER]
    get_variable_address.restype = BOOL
    value = ctypes.pointer(WORD())
    result = get_variable_address(toLPCSTR(psz_name), value)
    return result, value.contents.value


# /*******************************************************************************************
#  Function: Writes an integer type variable to the drive.
#  Input arguments:
# 	pszName:	Name of the variable
# 	value:	Variable value
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetIntVariable(psz_name, value):  # TODO WIN32
    set_int_variable = _TML_LIB_Python.TS_SetIntVariable
    set_int_variable.argtypes = [LPCSTR, SHORT]
    set_int_variable.restype = BOOL
    return set_int_variable(toLPCSTR(psz_name), value)


# /*******************************************************************************************
#  Function: Reads an integer type variable from the drive.
#  Input arguments:
# 	pszName:	Name of the variable
#  Output arguments:
# 	value:	Variable value
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetIntVariable(psz_name):
    get_int_variable = _TML_LIB_Python.TS_GetIntVariable
    get_int_variable.argtypes = [LPCSTR, POINTER]
    get_int_variable.restype = BOOL
    value = ctypes.pointer(SHORT())
    result = get_int_variable(psz_name, value)
    return result, value.contents.value


# /*******************************************************************************************
#  Function: Writes a long integer type variable to the drive.
#  Input arguments:
# 	pszName:	Name of the variable
# 	value:	Variable value
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetLongVariable(psz_name, value):  # TODO WIN32
    set_long_variable = _TML_LIB_Python.TS_SetLongVariable
    set_long_variable.argtypes = [LPCSTR, LONG]
    set_long_variable.restype = BOOL
    return set_long_variable(toLPCSTR(psz_name), value)


# /*******************************************************************************************
#  Function: Reads a long integer type variable from the drive.
#  Input arguments:
# 	pszName:	Name of the variable
#  Output arguments:
# 	value:	Variable value
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetLongVariable(psz_name):  # TODO WIN32
    get_long_variable = _TML_LIB_Python.TS_GetLongVariable
    get_long_variable.argtypes = [LPCSTR, POINTER]
    get_long_variable.restype = BOOL
    value = ctypes.pointer(LONG())
    result = get_long_variable(toLPCSTR(psz_name), value)
    return result, value.contents.value


# /*******************************************************************************************
#  Function: Writes a fixed point type variable to the drive.
#  Input arguments:
# 	pszName:	Name of the variable
# 	value:	Variable value
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetFixedVariable(psz_name, value):
    set_fixed_variable = _TML_LIB_Python.TS_SetFixedVariable
    set_fixed_variable.argtypes = [LPCSTR, DOUBLE]
    set_fixed_variable.restype = BOOL
    return set_fixed_variable(toLPCSTR(psz_name), value)


# /*******************************************************************************************
#  Function: Reads a fixed point type variable from the drive.
#  Input arguments:
# 	pszName:	Name of the variable
#  Output arguments:
# 	value:	Variable value
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetFixedVariable(psz_name):
    GetFixedVariable = _TML_LIB_Python.TS_GetFixedVariable
    GetFixedVariable.argtypes = [LPCSTR, POINTER]
    GetFixedVariable.restype = BOOL
    value = ctypes.pointer(DOUBLE())
    result = GetFixedVariable(toLPCSTR(psz_name), value)
    return result, value.contents.value


# /*******************************************************************************************
#  Function: Download a data buffer to the drive's memory.
#  Input arguments:
# 	address:	Start address where to download the data buffer
# 	arrayValues:	Buffer containing the data to be downloaded
# 	nSize: the number of words to download
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetBuffer(address, size):
    set_buffer = _TML_LIB_Python.TS_SetBuffer
    set_buffer.argtypes = [LPCSTR, POINTER, WORD]
    set_buffer.restype = BOOL
    value = ctypes.pointer(WORD())
    result = set_buffer(toLPCSTR(address), value, size)
    return result, value.contens.value


# /*******************************************************************************************
#  Function: Upload a data buffer from the drive (get it from motion chip's memory).
#  Input arguments:
# 	address:	Start address where from to upload the data buffer
# 	arrayValues:	Buffer address where the uploaded data will be stored
# 	nSize: the number of words to upload
#  Output arguments:
# 	arrayValues:	the uploaded data
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetBuffer(address, size):
    get_buffer = _TML_LIB_Python.TS_GetBuffer
    get_buffer.argtypes = [LPCSTR, POINTER, WORD]
    get_buffer.restype = BOOL
    value = ctypes.pointer(WORD())
    result = get_buffer(toLPCSTR(address), value, size)
    return result, value.contents.value


# /*******************************************************************/
# /*******************MOTION functions********************************/
# /*******************************************************************/
# /*******************************************************************************************
#  Function: Move Absolute with trapezoidal speed profile. This function allows you to program a position profile
#            with a trapezoidal shape of the speed.
#  Input arguments:
# 	AbsPosition: 	Absolute position reference value
# 	Speed: 		Slew speed; if 0, use previously defined value
# 	Acceleration: 	Acceleration  decceleration; if 0, use previously defined value
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	ReferenceBase:
# 		FROM_MEASURE -> the position reference starts from the actual measured position value
# 		FROM_REFERENCE -> the position reference starts from the actual reference position value
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_MoveAbsolute(abs_position, speed, acceleration, move_moment, reference_base):  # TODO WIN32
    move_absolute = _TML_LIB_Python.TS_MoveAbsolute
    move_absolute.argtypes = [LONG, DOUBLE, DOUBLE, SHORT, SHORT]
    move_absolute.restype = BOOL
    return move_absolute(abs_position, speed, acceleration, move_moment, reference_base)


# /*******************************************************************************************
#  Function: Move Relative with trapezoidal speed profile. This function allows you to program a position profile
#            with a trapezoidal shape of the speed.
#  Input arguments:
# 	RelPosition: 	Relative position reference value
# 	Speed: 		Slew speed; if 0, use previously defined value
# 	Acceleration: 	Acceleration  decceleration; if 0, use previously defined value
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	IsAdditive:
# 		TRUE -> Add the position increment to the position to reach set by the previous motion command
# 		FALSE -> No position increment is added to the target position
# 	ReferenceBase:
# 		FROM_MEASURE -> the position reference starts from the actual measured position value
# 		FROM_REFERENCE -> the position reference starts from the actual reference position value
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_MoveRelative(rel_position, speed, acceleration, is_additive, move_moment, reference_base):
    move_relative = _TML_LIB_Python.TS_MoveRelative
    move_relative.argtypes = [LONG, DOUBLE, DOUBLE, BOOL, SHORT, SHORT]
    move_relative.restype = BOOL
    return move_relative(rel_position, speed, acceleration, is_additive, move_moment, reference_base)


# /*******************************************************************************************
#  Function: Move at a given speed, with acceleration profile.
#  Input arguments:
# 	Speed: 		Jogging speed
# 	Acceleration: 	Acceleration  decceleration; if 0, use previously defined value
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	ReferenceBase:
# 		FROM_MEASURE -> the position reference starts from the actual measured position value
# 		FROM_REFERENCE -> the position reference starts from the actual reference position value
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_MoveVelocity(speed, acceleration, move_moment, reference_base):
    move_velocity = _TML_LIB_Python.TS_MoveVelocity
    move_velocity.argtypes = [DOUBLE, DOUBLE, SHORT, SHORT]
    move_velocity.restype = BOOL
    return move_velocity(speed, acceleration, move_moment, reference_base)


# /*******************************************************************************************
#  Function: Set Motion type as using an analogue external reference.
#  Input arguments:
# 	ReferenceType:
# 		REFERENCE_POSITION -> external position reference
# 		REFERENCE_SPEED -> external speed reference
# 		REFERENCE_TORQUE -> external torque reference
# 		REFERENCE_VOLTAGE -> external voltage reference
# 	UpdateFast:
# 		TRUE -> generate the torque reference in the fast control loop
# 		FALSE -> generate the torque reference in the slow control loop
# 	LimitVariation:
# 		NO_VARIATION (0) -> the external reference is limited at the value set in the Drive Setup
# 		A value which can be an acceleration or speed in function of the reference type.
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetAnalogueMoveExternal(reference_type, update_fast, limit_variation, move_moment):
    set_analogue_move_external = _TML_LIB_Python.TS_SetAnalogueMoveExternal
    set_analogue_move_external.argtypes = [SHORT, DOUBLE, SHORT]
    set_analogue_move_external.restype = BOOL
    return set_analogue_move_external(reference_type, update_fast, limit_variation, move_moment)


# /*******************************************************************************************
#  Function: Set Motion type as using a digital external reference. This function is used only for Positioning.
#  Input arguments:
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	LimitVariation:
# 		NO_VARIATION (0) -> the external reference is limited at the value set in the Drive Setup
# 		A value which can be an acceleration or speed in function of the reference type.
# 	SetGearRatio: Set the gear parameters; if TRUE, following parameters are needed
# 	Denumerator: Gear master ratio
# 	Numerator: Gear slave ratio
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetDigitalMoveExternal(set_gear_ratio=0, denominator=1, numerator=1,
                              limit_variation=0, move_moment=1):
    set_digital_move_external = _TML_LIB_Python.TS_SetDigitalMoveExternal
    set_digital_move_external.argtypes = [BOOL, SHORT, SHORT, DOUBLE, SHORT]
    set_digital_move_external.restype = BOOL
    return set_digital_move_external(set_gear_ratio, denominator, numerator, limit_variation, move_moment)


# /*******************************************************************************************
#  Function: Set Motion type as using an analogue external reference.
#  Input arguments:
# 	ReferenceType:
# 		REFERENCE_POSITION -> external position reference
# 		REFERENCE_SPEED -> external speed reference
# 		REFERENCE_TORQUE -> external torque reference
# 		REFERENCE_VOLTAGE -> external voltage reference
# 	LimitVariation:
# 		NO_VARIATION (0) -> the external reference is limited at the value set in the Drive Setup
# 		A value which can be an acceleration or speed in function of the reference type.
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	InitialValue: If non zero, set initial value of EREF
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetOnlineMoveExternal(reference_type, limit_variation=0, initial_value=0, move_moment=1):
    set_online_move_external = _TML_LIB_Python.TS_SetOnlineMoveExternal
    set_online_move_external.argtypes = [SHORT, DOUBLE, DOUBLE, SHORT]
    set_online_move_external.restype = BOOL
    return set_online_move_external(reference_type, limit_variation, initial_value, move_moment)


# /*******************************************************************************************
#  Function: Use voltage test mode.
#  Input arguments:
# 	MaxVoltage:	Maximum test voltage value
# 	IncrVoltage:	Voltage increment on each slow sampling period
# 	Theta0:		Initial value of electrical angle value
# 			Remark: used only for AC motors; set to 0 otherwise
# 	Dtheta:		Electric angle increment on each slow sampling period
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_VoltageTestMode(max_voltage, incr_voltage, theta0, dtheta, move_moment):
    voltage_test_mode = _TML_LIB_Python.TS_VoltageTestMode
    voltage_test_mode.argtypes = [SHORT, SHORT, SHORT, SHORT, SHORT]
    voltage_test_mode.restype = BOOL
    return voltage_test_mode(max_voltage, incr_voltage, theta0, dtheta, move_moment)


# /*******************************************************************************************
#  Function: Use torque test mode.
#  Input arguments:
# 	MaxTorque:	Maximum test torque value
# 	IncrTorque:	Torque increment on each slow sampling period
# 	Theta0:		Initial value of electrical angle value
# 			Remark: used only for AC motors; set to 0 otherwise
# 	Dtheta:		Electric angle increment on each slow sampling period
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_TorqueTestMode(max_torque, incr_torque, theta0, dtheta, move_moment):
    torque_test_mode = _TML_LIB_Python.TS_TorqueTestMode
    torque_test_mode.argtypes = [SHORT, SHORT, SHORT, SHORT, SHORT]
    torque_test_mode.restype = BOOL
    return torque_test_mode(max_torque, incr_torque, theta0, dtheta, move_moment)


# /*******************************************************************************************
#  Function: Setup master parameters in gearing mode.
#  Input arguments:
# 	Group
# 		TRUE -> set slave group ID with value;
# 		FALSE-> set slave axis ID with SlaveID value;
# 	SlaveID:	Axis ID in the case that Group is FALSE or a Group ID when Group is TRUE
# 	ReferenceBase:
# 		FROM_MEASURE -> send position feedback
# 		FROM_REFERENCE -> send position reference
# 	Enable:		TRUE -> enable gearing operation; FALSE -> disable gearing operation
# 	SetSlavePos:	TRUE -> initialize slave(s) with master position
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetGearingMaster(group, slave_id, reference_base, enable, set_slave_pos, move_moment):
    set_gearing_master = _TML_LIB_Python.TS_SetGearingMaster
    set_gearing_master.argtypes = [BOOL, BYTE, SHORT, BOOL, BOOL, SHORT]
    set_gearing_master.restype = BOOL
    return set_gearing_master(group, slave_id, reference_base, enable, set_slave_pos, move_moment)


# /*******************************************************************************************
#  Function: Setup slave parameters in gearing mode.
#  Input arguments:
# 	Denominator:	Master gear ratio value
# 	Numerator:	Slave gear ratio value
# 	ReferenceBase:
# 		FROM_MEASURE -> the position reference starts from the actual measured position value
# 		FROM_REFERENCE -> the position reference starts from the actual reference position value
# 	EnableSlave:
# 		SLAVE_NONE -> do not enable slave operation
# 		SLAVE_COMMUNICATION_CHANNEL -> enable operation got via a communication channel
# 		SLAVE_2ND_ENCODER -> enable operation read from 2nd encoder or P&D inputs
# 	LimitVariation:
# 		NO_VARIATION (0) -> the external reference is limited at the value set in the Drive Setup
# 		A value which can be an acceleration or speed in function of the reference type.
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetGearingSlave(denominator, numerator, reference_base, enable_slave, limit_variation, move_moment):
    set_gearing_slave = _TML_LIB_Python.TS_SetGearingSlave
    set_gearing_slave.argtypes = [SHORT, SHORT, SHORT, SHORT, DOUBLE, SHORT]
    set_gearing_slave.restype = ctypes.c_bool
    return set_gearing_slave(denominator, numerator, reference_base, enable_slave, limit_variation, move_moment)


# /*******************************************************************************************
#  Function: enable or disable the superposition of the electronic gearing mode with a second
# 			motion mode
#  Input arguments:
# 	Enable:	if 0, disable the Superposition mode
# 			if 1, enable the Superposition mode
# 	Update:	if 0, doesn't send UPD command to the drive, in order to take into account the
# 			Superposition mode
# 			if 1, sends UPD command to the drive, in order to take into account the
# 			Superposition mode
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_MotionSuperposition(enable, update):
    motion_superposition = _TML_LIB_Python.TS_MotionSuperposition
    motion_superposition.argtypes = [SHORT, SHORT]
    motion_superposition.restype = BOOL
    return motion_superposition(enable, update)


# /*******************************************************************************************
#  Function: Setup master parameters in camming mode.
#  Input arguments:
# 	Group
# 		TRUE -> set slave group ID with (SlaveID + 256) value;
# 		FALSE-> set slave axis ID with SlaveID value;
# 	SlaveID:	Axis ID in case Group is FALSE, or group mask otherwise (0 means broadcast)
# 	ReferenceBase:
# 		FROM_MEASURE -> send position feedback
# 		FROM_REFERENCE -> send position reference
# 	Enable:		TRUE -> enable camming operation; FALSE -> disable camming operation
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetCammingMaster(group, slave_id, reference_base, enable, move_moment):
    set_camming_master = _TML_LIB_Python.TS_SetCammingMaster
    set_camming_master.argtypes = [BOOL, BYTE, SHORT, BOOL, SHORT]
    set_camming_master.restype = BOOL
    return set_camming_master(group, slave_id, reference_base, enable, move_moment)


# /*******************************************************************************************
#  Function: Download a CAM file to the drive, at a specified address.
#  Input arguments:
# 	pszCamFile: the name of the file containing the CAM information
# 	wLoadAddress: memory address where the CAM is loaded
# 	wRunAddress: memory where the actual CAM table is transfered and executed at run time
#  Output arguments:
# 	wNextLoadAddr: memory address available for the next CAM file; if 0 there is no memory left
# 	wNextRunAddress: memory where the next CAM table is transfered and executed at run time;
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_CamDownload(psz_cam_file, load_address, run_address):
    cam_download = _TML_LIB_Python.TS_CamInitialization
    cam_download.argtypes = [LPCSTR, WORD, WORD, POINTER, POINTER]
    cam_download.restype = BOOL
    wNextLoadAddr = ctypes.pointer(WORD())
    wNexRunAddr = ctypes.pointer(WORD())
    result = cam_download(psz_cam_file, load_address, run_address)
    return result, wNextLoadAddr.contents.value, wNexRunAddr.contens.value


# /*******************************************************************************************
#  Function:	Copies a CAM file from E2ROM to RAM memory.
#  You should not use this if you download CAMs directly to RAM memory
# 				(load address == run address)
#  Input arguments:
# 	LoadAddress: memory address in E2ROM where the CAM is already loaded
#  	RunAddress: memory address in RAM where the CAM is copied.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_CamInitialization(load_address, run_address):
    cam_initialization = _TML_LIB_Python.TS_CamInitialization
    cam_initialization.argtypes = [WORD, WORD]
    cam_initialization.restype = BOOL
    return cam_initialization(load_address, run_address)


# /*******************************************************************************************
#  Function: Setup slave parameters in relative camming mode.
#  Input arguments:
# 	RunAddress: memory addresses where the CAM is executed at run time.
# 	If any of them is 0 it means that no start address is set
# 	ReferenceBase:
# 		FROM_MEASURE -> the position reference starts from the actual measured position value
# 		FROM_REFERENCE -> the position reference starts from the actual reference position value
# 	EnableSlave:
# 		SLAVE_NONE -> do not enable slave operation
# 		SLAVE_COMMUNICATION_CHANNEL -> enable operation got via a communication channel
# 		SLAVE_2ND_ENCODER -> enable operation read from 2nd encoder or P&D inputs
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	nOffsetFromMaster, nMultInputFactor, nMultOutputFactor: if non-zero, set the correspondent parameter
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetCammingSlaveRelative(run_address, reference_base, enable_slave, move_moment,
                               offset_from_master, mult_input_factor, mult_output_factor):  # TODO WIN32
    set_camming_slave_relative = _TML_LIB_Python.TS_SetCammingSlaveRelative
    set_camming_slave_relative.argtypes = [WORD, SHORT, SHORT, SHORT, LONG, DOUBLE, DOUBLE]
    set_camming_slave_relative.restype = BOOL
    return set_camming_slave_relative(run_address, reference_base, enable_slave, move_moment,
                                      offset_from_master, mult_input_factor, mult_output_factor)


# /*******************************************************************************************
#  Function: Setup slave parameters in absolute camming mode.
#  Input arguments:
# 	RunAddress: memory addresses where the CAM is executed at run time.
# 	If any of them is 0 it means that no start address is set
# 	LimitVariation:
# 		NO_VARIATION (0) -> no limitation on speed value at the value set in the Drive Setup
# 		A value which can be an acceleration or speed in function of the reference type.
# 	ReferenceBase:
# 		FROM_MEASURE -> the position reference starts from the actual measured position value
# 		FROM_REFERENCE -> the position reference starts from the actual reference position value
# 	EnableSlave:
# 		SLAVE_NONE -> do not enable slave operation
# 		SLAVE_COMMUNICATION_CHANNEL -> enable operation got via a communication channel
# 		SLAVE_2ND_ENCODER -> enable operation read from 2nd encoder or P&D inputs
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	nOffsetFromMaster, nMultInputFactor, nMultOutputFactor: if non-zero, set the correspondent parameter
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetCammingSlaveAbsolute(run_address, limit_variation, reference_base, enable_slave,
                               move_moment, offset_from_master, mult_input_factor, mult_output_factor):  # TODO WIN32
    set_camming_slave_absolute = _TML_LIB_Python.TS_SetCammingSlaveAbsolute
    set_camming_slave_absolute.argtypes = [WORD, DOUBLE, SHORT, SHORT, SHORT, LONG, DOUBLE, DOUBLE]
    set_camming_slave_absolute.restype = BOOL
    return set_camming_slave_absolute(run_address, limit_variation, reference_base, enable_slave,
                                      move_moment, offset_from_master, mult_input_factor, mult_output_factor)


# /*******************************************************************************************
#  Function: Setup the resolution for the master encoder connected on the second encoder input of the drive.
#  Input arguments:
# 	MasterResolution:
# 		FULL_RANGE (0) -> select this option if the master position is not cyclic.
# 		(e.g. the resolution is equal with the whole
# 								32-bit range of position)
# 		Value that reprezents the number of lines of the 2nd master encoder
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetMasterResolution(master_resolution):  # TODO WIN32
    set_master_resolution = _TML_LIB_Python.TS_SetMasterResolution
    set_master_resolution.argtypes = [LONG]
    set_master_resolution.restype = BOOL
    return set_master_resolution(master_resolution)


# /*******************************************************************************************
#  Function: Setup drives to send synchronization messages.
#  Input arguments:
# 	Period: the time period between 2 sends
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SendSynchronization(period):  # TODO WIN32
    send_synchronization = _TML_LIB_Python.TS_SendSynchronization
    send_synchronization.argtypes = [LONG]
    send_synchronization.restype = BOOL
    return send_synchronization(period)


# /*******************************************************************************************
#  Function: Stop the motion.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_Stop():
    stop = _TML_LIB_Python.TS_Stop
    stop.restype = BOOL
    return stop()


# /*******************************************************************************************
#  Function: Set the deceleration rate used for QuickStop or SCurve positioning profile.
#  Input Argumernts:
#  	Deceleration: the value of the deceleration rate
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_QuickStopDecelerationRate(deceleration):
    quick_stop_deceleration_rate = _TML_LIB_Python.TS_QuickStopDecelerationRate
    quick_stop_deceleration_rate.argtypes = [LONG]
    quick_stop_deceleration_rate.restype = BOOL
    return quick_stop_deceleration_rate(deceleration)


# /*******************************************************************************************
#  Function: Sends a PVT point to the drive.
#  Input arguments:
#    Position:	drive position for the desired point
#    Velocity:	desired velocity of the drive at the point
#    Time:			amount of time for the segment
#    PVTCounter:	integrity counter for current PVT point
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SendPVTPoint(position, velocity, time, pvt_counter):  # TODO WIN32
    send_pvt_point = _TML_LIB_Python.TS_SendPVTPoint
    send_pvt_point.argtypes = [LONG, DOUBLE, UINT, SHORT]
    send_pvt_point.restype = BOOL
    return send_pvt_point(position, velocity, time, pvt_counter)


# /*******************************************************************************************
#  Function: Sends the first point from a series of PVT points and sets the PVT motion mode.
#  Input arguments:
#    Position:	drive position for the desired point
#    Velocity:	desired velocity of the drive at the point
#    Time:			amount of time for the segment
#    PVTCounter:	integrity counter for current PVT point
# 	PositionType: ABSOLUTE_POSITION or RELATIVE_POSITION
#    InitialPosition:	drive initial position at the start of an absolute PVT movement.
# 							It is taken into consideration only if an absolute movement is requested
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	ReferenceBase:
# 		FROM_MEASURE -> the position reference starts from the actual measured position value
# 		FROM_REFERENCE -> the position reference starts from the actual reference position value
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SendPVTFirstPoint(position, velocity, time, pvt_counter, position_type,
                         initial_position, move_moment, reference_base):  # TODO WIN32
    send_pvt_first_point = _TML_LIB_Python.TS_SendPVTFirstPoint
    send_pvt_first_point.argtypes = [LONG, DOUBLE, UINT, SHORT, SHORT, LONG, SHORT, SHORT]
    send_pvt_first_point.restype = BOOL
    return send_pvt_first_point(position, velocity, time, pvt_counter, position_type,
                                initial_position, move_moment, reference_base)


# /*******************************************************************************************
#  Function: For PVT motion mode parametrization and setup.
#  Input arguments:
#    ClearBuffer:	0 -> nothing
# 						1 -> clears the PVT buffer
#    IntegrityChecking:	0 -> PVT integrity counter checking is active (default)
# 								1 -> PVT integrity counter checking is inactive
#    ChangePVTCounter:	0 -> nothing
# 							1 -> drive internal PVT integrity counter is changed with the value specified PVTCounterValue
#    AbsolutePositionSource:	specifies the source for the initial position in case the PVT motion mode will be absolute
# 							0 -> initial position read from PVTPOS0
# 							1 -> initial position read from current value of target positio (TPOS)
#    ChangeLowLevel:		0 -> nothing
# 								1 -> the parameter for BufferLow signaling is changed with the value specified LowLevelValue
#    PVTCounterValue:	New value for the drive internal PVT integrity counter
#    LowLevelValue:		New value for the level of the BufferLow signal
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_PVTSetup(clear_buffer, integrity_checking, change_pvt_counter, absolute_position_source,
                change_low_level, pvt_counter_value, low_level_value):  # TODO WIN32
    pvt_setup = _TML_LIB_Python.TS_PVTSetup
    pvt_setup.argtypes = [SHORT, SHORT, SHORT, SHORT, SHORT, SHORT, SHORT]
    pvt_setup.restype = BOOL
    return pvt_setup(clear_buffer, integrity_checking, change_pvt_counter, absolute_position_source,
                     change_low_level, pvt_counter_value, low_level_value)


# /*******************************************************************************************
#  Function: Sends a PT point to the drive.
#  Input arguments:
#    Position:	drive position for the desired point
#    Time:		amount of time for the segment
#    PTCounter:	integrity counter for current PT point
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SendPTPoint(position, time, pvt_counter):  # TODO WIN32
    send_pt_point = _TML_LIB_Python.TS_SendPTPoint
    send_pt_point.argtypes = [LONG, UINT, SHORT]
    send_pt_point.restype = BOOL
    return send_pt_point(position, time, pvt_counter)


# /*******************************************************************************************
#  Function: Sends the first point from a series of PT points and sets the PT motion mode.
#  Input arguments:
# 	Position:	drive position for the desired point
# 	Time:		amount of time for the segment
# 	PTCounter:	integrity counter for current PT point
# 	PositionType: ABSOLUTE_POSITION or RELATIVE_POSITION
# 	InitialPosition:	drive initial position at the start of an absolute PT movement.
# 							It is taken into consideration only if an absolute movement is requested
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	ReferenceBase:
# 		FROM_MEASURE -> the position reference starts from the actual measured position value
# 		FROM_REFERENCE -> the position reference starts from the actual reference position value
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SendPTFirstPoint(position, time, pt_counter, position_type, initial_position, move_moment, reference_base):
    send_pt_first_point = _TML_LIB_Python.TS_SendPTFirstPoint
    send_pt_first_point.argtypes = [LONG, UINT, SHORT, SHORT, LONG, SHORT, SHORT]
    send_pt_first_point.restype = BOOL
    return send_pt_first_point(position, time, pt_counter, position_type,
                               initial_position, move_moment, reference_base)


# /*******************************************************************************************
#  Function: For PT motion mode parametrization and setup.
#  Input arguments:
#    ClearBuffer:	0 -> nothing
# 						1 -> clears the PT buffer
#    IntegrityChecking:	0 -> PT integrity counter checking is active (default)
# 						1 -> PT integrity counter checking is inactive
#    ChangePVTCounter:	0 -> nothing
# 						1 -> drive internal PT integrity counter is changed with the value specified PTCounterValue
#    AbsolutePositionSource:	specifies the source for the initial position in case the PT motion mode will be absolute
# 							0 -> initial position read from PVTPOS0
# 							1 -> initial position read from current value of target positio (TPOS)
#    ChangeLowLevel:		0 -> nothing
# 						1 -> the parameter for BufferLow signaling is changed with the value specified LowLevelValue
#    PTCounterValue:	New value for the drive internal PT integrity counter
#    LowLevelValue:		New value for the level of the BufferLow signal
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_PTSetup(clear_buffer, integrity_checking, change_pt_counter, absolute_position_source,
               change_low_level, pt_counter_value, low_level_value):
    pt_setup = _TML_LIB_Python.TS_PTSetup
    pt_setup.argtypes = [SHORT, SHORT, SHORT, SHORT, SHORT, SHORT, SHORT]
    pt_setup.restype = ctypes.c_bool
    return pt_setup(clear_buffer, integrity_checking, change_pt_counter, absolute_position_source,
                    change_low_level, pt_counter_value, low_level_value)


# /*******************************************************************************************
#  Function: For relative S-Curve motion mode.
#  Input arguments:
# 	RelPosition: 	Relative position reference value
# 	Speed: 		Slew speed
# 	Acceleration: 	Acceleration  decceleration
# 	JerkTime:	The time after the acceleration reaches the desired value.
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	DecelerationType:
# 		S_CURVE_SPEED_PROFILE -> s-curve speed profile
# 		TRAPEZOIDAL_SPEED_PROFILE -> trapezoidal speed profile
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_MoveSCurveRelative(rel_position, speed, acceleration, jerk_time, move_moment, deceleration_type):  # TODO WIN32
    move_scurve_relative = _TML_LIB_Python.TS_MoveSCurveRelative
    move_scurve_relative.argtypes = [LONG, DOUBLE, DOUBLE, LONG, SHORT, SHORT]
    move_scurve_relative.restype = BOOL
    return move_scurve_relative(rel_position, speed, acceleration, jerk_time, move_moment, deceleration_type)


# /*******************************************************************************************
#  Function: For absolute S-Curve motion mode.
#  Input arguments:
# 	AbsPosition: 	Absolute position reference value
# 	Speed: 		Slew speed
# 	Acceleration: 	Acceleration  decceleration
# 	JerkTime:	The time after wich the acceleration reaches the desired value.
# 	MoveMoment:
# 		UPDATE_NONE -> setup motion parameters, movement will start later (on an Update command)
# 		UPDATE_IMMEDIATE -> start moving immediate
# 		UPDATE_ON_EVENT -> start moving on event
# 	DecelerationType:
# 		S_CURVE_SPEED_PROFILE -> s-curve speed profile
# 		TRAPEZOIDAL_SPEED_PROFILE -> trapezoidal speed profile
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_MoveSCurveAbsolute(abs_position, speed, acceleration, jerk_time, move_moment, deceleration_type):  # TODO WIN32
    move_scurve_absolute = _TML_LIB_Python.TS_PTSetup
    move_scurve_absolute.argtypes = [LONG, DOUBLE, DOUBLE, LONG, SHORT, SHORT]
    move_scurve_absolute.restype = BOOL
    return move_scurve_absolute(abs_position, speed, acceleration, jerk_time, move_moment, deceleration_type)


# /*******************************************************************/
# /*******************EVENT-RELATED functions*************************/
# /*******************************************************************/
# /*******************************************************************************************
#  Function: Check if the actually active event occured.
#  Output arguments:
#  event: TRUE on event detected
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_CheckEvent():
    check_event = _TML_LIB_Python.TS_CheckEvent
    check_event.argtypes = [POINTER]
    check_event.restype = BOOL
    event = ctypes.pointer(BOOL())
    result = check_event(event)
    return result, event.contents.value


# /*******************************************************************************************
#  Function: Setup event when the motion is complete.
#  Input arguments:
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On motion complete, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnMotionComplete(wait_event, enable_stop):
    set_event_on_motion_complete = _TML_LIB_Python.TS_SetEventOnMotionComplete
    set_event_on_motion_complete.argtypes = [BOOL, BOOL]
    set_event_on_motion_complete.restype = BOOL
    return set_event_on_motion_complete(wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when motor position is over/under imposed value.
#  Input arguments:
# 	PositionType: ABSOLUTE_POSITION or RELATIVE_POSITION
# 	Position:	Position value to be reached
# 	Over:		TRUE -> Look for position over; FALSE -> Look for position below
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnMotorPosition(position_type, position, over, wait_event, enable_stop):  # TODO WIN32
    set_event_on_motor_position = _TML_LIB_Python.TS_SetEventOnMotorPosition
    set_event_on_motor_position.argtypes = [SHORT, LONG, BOOL, BOOL, BOOL]
    set_event_on_motor_position.restype = BOOL
    return set_event_on_motor_position(position_type, position, over, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when load position is over/under imposed value.
#  Input arguments:
# 	PositionType: ABSOLUTE_POSITION or RELATIVE_POSITION
# 	Position:	Position value to be reached
# 	Over:		TRUE -> Look for position over; FALSE -> Look for position below
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnLoadPosition(position_type, position, over, wait_event, enable_stop):  # TODO WIN32
    set_event_on_load_position = _TML_LIB_Python.TS_SetEventOnLoadPosition
    set_event_on_load_position.argtypes = [SHORT, LONG, BOOL, BOOL, BOOL]
    set_event_on_load_position.restype = BOOL
    return set_event_on_load_position(position_type, position, over, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when motor speed is over/under imposed value.
#  Input arguments:
# 	Speed:		Speed value to be reached
# 	Over:		TRUE -> Look for speed over; FALSE -> Look for speed below
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnMotorSpeed(speed, over, wait_event, enable_stop):
    set_event_on_motor_speed = _TML_LIB_Python.TS_SetEventOnMotorSpeed
    set_event_on_motor_speed.argtypes = [DOUBLE, BOOL, BOOL, BOOL]
    set_event_on_motor_speed.restype = BOOL
    return set_event_on_motor_speed(speed, over, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when load speed is over/under imposed value.
#  Input arguments:
# 	Speed:		Speed value to be reached
# 	Over:		TRUE -> Look for speed over; FALSE -> Look for speed below
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnLoadSpeed(speed, over, wait_event, enable_stop):
    set_event_on_load_speed = _TML_LIB_Python.TS_SetEventOnLoadSpeed
    set_event_on_load_speed.argtypes = [DOUBLE, BOOL, BOOL, BOOL]
    set_event_on_load_speed.restype = BOOL
    return set_event_on_load_speed(speed, over, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event after a time interval.
#  Input arguments:
# 	Time:		Time after which the event will be set
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnTime(time, wait_event, enable_stop):
    set_event_on_time = _TML_LIB_Python.TS_SetEventOnTime
    set_event_on_time.argtypes = [WORD, BOOL, BOOL]
    set_event_on_time.restype = BOOL
    return set_event_on_time(time, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when position reference is over/under imposed value.
#  Input arguments:
# 	Position:	Position value to be reached
# 	Over:		TRUE -> Look for speed over; FALSE -> Look for speed below
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnPositionRef(position, over, wait_event, enable_stop):  # TODO WIN32
    set_event_on_position_ref = _TML_LIB_Python.TS_SetEventOnPositionRef
    set_event_on_position_ref.argtypes = [LONG, BOOL, BOOL, BOOL]
    set_event_on_position_ref.restype = BOOL
    return set_event_on_position_ref(position, over, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when speed reference is over/under imposed value.
#  Input arguments:
# 	Speed:		Speed value to be reached
# 	Over:		TRUE -> Look for speed over; FALSE -> Look for speed below
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnSpeedRef(speed, over, wait_event, enable_stop):
    set_event_on_speed_ref = _TML_LIB_Python.TS_SetEventOnSpeedRef
    set_event_on_speed_ref.argtypes = [DOUBLE, BOOL, BOOL, BOOL]
    set_event_on_speed_ref.restype = BOOL
    return set_event_on_speed_ref(speed, over, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when torque reference is over/under imposed value.
#  Input arguments:
# 	Torque:		Torque value to be reached
# 	Over:		TRUE -> Look for speed over; FALSE -> Look for speed below
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnTorqueRef(torque, over, wait_event, enable_stop):  # TODO WIN32
    set_event_on_torque_ref = _TML_LIB_Python.TS_SetEventOnTorqueRef
    set_event_on_torque_ref.argtypes = [INT, BOOL, BOOL, BOOL]
    set_event_on_torque_ref.restype = BOOL
    return set_event_on_torque_ref(torque, over, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when encoder index is triggered.
#  Input arguments:
# 	IndexType:	INDEX_1 or INDEX_2
# 	TransitionType:	TRANSITION_HIGH_TO_LOW or TRANSITION_LOW_TO_HIGH
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnEncoderIndex(index_type, transition_type, wait_event, enable_stop):
    set_event_on_encoder_index = _TML_LIB_Python.TS_SetEventOnEncoderIndex
    set_event_on_encoder_index.argtypes = [SHORT, SHORT, BOOL, BOOL]
    set_event_on_encoder_index.restype = BOOL
    return set_event_on_encoder_index(index_type, transition_type, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when selected limit switch is triggered.
#  Input arguments:
# 	LSWType:	LSW_NEGATIVE or LSW_POSITIVE
# 	TransitionType:	TRANSITION_HIGH_TO_LOW or TRANSITION_LOW_TO_HIGH
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:	TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnLimitSwitch(lsw_type, transition_type, wait_event, enable_stop):
    set_event_on_limit_switch = _TML_LIB_Python.TS_SetEventOnLimitSwitch
    set_event_on_limit_switch.argtypes = [SHORT, SHORT, BOOL, BOOL]
    set_event_on_limit_switch.restype = BOOL
    return set_event_on_limit_switch(lsw_type, transition_type, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when selected input port status is IOState.
#  Input arguments:
# 	InputPort:	Input port number
# 	IOState:	IO_LOW or IO_HIGH
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:		TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnDigitalInput(input_port, io_state, wait_event, enable_stop):
    set_event_on_digital_input = _TML_LIB_Python.TS_SetEventOnDigitalInput
    set_event_on_digital_input.argtypes = [BYTE, SHORT, BOOL, BOOL]
    set_event_on_digital_input.restype = BOOL
    return set_event_on_digital_input(input_port, io_state, wait_event, enable_stop)


# /*******************************************************************************************
#  Function: Setup event when selected input port status is IOState.
#  Input arguments:
# 	IOState:	IO_LOW or IO_HIGH
# 	WaitEvent:	TRUE -> Wait until event occurs; FALSE -> Continue
# 	EnableStop:		TRUE -> On event, stop the motion, FALSE -> Don't stop the motion
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetEventOnHomeInput(io_state, wait_event, enable_stop):
    set_event_on_home_input = _TML_LIB_Python.TS_SetEventOnHomeInput
    set_event_on_home_input.argtypes = [SHORT, BOOL, BOOL]
    set_event_on_home_input.restype = BOOL
    return set_event_on_home_input(io_state, wait_event, enable_stop)


# /*******************************************************************/
# /*******************INPUT / OUTPUT functions************************/
# /*******************************************************************/
# /*******************************************************************************************
#  Function: Setup IO port as input.
#  Input arguments:
# 	nIO:	Port number to be set as input
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetupInput(io):
    setup_input = _TML_LIB_Python.TS_SetupInput
    setup_input.argtypes = [BYTE]
    setup_input.restype = BOOL
    return setup_input(io)


# /*******************************************************************************************
#  Function: Get input port status.
#  Input arguments:
# 	nIO:	Input port number to be read
#  Output arguments:
# 	InValue:	the input port status value (0 or 1)
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetInput(io):
    get_input = _TML_LIB_Python.TS_GetInput
    get_input.argtypes = [BYTE, POINTER]
    get_input.restype = BOOL
    in_value = ctypes.pointer(DOUBLE())
    result = get_input(io, in_value)
    return result, in_value.contents.value


# /*******************************************************************************************
#  Function: Get home input port status.
#
#  Output arguments:
# 	InValue:	the input port status value (0 or 1)
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetHomeInput():
    get_home_input = _TML_LIB_Python.TS_GetHomeInput
    get_home_input.restype = POINTER
    get_home_input.restype = BOOL
    in_value = ctypes.pointer(BYTE())
    result = GetHomeInput(in_value)
    return result, in_value.contents.value


# /*******************************************************************************************
#  Function: Setup IO port as output.
#  Input arguments:
# 	nIO:	Port number to be set as output
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetupOutput(io):
    setup_output = _TML_LIB_Python.TS_SetupOutput
    setup_output.argtypes = [BYTE]
    setup_output.restype = BOOL
    return TS_SetupOutput(io)


# /*******************************************************************************************
#  Function: Set output port status.
#  Input arguments:
# 	nIO:	Output port number to be written
# 	OutValue:		Output port status value to be set (0 or 1)
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetOutput(io, out_value):
    set_output = _TML_LIB_Python.TS_SetOutput
    set_output.argtypes = [BYTE, BYTE]
    set_output.restype = BOOL
    return set_output(io, out_value)


# /*******************************************************************************************
#  Function:	Read multiple inputs.
#  Input arguments:
# 	pszVarName: temporary variable name used to read input status
#  Output arguments:
# 	Status:	value of multiple input status.
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetMultipleInputs(psz_var_name):
    get_multiple_inputs = _TML_LIB_Python.TS_GetMultipleInputs
    get_multiple_inputs.argtypes = [LPCSTR, POINTER]
    get_multiple_inputs.restype = BOOL
    status = ctypes.pointer(SHORT())
    result = get_multiple_inputs(toLPCSTR(psz_var_name), status)
    return result, status.contents.value


# /*******************************************************************************************
#  Function:	Set multiple outputs (for firmware versions FAxx).
# 	pszVarName: temporary variable name used to set output status
# 	Status: value to be set
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetMultipleOutputs(psz_var_name, status):
    set_multiple_outputs = _TML_LIB_Python.TS_SetMultipleOutputs
    set_multiple_outputs.argtypes = [LPCSTR, SHORT]
    set_multiple_outputs.restype = BOOL
    return set_multiple_outputs(toLPCSTR(psz_var_name), status)


# /*******************************************************************************************
#  Function:	Set multiple outputs (for firmware versions FBxx).
# 	SelectedPorts: port mask. Set bit n to 1 if you want to update the status of port n.
# 	Status: value to be set
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetMultipleOutputs2(selected_ports, status):
    set_multiple_outputs2 = _TML_LIB_Python.TS_SetMultipleOutputs2
    set_multiple_outputs2.argtypes = [SHORT, SHORT]
    set_multiple_outputs2.restype = BOOL
    return set_multiple_outputs2(selected_ports, status)


# /*******************************************************************/
# /*******************General use********************************/
# /*******************************************************************/
# /*******************************************************************************************
#  Function: Send status and error registers to host.
#  Input arguments:
# 	HostAddress:	axis ID of host
# 	StatusRegMask: bit mask for status register
# 	ErrorRegMask: bit mask for error register
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SendDataToHost(host_address, status_reg_mask, error_reg_mask):
    send_data_to_host = _TML_LIB_Python.TS_SendDataToHost
    send_data_to_host.argtypes = [BYTE, DWORD, WORD]
    send_data_to_host.restype = BOOL
    return send_data_to_host(host_address, status_reg_mask, error_reg_mask)


# /*******************************************************************************************
#  Function: Get checksum of a memory range.
# 		startAddress:	start memory address
# 		endAddress: end memory address
#  Output arguments:
# 		checksum: checksum (sum modulo 0xFFFF) of a memory range returned by the active drive/motor
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_OnlineChecksum(start_address, end_address):
    send_data_to_host = _TML_LIB_Python.TS_OnlineChecksum
    send_data_to_host.argtypes = [BYTE, DWORD, POINTER]
    send_data_to_host.restype = BOOL
    checksum = ctypes.pointer(WORD())
    value = send_data_to_host(start_address, end_address, checksum)
    return value, checksum.contents.value


# /*******************************************************************************************
#  Function: Download a COFF formatted file to the drive, and return the entry point of that file.
#  Input arguments:
# 	pszOutFile:	Path to the output TML object file
#  Output arguments:
# 	wEntryPoint: the entry point (start address) of the downloaded file
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_DownloadProgram(psz_out_file):
    download_program = _TML_LIB_Python.TS_DownloadProgram
    download_program.argtypes = [LPCSTR, POINTER]
    download_program.restype = BOOL
    entry_point = ctypes.pointer(WORD())
    value = download_program(psz_out_file, entry_point)
    return value, entry_point.contents.value


# /*******************************************************************************************
#  Function: Download a .sw file to the drive's E2PROM.
#  Input arguments:
# 	pszSwFile:	Path to the SW file generated from EasyMotion Studio/EasySetUp
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_DownloadSwFile(psz_sw_file):
    download_sw_file = _TML_LIB_Python.TS_DownloadSwFile
    download_sw_file.argtypes = [LPCSTR]
    download_sw_file.restype = BOOL
    return download_sw_file(psz_sw_file)


# /*******************************************************************************************
#  Function: Execute a GOTO instruction on the drive.
#  Input arguments:
# 	address: program memory address of the instruction
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GOTO(address):
    goto = _TML_LIB_Python.TS_GOTO
    goto.argtypes = [WORD]
    goto.restype = BOOL
    return goto(address)


# /*******************************************************************************************
#  Function: Execute a GOTO instruction on the drive.
#  Input arguments:
# 	pszLabel: label of the instruction
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GOTO_Label(psz_label):
    goto_label = _TML_LIB_Python.TS_GOTO_Label
    goto_label.argtypes = [LPCSTR]
    goto_label.restype = BOOL
    return goto_label(toLPCSTR(psz_label))


# /*******************************************************************************************
#  Function: Execute a CALL instruction on the drive.
#  Input arguments:
# 	address: address of the TML function
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_CALL(address):
    call = _TML_LIB_Python.TS_CALL
    call.argtypes = [WORD]
    call.restype = BOOL
    return call(address)


# /*******************************************************************************************
#  Function: Execute a CALL instruction on the drive.
#  Input arguments:
# 	pszFunctionName: name of the TML function to be executed
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_CALL_Label(psz_function_name):
    call_label = _TML_LIB_Python.TS_CALL_Label
    call_label.argtypes = [LPCSTR]
    call_label.restype = BOOL
    return call_label(toLPCSTR(psz_function_name))


# /*******************************************************************************************
#  Function: Execute a cancelable call (CALLS) instruction on the drive.
#  Input arguments:
# 	address: address of the TML function
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_CancelableCALL(address):
    cancelable_call = _TML_LIB_Python.TS_CancelableCALL
    cancelable_call.argtypes = [WORD]
    cancelable_call.restype = BOOL
    return cancelable_call(address)


# /*******************************************************************************************
#  Function: Execute a cancelable call (CALLS) instruction on the drive.
#  Input arguments:
# 	pszFunctionName: name of the TML function to be executed
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_CancelableCALL_Label(*args):
    cancelable_call_label = _TML_LIB_Python.TS_CancelableCALL_Label
    cancelable_call_label.argtypes = [LPCSTR]
    cancelable_call_label.restype = BOOL
    return cancelable_call_label(toLPCSTR(psz_function_name))


# /*******************************************************************************************
#  Function:  Execute predefined homing routine (HOMING instruction).
#   Input arguments:
# 	homingNumber: the number of the homing routine to be executed. The number of the homing
# 	routines available are product dependent.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_Homing(homing_number):
    homing_number = _TML_LIB_Python.TS_Homing
    homing_number.argtypes = [BYTE]
    homing_number.restype = BOOL
    return homing_number(homing_number)


# /*******************************************************************************************
#  Function:  Execute ABORT instruction on the drive (aborts execution of a procedure called
# 			with cancelable call instruction).
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_ABORT():
    abort = _TML_LIB_Python.TS_ABORT
    abort.restype = BOOL
    return abort(homing_number)


# /*******************************************************************************************
#  Function: Execute TML commands entered in TML source code format (as is entered in Command Interpreter).
#  Input arguments:
# 	pszCommands: String containing the TML source code to be executed. Multiple lines are allowed.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_Execute(psz_commands):
    execute = _TML_LIB_Python.TS_Execute
    execute.argtypes = [LPCSTR]
    execute.restype = BOOL
    return execute(toLPCSTR(psz_commands))


# /*******************************************************************************************
#  Function: Execute TML commands in TML source code, from a script file (as is entered in Command Interpreter).
#  Input arguments:
# 	pszFileName: The name of the file containing the TML source code to be executed.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_ExecuteScript(psz_fime_name):
    execute_script = _TML_LIB_Python.TS_ExecuteScript
    execute_script.argtypes = [LPCSTR]
    execute_script.restype = BOOL
    return execute_script(toLPCSTR(psz_fime_name))


# /*******************************************************************************************
#  Function: Return the TML output code of the last previously executed library function call.
#  Input arguments:
# 	pszOutput: String containing the TML source code generated at the last library function call.
# 	nMaxChars: maximum number of characters to return in the string
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetOutputOfExecute(psz_output, max_chars):
    get_output_of_execute = _TML_LIB_Python.TS_GetOutputOfExecute
    get_output_of_execute.argtypes = [LPCSTR, INT]
    get_output_of_execute.restype = BOOL
    return execute_script(psz_output, max_chars)


# /*******************************************************************************************
#  Function: Setup logger parameters (could be set up on a group/broadcast destination).
#  Input arguments:
# 	wLogBufferAddr: The address of logger buffer in drive memory, where data will be stored during logging
# 	wLogBufferLen: The length in WORDs of the logger buffer
# 	arrayAddresses: An array containing the drive memory addresses to be logged
# 	countAddr: The number of memory addresses to be logged
# 	period: How offen to log the data: a value between 1 and 7FFF (useful only for new generation drives).
# 		If it is different than 1, one set of data will be stored at every "period" samplings.
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_SetupLogger(log_buffer_addr, log_buffer_len, array_addresses, count_addr, period):
    setup_logger = _TML_LIB_Python.TS_SetupLogger
    setup_logger.argtypes = [WORD, WORD, POINTER, WORD, WORD]
    setup_logger.restype = BOOL
    array_addresses = ctypes.pointer(WORD(array_addresses))
    return setup_logger(log_buffer_addr, log_buffer_len, array_addresses, count_addr, period)


# /*******************************************************************************************
#  Function: Start the logger on a drive (could be started on a group/broadcast destination).
#  Input arguments:
# 	wLogBufferAddr: address of logger buffer (previously set by TS_SetupLogger)
# 	LogType:
# 			LOGGER_FAST: logging occurs in fast sampling control loop (current loop)
# 			LOGGER_SLOW: logging occurs in slow sampling control loop (position/speed loop)
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_StartLogger(log_buffer_addr, log_type):
    start_logger = _TML_LIB_Python.TS_StartLogger
    start_logger.argtypes = [WORD, BYTE]
    start_logger.restype = BOOL
    return start_logger(log_buffer_addr, log_type)


# /*******************************************************************************************
#  Function: Check logger status. (destination must be a single axis).
#  Input arguments:
# 	wLogBufferAddr: address of logger buffer (previously set by TS_SetupLogger)
#  Output arguments:
# 	status: Number of points still remaining to capture; if it is 0, the logging is completed
# 	return:		TRUE if no error; FALSE if error
# ******************************************************************************************/
def TS_CheckLoggerStatus(log_buffer_addr):
    check_logger_status = _TML_LIB_Python.TS_CheckLoggerStatus
    check_logger_status.argtypes = [WORD, POINTER]
    check_logger_status.restype = BOOL
    status = ctypes.pointer(WORD())
    value = check_logger_status(log_buffer_addr, status)
    return value, status.contents.value


# /*******************************************************************************************
#  Function: Upload logged data from the drive (destination must be a single axis).
#  Input arguments:
# 	wLogBufferAddr: address of logger buffer (previously set by TS_SetupLogger)
# 	arrayValues:	Pointer to the array where the uploaded data is stored on the PC
# 	countValues:	The size of arrayValues
#  Output arguments:
# 	arrayValues:	uploaded logger data
# 	countValues:	The size of actualized data (lower or equal with countValues input value)
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_UploadLoggerResults(log_buffer_addr):
    upload_logger_results = _TML_LIB_Python.TS_UploadLoggerResults
    upload_logger_results.argtypes = [WORD, POINTER, POINTER]
    upload_logger_results.restype = BOOL
    array_values = ctypes.pointer(WORD())
    count_values = ctypes.pointer(WORD())
    value = upload_logger_results(log_buffer_addr, array_values, count_values)
    return value, array_values.contents.value, count_values.contents.value


# /*******************************************************************************************
#  Function: Register application's handler for unrequested drive messages.
#  Input arguments:
#  pfnCallbackRecvDriveMsg:		pointer to handler
#  Output arguments:
# *******************************************************************************************/
def TS_RegisterHandlerForUnrequestedDriveMessages(callback):
    register_handler_for_unrequested_driver_messages = _TML_LIB_Python.TS_RegisterHandlerForUnrequestedDriveMessages
    CMPFUNC = ctypes.CFUNCTYPE(None, WORD, WORD, LONG)
    register_handler_for_unrequested_driver_messages.argtypes = [CMPFUNC]
    register_handler_for_unrequested_driver_messages(CMPFUNC(callback))


# /*******************************************************************************************
#  Function: Check if there are new unrequested drive messages and call handler for every message received.
#  Input arguments:
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_CheckForUnrequestedDriveMessages():
    check_for_unrequested_driver_messages = _TML_LIB_Python.TS_CheckForUnrequestedDriveMessages
    check_for_unrequested_driver_messages.restype = BOOL
    return check_for_unrequested_driver_messages()


# /*******************************************************************************************
#  Function: Verifies if the setup table is valid and executes the ENDINIT command. The function
# 		   must be called only after TS_LoadSetup & TS_SetupAxis & TS_SelectAxis are called.
# 		   If the setup table is invalid then use the EasySetUp or EasyMotion Studio to download
# 		   a valid setup table. Please note that after the setup table download, the drive must
# 		   be reset in order to activate the new setup data.
#  Input arguments:
#  Output arguments:
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_DriveInitialisation():
    drive_initialisation = _TML_LIB_Python.TS_DriveInitialisation
    drive_initialisation.restype = BOOL
    return drive_initialisation()


# /*******************************************************************************************
#  Function:	Reads the firmware version from the active axis.
#  Output arguments:
# 	szFWVersion: firmware version, 6 characters
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetFirmwareVersion():
    get_firmware_version = _TML_LIB_Python.TS_GetFirmwareVersion
    get_firmware_version.argtypes = [POINTER]
    get_firmware_version.restype = BOOL
    fw_version = ctypes.pointer(LPCSTR())
    value = get_firmware_version(fw_version)
    return value, fw_version.contents.value


# /*******************************************************************************************
#  Function: Returns the Application ID set with Drive Info dialog and stored in the t.zip file.
#  Input arguments:
#  Output arguments:
#  	pszAppID: application ID stored in t.zip of the selected axis
#  	nMaxChars: maximum number of characters to return in the string
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetApplicationInfo():
    get_application_info = _TML_LIB_Python.TS_GetApplicationInfo
    get_application_info.argtypes = [POINTER, POINTER]
    get_application_info.restype = BOOL
    psz_app_id = ctypes.pointer(LPCSTR())
    max_chars = ctypes.pointer(INT())
    value = get_application_info(psz_app_id, max_chars)
    return value, psz_app_id.contents.value, max_chars.contents.value


# /*******************************************************************************************
#  Function:	Reads the library version.
#  Output arguments:
# 	szLibVersion: library version, 10 characters
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetLibraryVersion(*args):
    get_library_version = _TML_LIB_Python.TS_GetLibraryVersion
    get_library_version.argtypes = [POINTER]
    get_library_version.restype = BOOL
    lib_version = ctypes.pointer(LPCSTR())
    value = get_library_version(lib_version)
    return value, lib_version.contents.value


# /*******************************************************************************************
#  Function:	Returns the scaling factor for position from drive IU to rotations, respectively mm.
#  Output arguments:
# 	nScalingFactor: scaling factor from drive IU to rev for rotary loads, respectively mm for linear loads
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetMotorPositionScalingFactor(*args):
    get_motor_position_scaling_factor = _TML_LIB_Python.TS_GetMotorPositionScalingFactor
    get_motor_position_scaling_factor.argtypes = [POINTER]
    get_motor_position_scaling_factor.restype = BOOL
    scaling_factor = ctypes.pointer(DOUBLE())
    value = get_motor_position_scaling_factor(scaling_factor)
    return value, scaling_factor.contents.value


# /*******************************************************************************************
#  Function:	Returns the scaling factor for position from drive IU to rotations, respectively mm.
#  Output arguments:
# 	nScalingFactor: scaling factor from drive IU to rev for rotary loads, respectively mm for linear loads
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetLoadPositionScalingFactor():
    get_load_position_scaling_factor = _TML_LIB_Python.TS_GetLoadPositionScalingFactor
    get_load_position_scaling_factor.argtypes = [POINTER]
    get_load_position_scaling_factor.restype = BOOL
    scaling_factor = ctypes.pointer(DOUBLE())
    value = get_load_position_scaling_factor(scaling_factor)
    return value, scaling_factor.contents.value


# /*******************************************************************************************
#  Function:	Returns the scaling factor for current from drive IU to A.
#  Output arguments:
# 	nScalingFactor: scaling factor from drive IU to A
# 	return:		TRUE if no error; FALSE if error
# *******************************************************************************************/
def TS_GetTimeScalingFactor():
    get_time_scaling_factor = _TML_LIB_Python.TS_GetTimeScalingFactor
    get_time_scaling_factor.argtypes = [POINTER]
    get_time_scaling_factor.restype = BOOL
    scaling_factor = ctypes.pointer(DOUBLE())
    value = get_time_scaling_factor(scaling_factor)
    return value, scaling_factor.contents.value
