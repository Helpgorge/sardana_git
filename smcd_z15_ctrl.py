#!/usr/bin/env python3
"""NPO ATOM SMCD Z15 V2 binary protocol, manual August 2012, sections 5.2/5.3."""
import math
import threading
import time

from sardana import State, DataAccess
from sardana.pool.controller import MotorController, DefaultValue
from serial_support import open_serial, positive, integer, read_exact, is_auto_port
from device_config import controller_config, MotorUnits, save_profile_value, attribute_label


class SMCDError(RuntimeError):
    pass


def encode_position(value, encoding="sign_magnitude"):
    """Manual's sign-bit diagram is interpreted as sign/magnitude by default.

    A two's-complement option is provided pending verification on real firmware.
    """
    value = integer(value, -0x7FFFFF, 0x7FFFFF, "SMCD position")
    if encoding == "twos_complement":
        return value.to_bytes(3, "big", signed=True)
    if encoding != "sign_magnitude":
        raise ValueError("Unknown SMCD position encoding")
    return (abs(value) | (0x800000 if value < 0 else 0)).to_bytes(3, "big")


def decode_position(data, encoding="sign_magnitude"):
    if len(data) != 3:
        raise ValueError("SMCD position must have three bytes")
    if encoding == "twos_complement":
        return int.from_bytes(data, "big", signed=True)
    if encoding != "sign_magnitude":
        raise ValueError("Unknown SMCD position encoding")
    value = int.from_bytes(data, "big")
    return -(value & 0x7FFFFF) if value & 0x800000 else value


def speed_from_code(code):
    code = integer(code, 1, 255, "speed code")
    return code * 10 if code <= 10 else code * 20 - 100


def code_from_speed(speed):
    speed = positive(speed, "speed")
    code = round(speed / 10) if speed <= 100 else round((speed + 100) / 20)
    if not 1 <= code <= 255 or not math.isclose(speed_from_code(code), speed, abs_tol=1e-8):
        raise ValueError("SMCD speed must be 10..100 in steps of 10, or 120..5000 in steps of 20")
    return code


class SMCDSerial:
    def __init__(self, port, address=1, baudrate=9600, timeout=1.0, position_encoding="sign_magnitude"):
        self.address = integer(address, 1, 8, "SMCD address")
        encode_position(0, position_encoding)
        self.position_encoding = position_encoding
        if int(baudrate) not in (9600, 19200, 38400, 57600):
            raise ValueError("SMCD baud rate must be 9600, 19200, 38400 or 57600")
        self.timeout = positive(timeout, "Timeout")
        self.serial = open_serial(port, baudrate, timeout)
        self._lock = threading.RLock()
        self.last_event = None

    def command(self, name, data=b"", response_size=0):
        if len(name) != 2 or not name.isascii() or not name.isupper() or len(data) > 4:
            raise ValueError("Invalid SMCD packet")
        with self._lock:
            self.serial.write(b"$" + str(self.address).encode("ascii") + name.encode("ascii")
                              + bytes([len(data)]) + data)
            self.serial.flush()
            deadline = time.monotonic() + self.timeout
            while True:
                reply = read_exact(self.serial, 1, deadline)[0]
                if reply in (0xF0, 0xF1, 0xF2, 0xF3):
                    # Unsolicited motion completion/limit/home event, not command ACK.
                    self.last_event = reply
                    continue
                if reply == 0xE0:
                    raise SMCDError(f"SMCD rejected command {name} or its parameters (E0)")
                if reply == 0xE1:
                    raise SMCDError(f"SMCD cannot execute {name} now (E1)")
                if reply != 0x0F:
                    raise SMCDError(f"Unexpected SMCD acknowledgement: 0x{reply:02X}")
                # Payload bytes may themselves equal event/ACK/error values.
                return read_exact(self.serial, response_size, deadline)

    def get_position(self):
        return decode_position(self.command("RP", response_size=3), self.position_encoding)

    def get_state(self):
        state = self.command("RM", response_size=1)[0]
        if state not in (0x30, 0x31, 0x33):
            raise SMCDError(f"Unknown SMCD motor state: 0x{state:02X}")
        return state

    def get_limits(self):
        value = self.command("RL", response_size=1)[0]
        if value & 0xFC != 0x40:
            raise SMCDError(f"Invalid SMCD limit flags: 0x{value:02X}")
        return not bool(value & 1), not bool(value & 2)

    def move_relative(self, delta):
        delta = integer(delta, -0xFFFFFF, 0xFFFFFF, "SMCD displacement")
        if delta:
            self.command("MJ", (b"+" if delta > 0 else b"-") + abs(delta).to_bytes(3, "big"))

    def close(self):
        self.serial.close()


class SMCDZ15Controller(MotorController):
    """One SMCD motor per explicit COM port. No autodetect of this binary protocol."""
    MaxDevice = 1
    ctrl_properties = {
        "MotorCount": {"type": int, DefaultValue: 0,
                       "description": "SMCD has one motor: 0 disables configuration, 1 enables axis 1"},
        "SerialPort": {"type": str, DefaultValue: ""},
        "BaudRate": {"type": int, DefaultValue: 9600},
        "Timeout": {"type": float, DefaultValue: 1.0},
        "Offline": {"type": bool, DefaultValue: False,
                    "description": "Register disconnected hardware without serial I/O"},
        "Address": {"type": int, DefaultValue: 1},
        "PositionEncoding": {"type": str, DefaultValue: "sign_magnitude",
                             "description": "sign_magnitude or twos_complement; verify against hardware"},
    }
    axis_attributes = {
        "MotorName": {"type": str, "access": DataAccess.ReadOnly},
        "MotorModel": {"type": str, "access": DataAccess.ReadOnly},
        "InputUnits": {"type": str, "access": DataAccess.ReadOnly},
        "ControllerAddress": {"type": int, "access": DataAccess.ReadOnly},
        "SpeedCode": {"type": int, "access": DataAccess.ReadWrite},
        "StartSpeedCode": {"type": int, "access": DataAccess.ReadWrite},
        "AccelerationCode": {"type": int, "access": DataAccess.ReadWrite},
    }
    EXTRA_COMMANDS = {"speedcode": "SS", "startspeedcode": "ST", "accelerationcode": "SA"}

    def __init__(self, inst, props, *args, **kwargs):
        props, axes, self._config_context = controller_config(inst, props, type(self), **kwargs)
        super().__init__(inst, props, *args, **kwargs)
        if set(axes) - {1}:
            raise ValueError('SMCD supports one Sardana axis (1)')
        self._axis_config = axes.get(1, {})
        allowed = {'name', 'model', 'input_units', 'conversion',
                   'SpeedCode', 'StartSpeedCode', 'AccelerationCode', 'steps_per_unit'}
        if set(self._axis_config) - allowed:
            raise ValueError(f'Unknown SMCD axis settings: {set(self._axis_config) - allowed}')
        self._units = MotorUnits(self._axis_config) if self.MotorCount else None
        integer(self.Address, 1, 8, "SMCD address")
        positive(self.Timeout, "Timeout")
        self._lock = threading.RLock()
        self._net = None
        self._connection_error = None
        self._axes = set()
        self._scale = self._units.scale if self._units else None
        self._codes = {}
        for key in (("SpeedCode", "StartSpeedCode", "AccelerationCode") if self.MotorCount else ()):
            if key not in self._axis_config:
                raise ValueError(f"Missing Tango parameter for SMCD: {key}")
            self._codes[key.lower()] = integer(self._axis_config[key], 1, 255, key)
        self._settings_applied = False
        if self.MotorCount == 0:
            self._connection_error = "No motors configured; set MotorCount"
            return
        if self.Offline:
            self._connection_error = "Offline mode; configure SerialPort and set Offline=False before connecting"
            return
        try:
            if is_auto_port(self.SerialPort):
                raise ValueError("SMCD requires an explicit serial port")
            self._net = SMCDSerial(self.SerialPort, self.Address, self.BaudRate, self.Timeout,
                                   self.PositionEncoding)
        except OSError as exc:
            self._connection_error = str(exc)

    def AddDevice(self, axis):
        if self.MotorCount != 1:
            raise ValueError("Set MotorCount=1 before registering the SMCD motor")
        integer(axis, 1, 1, "SMCD Sardana axis")
        self._axes.add(axis)
        if not self.Offline and self._net is not None:
            try:
                self._apply_axis_settings(axis)
            except (OSError, SMCDError) as exc:
                self._log.warning("Automatic SMCD configuration pending: %s", exc)

    def _require(self, axis):
        if axis not in self._axes:
            raise ValueError("SMCD axis has not been added")
        if self._net is None or not self._net.serial.is_open:
            raise SMCDError(f"SMCD disconnected: {self._connection_error}")

    def StateOne(self, axis):
        if self.Offline:
            return State.Off, self._connection_error, 0
        try:
            self._require(axis)
            with self._lock:
                state = self._net.get_state()
                if state == 0x30 and not self._settings_applied:
                    self._apply_axis_settings(axis)
                lower, upper = self._net.get_limits()
            limits = (self.LowerLimitSwitch if lower else 0) | (self.UpperLimitSwitch if upper else 0)
            if state != 0x30:
                return State.Moving, "Moving", limits
            if limits:
                return State.Alarm, "Limit switch active", limits
            return State.On, "Stopped", 0
        except Exception as exc:
            return State.Fault, str(exc), 0

    def ReadOne(self, axis):
        self._require(axis)
        with self._lock:
            return self._units.from_counts(self._net.get_position())

    def PreStartOne(self, axis, position):
        self._require(axis)
        value = self._units.to_counts(position)
        integer(round(value), -0x7FFFFF, 0x7FFFFF, "SMCD target")
        return True

    def StartOne(self, axis, position):
        self.PreStartOne(axis, position)
        with self._lock:
            if self._net.get_state() != 0x30:
                raise SMCDError("SMCD is already moving")
            current = self._net.get_position()
            target = round(self._units.to_counts(position))
            self._net.move_relative(target - current)

    def StopOne(self, axis):
        self._require(axis)
        with self._lock:
            self._net.command("MS")

    AbortOne = StopOne

    def DefinePosition(self, axis, position):
        self._require(axis)
        data = encode_position(round(self._units.to_counts(position)), self.PositionEncoding)
        with self._lock:
            if self._net.get_state() != 0x30:
                raise SMCDError("Cannot redefine position while moving")
            self._net.command("SP", data)

    def GetAxisExtraPar(self, axis, name):
        if name.lower() == 'motorname':
            return attribute_label(self._units.name, self.GetAxisName(axis))
        if name.lower() == 'motormodel':
            return self._units.model
        if name.lower() == 'inputunits':
            return ('steps' if self._scale == 1 else 'custom') if self._units.unit == 'custom' else self._units.unit
        if name.lower() == "controlleraddress":
            return self.Address
        return self._codes[name.lower()]

    def SetAxisExtraPar(self, axis, name, value):
        self._require(axis)
        name = name.lower()
        value = integer(value, 1, 255, name)
        with self._lock:
            self._net.command(self.EXTRA_COMMANDS[name], bytes([value]))
            self._codes[name] = value
            field = {"speedcode": "SpeedCode", "startspeedcode": "StartSpeedCode", "accelerationcode": "AccelerationCode"}[name]
            save_profile_value(self._config_context, axis, "parameters", field, value)

    def GetAxisPar(self, axis, name):
        name = name.lower()
        if name == "step_per_unit":
            return self._scale
        if name == "velocity":
            return speed_from_code(self._codes["speedcode"]) / self._scale
        if name == "base_rate":
            return speed_from_code(self._codes["startspeedcode"]) / self._scale
        raise NotImplementedError("SMCD has only AccelerationCode (1..255), not ramp time in seconds")

    def SetAxisPar(self, axis, name, value):
        name = name.lower()
        if name == "step_per_unit":
            self._units.set_scale(value)
            self._scale = self._units.scale
            if self._units.unit == "custom":
                save_profile_value(self._config_context, axis, "parameters", "steps_per_unit", self._scale)
        elif name in ("velocity", "base_rate"):
            key = "speedcode" if name == "velocity" else "startspeedcode"
            self.SetAxisExtraPar(axis, key, code_from_speed(float(value) * self._scale))
        else:
            raise NotImplementedError("Use AccelerationCode; no documented conversion to seconds")

    def _apply_axis_settings(self, axis):
        self._require(axis)
        with self._lock:
            if self._net.get_state() != 0x30:
                return
            for name, value in self._codes.items():
                self._net.command(self.EXTRA_COMMANDS[name], bytes([value]))
            self._settings_applied = True

    def DeleteDevice(self, axis):
        if axis in self._axes and self._net is not None:
            self.StopOne(axis)
        self._axes.discard(axis)

    def Close(self):
        with self._lock:
            if self._net is not None:
                try:
                    if self._axes:
                        self._net.command("MS")
                finally:
                    self._net.close()
                    self._net = None

    delete_device = Close
