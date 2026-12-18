#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import re
import math
import threading
import time
from typing import Dict, Optional

import serial
from sardana import State, DataAccess
from sardana.pool.controller import DefaultValue, MotorController
from serial_support import is_auto_port, serial_ports, open_serial, positive, integer
from serial_support import stable_serial_port, serial_port_identity, serial_port_replaced
from device_config import controller_config, MotorUnits, save_profile_value, attribute_label, finite, PI_COMMANDS


def parameter_integer(value, name):
    """Validate command syntax, without imposing equipment parameter ranges."""
    if isinstance(value, bool):
        raise ValueError(f'{name} must be an integer')
    if isinstance(value, int):
        return value
    number = finite(value, name)
    if not number.is_integer():
        raise ValueError(f'{name} must be an integer')
    return int(number)


class MercuryC862Error(Exception):
    pass


class MercuryNetwork:
    ADDR_CHARS = [chr(ord("0") + i) for i in range(10)] + [
        chr(ord("A") + i) for i in range(6)
    ]

    def __init__(self, port: str, baudrate: int = 9600, timeout: float = 1.0,
                 reconnect_interval=2.0, allow_missing=False):
        self.timeout = positive(timeout, "Timeout")
        self.port = stable_serial_port(port)
        self.baudrate = baudrate
        self.reconnect_interval = positive(reconnect_interval, 'ReconnectInterval')
        self.serial = None
        self._identity = None
        self._next_attempt = 0.0
        self._opened_once = False
        self._closed = False
        self.generation = 0
        self.last_error = None
        self._current_address: Optional[int] = None
        try:
            self._ensure_connection()
        except (OSError, serial.SerialException, MercuryC862Error):
            if not allow_missing:
                raise

    def _lost_connection(self, error):
        self.last_error = str(error)
        if self.serial is not None:
            try:
                self.serial.close()
            except OSError:
                pass
        self.serial = None
        self._current_address = None

    def _ensure_connection(self):
        if self._closed:
            raise MercuryC862Error('Mercury connection was intentionally closed')
        if self.serial is not None and (not self.serial.is_open or
                serial_port_replaced(self.port, self._identity)):
            self._lost_connection('Serial device disappeared or by-id target changed')
        if self.serial is not None:
            return
        if time.monotonic() < self._next_attempt:
            raise MercuryC862Error(f'Waiting to reconnect {self.port}: {self.last_error}')
        self._next_attempt = time.monotonic() + self.reconnect_interval
        try:
            self.serial = open_serial(self.port, self.baudrate, self.timeout)
            self._identity = serial_port_identity(self.port)
            if self._opened_once:
                self.generation += 1
            self._opened_once = True
            self.last_error = None
        except (OSError, serial.SerialException) as exc:
            self._lost_connection(exc)
            raise

    def select(self, address: int):
        if not 0 <= address <= 15:
            raise ValueError("Address must be 0..15")
        self._ensure_connection()
        try:
            addr_char = self.ADDR_CHARS[address]
            self.serial.write(b"\x01" + addr_char.encode())
            self.serial.flush()
            time.sleep(0.02)
            self._current_address = address
            # Only communication settings are restored, never PID or motion.
            self._send_raw("EF")
        except (OSError, serial.SerialException) as exc:
            self._lost_connection(exc)
            raise

    def _send_raw(self, command: str):
        if not command.endswith("\r"):
            command += "\r"
        self.serial.write(command.encode())
        self.serial.flush()

    def _read_response(self) -> str:
        data = bytearray()
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            b = self.serial.read(1)
            if not b:
                continue
            data += b
            if b == b"\x03":
                break
            if len(data) > 4096:
                raise MercuryC862Error("Mercury response is too long")
        else:
            raise MercuryC862Error("Timeout reading complete Mercury response (ETX)")

        decoded = data[:-1].decode("ascii").strip()
        for pattern in (
            "S:",
            "P:",
            "E:",
            "T:",
            "V:",
            "Y:",
            "L:",
            "N:",
            "F:",
            "X:",
            "C:",
            "G:",
            "I:",
            "D:",
            "M:",
            "H:",
        ):
            if pattern in decoded:
                decoded = decoded[decoded.find(pattern) :]
                break
        return decoded

    def _execute(self, cmd: str, wait_response: bool = True) -> Optional[str]:
        if self._current_address is None:
            raise MercuryC862Error("No controller selected. Call select() first.")
        try:
            if wait_response:
                self.serial.reset_input_buffer()
            self._send_raw(cmd)
            if wait_response:
                return self._read_response()
            return None
        except (OSError, serial.SerialException) as exc:
            # A partially sent command may already have executed. Never replay it.
            self._lost_connection(exc)
            raise

    def brake_off(self):
        self._execute("BF", wait_response=False)

    def brake_on(self):
        self._execute("BN", wait_response=False)

    def limits_off(self):
        self._execute("LF", wait_response=False)

    def limits_on(self):
        self._execute("LN", wait_response=False)

    def limits_logic_high(self):
        self._execute("LH", wait_response=False)

    def limits_logic_low(self):
        self._execute("LL", wait_response=False)

    def set_velocity(self, vel: int):
        self._execute(f"SV{parameter_integer(vel, 'SV')}", wait_response=False)

    def set_acceleration(self, acc: int):
        self._execute(f"SA{parameter_integer(acc, 'SA')}", wait_response=False)

    def set_pid(self, p: int, i: int, d: int, ilimit: int):
        self._execute(f"DP{parameter_integer(p, 'DP')}", wait_response=False)
        self._execute(f"DI{parameter_integer(i, 'DI')}", wait_response=False)
        self._execute(f"DD{parameter_integer(d, 'DD')}", wait_response=False)
        self._execute(f"DL{parameter_integer(ilimit, 'DL')}", wait_response=False)

    def set_max_error(self, max_err: int):
        self._execute(f"SM{parameter_integer(max_err, 'SM')}", wait_response=False)

    def abort(self):
        self._execute("AB", wait_response=False)

    def smooth_abort(self):
        self._execute("AB1", wait_response=False)

    def define_home(self):
        self._execute("DH", wait_response=False)

    def motor_on(self):
        self._execute("MN", wait_response=False)
        time.sleep(0.2)

    def motor_off(self):
        self._execute("MF", wait_response=False)

    def reset(self):
        if self._current_address is None:
            raise MercuryC862Error("No controller selected. Call select() first.")
        address = self._current_address
        self._send_raw("RT")
        time.sleep(2.5)
        self.select(address)
        self._execute("EF", wait_response=False)
        time.sleep(0.1)

    def move_absolute(self, position: int):
        self._execute(f"MA{int(position)}", wait_response=False)

    def get_status(self) -> str:
        return self._execute("TS")

    def probe(self, addresses=range(16)) -> Optional[int]:
        for address in addresses:
            try:
                self.select(address)
                if self.get_status().startswith("S:"):
                    return address
            except Exception:
                pass
        return None

    def get_status_dict(self) -> Dict[str, object]:
        raw = self.get_status()
        parts = raw.replace("S:", "").strip().split()
        if len(parts) != 6:
            return {"raw": raw, "error": "cannot parse status"}

        try:
            proc = int(parts[0], 16)
            internal = int(parts[1], 16)
            motor = int(parts[2], 16)
            sig_status = int(parts[3], 16)
            sig_inputs = int(parts[4], 16)
            err_code = int(parts[5], 16)
        except Exception:
            return {"raw": raw, "error": "cannot parse status"}
        if any(not 0 <= v <= 255 for v in (proc, internal, motor, sig_status, sig_inputs, err_code)):
            return {"raw": raw, "error": "invalid status byte"}
        active_high = bool(sig_status & 0x02)

        return {
            "raw": raw,
            "servo_enabled": not (proc & 0x80),
            "trajectory_complete": bool(proc & 0x04),
            "excessive_error": bool(proc & 0x20),
            "limit_exceeded": bool(proc & 0x10),
            "brake_on": bool(sig_status & 0x08),
            "positive_limit": bool(sig_inputs & 0x04) == active_high,
            "negative_limit": bool(sig_inputs & 0x08) == active_high,
            "reference_input": bool(sig_inputs & 0x02),
            "error_code": err_code,
            "internal_flags": internal,
            "motor_flags": motor,
        }

    def get_position(self) -> int:
        resp = self._execute("TP")
        match = re.fullmatch(r"P:\s*([+-]?\d+)", resp)
        if match:
            return int(match.group(1))
        raise MercuryC862Error(f"Can't parse position: {resp}")

    def close(self):
        self._closed = True
        self._lost_connection('Connection intentionally closed')


_is_auto_port = is_auto_port
_usb_serial_ports = serial_ports


def _autodetect_mercury_port(baudrate: int, timeout: float, log=None) -> str:
    candidates = _usb_serial_ports()
    if not candidates:
        raise MercuryC862Error("No serial ports found for Mercury C-862 autodetect")

    errors = []
    for port in candidates:
        net = None
        try:
            if log is not None:
                log.info("Probing Mercury C-862 on %s (%s)", port.device, port.description)
            net = MercuryNetwork(
                port=port.device,
                baudrate=baudrate,
                timeout=timeout,
            )
            address = net.probe()
            if address is not None:
                if log is not None:
                    log.info(
                        "Detected Mercury C-862 on %s, first responding address %d",
                        port.device,
                        address,
                    )
                return port.device
            errors.append("%s: no Mercury response" % port.device)
        except Exception as exc:
            errors.append("%s: %s" % (port.device, exc))
        finally:
            if net is not None:
                net.close()

    raise MercuryC862Error(
        "Could not autodetect Mercury C-862 serial port. Tried: %s"
        % "; ".join(errors)
    )


class MercuryC862Controller(MotorController):
    """One serial connection for a complete C-862 chain (up to 16 addresses)."""

    MaxDevice = 16
    ctrl_properties = {
        "MotorCount": {"type": int, DefaultValue: 0,
                       "description": "Number of configured motors; axes 1..MotorCount"},
        "SerialPort": {"type": str, DefaultValue: "auto",
                       "description": "COM3, /dev/ttyS0, /dev/ttyUSB0 or auto"},
        "BaudRate": {"type": int, DefaultValue: 9600},
        "Timeout": {"type": float, DefaultValue: 1.0},
        "ReconnectInterval": {"type": float, DefaultValue: 2.0,
                              "description": "Minimum seconds between failed COM reopen attempts"},
        "Offline": {"type": bool, DefaultValue: False,
                    "description": "Register disconnected hardware without opening or probing serial ports"},
        "FaultOnErrorCode": {"type": bool, DefaultValue: False},
    }
    axis_attributes = {
        "MotorName": {"type": str, "access": DataAccess.ReadOnly},
        "MotorModel": {"type": str, "access": DataAccess.ReadOnly},
        "InputUnits": {"type": str, "access": DataAccess.ReadOnly},
        "ControllerAddress": {"type": int, "access": DataAccess.ReadOnly},
        "ProportionalGain": {"type": int, "access": DataAccess.ReadWrite},
        "IntegralGain": {"type": int, "access": DataAccess.ReadWrite},
        "DerivativeGain": {"type": int, "access": DataAccess.ReadWrite},
        "IntegralLimit": {"type": int, "access": DataAccess.ReadWrite},
        "MaxFollowingError": {"type": int, "access": DataAccess.ReadWrite},
        "AccelerationCounts": {"type": int, "access": DataAccess.ReadWrite},
        "Initialized": {"type": bool, "access": DataAccess.ReadOnly},
        "RecoveryRequired": {"type": bool, "access": DataAccess.ReadOnly},
    }
    PARAM_ATTRIBUTES = {
        "proportionalgain": "DP", "integralgain": "DI", "derivativegain": "DD",
        "integrallimit": "DL", "maxfollowingerror": "SM", "accelerationcounts": "SA",
    }
    PARAM_NAMES = PI_COMMANDS
    def __init__(self, inst, props, *args, **kwargs):
        props, unified_axes, self._config_context = controller_config(inst, props, type(self), **kwargs)
        super().__init__(inst, props, *args, **kwargs)
        positive(self.Timeout, "Timeout")
        positive(self.ReconnectInterval, "ReconnectInterval")
        self._axis_config = unified_axes
        addresses = []
        for axis, config in self._axis_config.items():
            integer(axis, 1, 16, "Sardana axis")
            allowed = set(self.PARAM_NAMES) | {"address", "steps_per_unit", "enable_limits", "limit_active_high",
                                                "name", "model", "input_units", "conversion"}
            if set(config) - allowed:
                raise ValueError(f"Unknown axis settings: {set(config) - allowed}")
            addresses.append(self._address(axis))
            self._make_params(axis)
            MotorUnits(config)
        if len(addresses) != len(set(addresses)):
            raise ValueError("Mercury addresses must be unique")
        self._lock = threading.RLock()
        self._net = None
        self._connection_error = None
        self._serial_port = None
        self._init_done = set()
        self._axes = set()
        self._params = {}
        self._scale = {}
        self._units = {}
        self._position_offsets = {}
        self._target = {}
        self._last_status = {}
        self._generation = 0
        self._recovery_axes = set()
        if self.MotorCount == 0:
            self._connection_error = "No motors configured; set MotorCount"
            return
        if self.Offline:
            self._connection_error = "Offline mode; configure SerialPort and set Offline=False before connecting"
            return
        port = self.SerialPort
        try:
            if _is_auto_port(port):
                port = _autodetect_mercury_port(self.BaudRate, self.Timeout, self._log)
            self._net = MercuryNetwork(port, self.BaudRate, self.Timeout,
                                       self.ReconnectInterval, allow_missing=True)
            self._serial_port = self._net.port
        except (OSError, serial.SerialException, MercuryC862Error) as exc:
            self._connection_error = str(exc)
            self._log.warning("Mercury unavailable: %s", exc)

    def _address(self, axis):
        integer(axis, 1, 16, "Sardana axis")
        config = self._axis_config.get(axis, {})
        if config.get("address") is None:
            raise ValueError(f"Set the PI address explicitly in Tango for axis {axis}")
        return integer(config["address"], 0, 15, "Mercury address")

    def _make_params(self, axis):
        config = self._axis_config.get(axis, {})
        params = {k: parameter_integer(config[k], k) for k in self.PARAM_NAMES
                  if config.get(k) is not None}
        positive(config.get("steps_per_unit", 1), "steps_per_unit")
        for name in ("enable_limits", "limit_active_high"):
            if name in config and not isinstance(config[name], bool):
                raise ValueError(f"{name} must be a boolean")
        return params

    def _is_connected(self):
        # A temporarily absent serial handle is recovered at the next read/select.
        return self._net is not None and not self._net._closed

    def _select_axis(self, axis):
        if axis not in self._axes:
            raise ValueError(f"Axis {axis} has not been added")
        if not self._is_connected():
            raise MercuryC862Error(f"Mercury disconnected: {self._connection_error}")
        self._net.select(self._address(axis))
        if self._net.generation != self._generation:
            self._generation = self._net.generation
            self._init_done.clear()
            self._target.clear()
            self._recovery_axes.update(self._axes)
            self._log.warning('Mercury USB connection restored; inspect positions and acknowledge each axis')

    def AddDevice(self, axis):
        if not 1 <= axis <= self.MotorCount:
            raise ValueError(f"Axis {axis} is outside configured MotorCount={self.MotorCount}")
        address = self._address(axis)
        if any(self._address(a) == address for a in self._axes if a != axis):
            raise ValueError(f"Duplicate Mercury address {address}")
        self._params[axis] = self._make_params(axis)
        self._units[axis] = MotorUnits(self._axis_config.get(axis, {}))
        self._scale[axis] = self._units[axis].scale
        self._position_offsets[axis] = 0.0
        self._axes.add(axis)
        if not self.Offline:
            try:
                self._read_status(axis)
            except (OSError, serial.SerialException, MercuryC862Error) as exc:
                self._log.warning("Automatic PI configuration pending for axis %s: %s", axis, exc)

    def _apply_axis_settings(self, axis):
        """Automatically apply DB settings while stopped, preserving coordinates."""
        with self._lock:
            self._select_axis(axis)
            status = self._net.get_status_dict()
            if status.get("error"):
                raise MercuryC862Error(f"Invalid Mercury status: {status}")
            if not status["trajectory_complete"]:
                raise MercuryC862Error("Stop this axis before initializing it")
            params = self._params[axis]
            config = self._axis_config.get(axis, {})
            self._net.brake_off()
            high = config.get("limit_active_high")
            if high is not None:
                (self._net.limits_logic_high if high else self._net.limits_logic_low)()
            enabled = config.get("enable_limits")
            if enabled is not None:
                (self._net.limits_on if enabled else self._net.limits_off)()
            for name, value in params.items():
                self._net._execute(f"{name}{value}", wait_response=False)
            # Capture present position before enabling the loop (MF can leave an old target).
            self._net.abort()
            self._net.motor_on()
            self._init_done.add(axis)

    def _read_status(self, axis):
        with self._lock:
            self._select_axis(axis)
            status = self._net.get_status_dict()
            if axis not in self._init_done and not status.get("error") and status["trajectory_complete"]:
                self._apply_axis_settings(axis)
                status = self._net.get_status_dict()
        self._last_status[axis] = status
        return status

    def StateOne(self, axis):
        if not self._is_connected():
            return State.Off, f"Mercury disconnected: {self._connection_error}", 0
        try:
            status = self._read_status(axis)
            if status.get("error"):
                return State.Fault, f"Invalid status: {status}", 0
            limits = (self.UpperLimitSwitch if status["positive_limit"] else 0)
            limits |= self.LowerLimitSwitch if status["negative_limit"] else 0
            if axis in self._recovery_axes:
                return State.Fault, "COM restored; inspect position, then send2ctrl <controller> acknowledge <axis>", limits
            if status["excessive_error"] or (status["error_code"] and self.FaultOnErrorCode):
                return State.Fault, f"Mercury fault: {status['raw']}", limits
            if status["limit_exceeded"]:
                return State.Alarm, "Limit switch reached", limits
            if not status["servo_enabled"]:
                return State.Off, "Servo off; automatic configuration has not enabled this axis", limits
            if status["trajectory_complete"]:
                self._target.pop(axis, None)
                return State.On, f"Ready; {status['raw']}", limits
            return State.Moving, "Moving", limits
        except Exception as exc:
            return State.Fault, str(exc), 0

    def ReadOne(self, axis):
        with self._lock:
            self._select_axis(axis)
            return self._units[axis].from_counts(self._net.get_position(), self._position_offsets[axis])

    def PreStartOne(self, axis, position):
        positive(self._scale[axis], "steps_per_unit")
        value = self._units[axis].to_counts(position, self._position_offsets[axis])
        integer(round(value), -2147483647, 2147483647, "encoder target")
        return True

    def StartOne(self, axis, position):
        self.PreStartOne(axis, position)
        with self._lock:
            self._select_axis(axis)
            if axis in self._recovery_axes:
                raise MercuryC862Error('COM restored: inspect position and acknowledge this axis before a new move')
            status = self._net.get_status_dict()
            if status.get("error") or not status["servo_enabled"]:
                raise MercuryC862Error("Servo unavailable after automatic configuration")
            if status["excessive_error"] or (status["error_code"] and self.FaultOnErrorCode):
                raise MercuryC862Error(f"Mercury fault: {status['raw']}")
            pos = int(round(self._units[axis].to_counts(position, self._position_offsets[axis])))
            self._net.move_absolute(pos)
            self._target[axis] = pos

    def StopOne(self, axis):
        with self._lock:
            self._select_axis(axis)
            self._net.smooth_abort()
        self._target.pop(axis, None)

    def AbortOne(self, axis):
        with self._lock:
            self._select_axis(axis)
            self._net.abort()
        self._target.pop(axis, None)

    def DeleteDevice(self, axis):
        # Deleting one motor must not shut down the entire daisy chain.
        usable = (self._net is not None and self._net.serial is not None
                  and self._net.serial.is_open
                  and not serial_port_replaced(self._net.port, self._net._identity))
        if axis in self._axes and usable:
            with self._lock:
                self._select_axis(axis)
                self._net.abort()
                self._net.motor_off()
        self._axes.discard(axis)
        self._init_done.discard(axis)
        self._target.pop(axis, None)
        self._params.pop(axis, None)
        self._scale.pop(axis, None)
        self._units.pop(axis, None)
        self._position_offsets.pop(axis, None)
        self._recovery_axes.discard(axis)

    def Close(self):
        with self._lock:
            if self._net is not None:
                try:
                    # Shutdown must never reopen a disappeared/replaced USB device.
                    usable = (self._net.serial is not None and self._net.serial.is_open
                              and not serial_port_replaced(self._net.port, self._net._identity))
                    for axis in sorted(self._axes) if usable else ():
                        try:
                            self._select_axis(axis)
                            self._net.abort()
                            self._net.motor_off()
                        except Exception as exc:
                            self._log.warning("Could not stop axis %s: %s", axis, exc)
                finally:
                    self._net.close()
                    self._net = None
                    self._init_done.clear()

    delete_device = Close

    def set_param(self, axis, param, value):
        param = param.upper()
        if param not in self.PARAM_NAMES:
            raise ValueError(f"Unsupported parameter: {param}")
        value = parameter_integer(value, param)
        with self._lock:
            self._select_axis(axis)
            self._net._execute(f"{param}{value}", wait_response=False)
            self._params[axis][param] = value
            save_profile_value(self._config_context, axis, "parameters", param, value)

    def _configured_value(self, axis, key):
        if key not in self._params[axis]:
            raise ValueError(f"Axis {axis}: Config/parameters/{key} is blank in {self._units[axis].model}")
        return self._params[axis][key]

    def GetAxisExtraPar(self, axis, name):
        name = name.lower()
        if name == "motorname":
            return attribute_label(self._units[axis].name, self.GetAxisName(axis))
        if name == "motormodel":
            return self._units[axis].model
        if name == "inputunits":
            unit = self._units[axis].unit
            return ("steps" if self._scale[axis] == 1 else "custom") if unit == "custom" else unit
        if name == "controlleraddress":
            return self._address(axis)
        if name == "initialized":
            return axis in self._init_done
        if name == "recoveryrequired":
            return axis in self._recovery_axes
        return self._configured_value(axis, self.PARAM_ATTRIBUTES[name])

    def SetAxisExtraPar(self, axis, name, value):
        self.set_param(axis, self.PARAM_ATTRIBUTES[name.lower()], value)

    def GetAxisPar(self, axis, name):
        name = name.lower()
        if name == "step_per_unit":
            return self._scale[axis]
        if name == "velocity":
            return self._configured_value(axis, "SV") / self._scale[axis]
        if name in ("acceleration", "deceleration"):
            acceleration = self._configured_value(axis, "SA")
            if acceleration == 0:
                raise ValueError("Acceleration time is undefined when SA is zero")
            return self._configured_value(axis, "SV") / acceleration
        if name == "base_rate":
            return 0.0
        raise ValueError(f"Unsupported axis parameter: {name}")

    def SetAxisPar(self, axis, name, value):
        name = name.lower()
        if name == "step_per_unit":
            self._units[axis].set_scale(value)
            self._scale[axis] = self._units[axis].scale
            if self._units[axis].unit == "custom":
                save_profile_value(self._config_context, axis, "parameters", "steps_per_unit", self._scale[axis])
        elif name == "velocity":
            speed = round(finite(value, name) * self._scale[axis])
            previous = self._params[axis].copy()
            self.set_param(axis, "SV", speed)
            if previous.get("SV") and "SA" in previous:
                self.set_param(axis, "SA", round(speed * previous["SA"] / previous["SV"]))
        elif name in ("acceleration", "deceleration"):
            seconds = finite(value, name)
            if seconds == 0:
                raise ValueError("Cannot convert zero acceleration time to encoder acceleration")
            self.set_param(axis, "SA", round(self._configured_value(axis, "SV") / seconds))
        elif name == "base_rate" and float(value) == 0:
            return
        else:
            raise ValueError(f"Unsupported axis parameter: {name}")

    def DefinePosition(self, axis, position):
        position = float(position)
        if not math.isfinite(position):
            raise ValueError("Position must be finite")
        with self._lock:
            self._select_axis(axis)
            self._position_offsets[axis] = position - self._units[axis].from_counts(self._net.get_position())

    def SendToCtrl(self, command):
        """Acknowledge inspected positions after recovery; setup is automatic."""
        words = command.split()
        if len(words) != 2 or words[0].lower() != 'acknowledge':
            raise ValueError('Supported command: acknowledge <axis>; initialization is automatic')
        axis = int(words[1])
        with self._lock:
            self._select_axis(axis)
            status = self._net.get_status_dict()
            if status.get('error') or not status.get('trajectory_complete'):
                raise MercuryC862Error('Cannot acknowledge an invalid status or a moving motor')
            self._recovery_axes.discard(axis)
        return f'Connection recovery acknowledged for axis {axis}; motor parameters unchanged'
