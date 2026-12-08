#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import re
import json
import math
import threading
import time
from typing import Dict, Optional

import serial
from sardana import State, DataAccess
from sardana.pool.controller import DefaultValue, MotorController
from serial_support import is_auto_port, serial_ports, open_serial, positive, integer


class MercuryC862Error(Exception):
    pass


class MercuryNetwork:
    ADDR_CHARS = [chr(ord("0") + i) for i in range(10)] + [
        chr(ord("A") + i) for i in range(6)
    ]

    def __init__(self, port: str, baudrate: int = 9600, timeout: float = 1.0):
        self.timeout = positive(timeout, "Timeout")
        self.serial = open_serial(port, baudrate, timeout)
        self._current_address: Optional[int] = None

    def select(self, address: int):
        if not 0 <= address <= 15:
            raise ValueError("Address must be 0..15")
        addr_char = self.ADDR_CHARS[address]
        self.serial.write(b"\x01" + addr_char.encode())
        self.serial.flush()
        time.sleep(0.02)
        self._current_address = address
        # Only the selected board is configured. Never broadcast initialization.
        self._send_raw("EF")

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
        if wait_response:
            self.serial.reset_input_buffer()
        self._send_raw(cmd)
        if wait_response:
            return self._read_response()
        return None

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
        if not 0 < vel < 500000:
            raise ValueError("Velocity must be 1..499999")
        self._execute(f"SV{int(vel)}", wait_response=False)

    def set_acceleration(self, acc: int):
        if acc < 200:
            raise ValueError("Acceleration must be >= 200")
        self._execute(f"SA{int(acc)}", wait_response=False)

    def set_pid(self, p: int, i: int = 0, d: int = 0, ilimit: int = 2000):
        self._execute(f"DP{int(p)}", wait_response=False)
        self._execute(f"DI{int(i)}", wait_response=False)
        self._execute(f"DD{int(d)}", wait_response=False)
        self._execute(f"DL{int(ilimit)}", wait_response=False)

    def set_max_error(self, max_err: int):
        if not 0 < max_err < 32767:
            raise ValueError("Maximum following error must be 1..32766")
        self._execute(f"SM{int(max_err)}", wait_response=False)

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

    def initialize_default(
        self,
        velocity: int = 50000,
        acceleration: int = 350000,
        p_gain: int = 300,
        i_gain: int = 20,
        d_gain: int = 300,
        max_following_error: int = 30000,
    ):
        self.reset()
        self.brake_off()
        self.limits_on()
        self.set_velocity(velocity)
        self.set_acceleration(acceleration)
        self.set_pid(p_gain, i_gain, d_gain)
        self.set_max_error(max_following_error)
        self.define_home()
        self.motor_on()

    def close(self):
        if self.serial and self.serial.is_open:
            self.serial.close()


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
        "SerialPort": {"type": str, DefaultValue: "auto",
                       "description": "COM3, /dev/ttyS0, /dev/ttyUSB0 or auto"},
        "BaudRate": {"type": int, DefaultValue: 9600},
        "Timeout": {"type": float, DefaultValue: 1.0},
        "Offline": {"type": bool, DefaultValue: False,
                    "description": "Register disconnected hardware without opening or probing serial ports"},
        "AddressOffset": {"type": int, DefaultValue: -1},
        "AxisConfigFile": {"type": str, DefaultValue: "",
                           "description": "JSON file with settings per Sardana axis"},
        "InitializeOnAdd": {"type": bool, DefaultValue: False},
        "ResetOnInit": {"type": bool, DefaultValue: False},
        "DefineHomeOnInit": {"type": bool, DefaultValue: False},
        "EnableLimits": {"type": bool, DefaultValue: True},
        "LimitActiveHigh": {"type": bool, DefaultValue: True},
        "MaxFollowingError": {"type": int, DefaultValue: 30000},
        "FaultOnErrorCode": {"type": bool, DefaultValue: False},
    }
    axis_attributes = {
        "ControllerAddress": {"type": int, "access": DataAccess.ReadOnly},
        "ProportionalGain": {"type": int, "access": DataAccess.ReadWrite},
        "IntegralGain": {"type": int, "access": DataAccess.ReadWrite},
        "DerivativeGain": {"type": int, "access": DataAccess.ReadWrite},
        "IntegralLimit": {"type": int, "access": DataAccess.ReadWrite},
        "MaxFollowingError": {"type": int, "access": DataAccess.ReadWrite},
        "AccelerationCounts": {"type": int, "access": DataAccess.ReadWrite},
        "Initialized": {"type": bool, "access": DataAccess.ReadOnly},
    }
    PARAM_ATTRIBUTES = {
        "proportionalgain": "DP", "integralgain": "DI", "derivativegain": "DD",
        "integrallimit": "DL", "maxfollowingerror": "SM", "accelerationcounts": "SA",
    }
    PARAM_RANGES = {
        "DP": (0, 32766), "DI": (0, 32766), "DD": (0, 32766), "DL": (0, 32766),
        "SV": (1, 499999), "SA": (200, 1073741822), "SM": (1, 32766),
    }
    DEFAULT_PARAMS = {"DP": 300, "DI": 20, "DD": 300, "DL": 2000,
                      "SV": 50000, "SA": 350000}

    def __init__(self, inst, props, *args, **kwargs):
        super().__init__(inst, props, *args, **kwargs)
        positive(self.Timeout, "Timeout")
        integer(self.MaxFollowingError, 1, 32766, "MaxFollowingError")
        self._axis_config = {}
        if self.AxisConfigFile:
            with open(self.AxisConfigFile, encoding="utf-8") as stream:
                config = json.load(stream)
            self._axis_config = {int(k): v for k, v in config["axes"].items()}
        addresses = []
        for axis, config in self._axis_config.items():
            integer(axis, 1, 16, "Sardana axis")
            allowed = set(self.PARAM_RANGES) | {"address", "steps_per_unit", "enable_limits", "limit_active_high", "ranges"}
            if set(config) - allowed:
                raise ValueError(f"Unknown axis settings: {set(config) - allowed}")
            addresses.append(self._address(axis))
            self._make_params(axis)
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
        self._position_offsets = {}
        self._target = {}
        self._last_status = {}
        if self.Offline:
            self._connection_error = "Offline mode; configure SerialPort and set Offline=False before connecting"
            return
        port = self.SerialPort
        try:
            if _is_auto_port(port):
                port = _autodetect_mercury_port(self.BaudRate, self.Timeout, self._log)
            self._net = MercuryNetwork(port, self.BaudRate, self.Timeout)
            self._serial_port = port
        except (OSError, serial.SerialException, MercuryC862Error) as exc:
            self._connection_error = str(exc)
            self._log.warning("Mercury unavailable: %s", exc)

    def _address(self, axis):
        integer(axis, 1, 16, "Sardana axis")
        config = self._axis_config.get(axis, {})
        return integer(config.get("address", axis + self.AddressOffset), 0, 15, "Mercury address")

    def _make_params(self, axis):
        config = self._axis_config.get(axis, {})
        params = dict(self.DEFAULT_PARAMS, SM=self.MaxFollowingError)
        params.update({k: v for k, v in config.items() if k in self.PARAM_RANGES})
        if set(config.get("ranges", {})) - set(self.PARAM_RANGES):
            raise ValueError("Unknown parameter in motor ranges")
        for name, value in params.items():
            params[name] = integer(value, *self._bounds(axis, name), name)
        positive(config.get("steps_per_unit", 1), "steps_per_unit")
        for name in ("enable_limits", "limit_active_high"):
            if name in config and not isinstance(config[name], bool):
                raise ValueError(f"{name} must be a JSON boolean")
        return params

    def _bounds(self, axis, name):
        low, high = self.PARAM_RANGES[name]
        bounds = self._axis_config.get(axis, {}).get("ranges", {}).get(name, [low, high])
        if not isinstance(bounds, (list, tuple)) or len(bounds) != 2:
            raise ValueError(f"Range for {name} must be [minimum, maximum]")
        minimum = integer(bounds[0], low, high, f"{name} minimum")
        maximum = integer(bounds[1], minimum, high, f"{name} maximum")
        return minimum, maximum

    def _is_connected(self):
        return self._net is not None and self._net.serial.is_open

    def _select_axis(self, axis):
        if axis not in self._axes:
            raise ValueError(f"Axis {axis} has not been added")
        if not self._is_connected():
            raise MercuryC862Error(f"Mercury disconnected: {self._connection_error}")
        self._net.select(self._address(axis))

    def AddDevice(self, axis):
        address = self._address(axis)
        if any(self._address(a) == address for a in self._axes if a != axis):
            raise ValueError(f"Duplicate Mercury address {address}")
        self._params[axis] = self._make_params(axis)
        self._scale[axis] = positive(self._axis_config.get(axis, {}).get("steps_per_unit", 1), "steps_per_unit")
        self._position_offsets[axis] = 0.0
        self._axes.add(axis)
        if self.InitializeOnAdd:
            self._init_axis(axis)

    def _init_axis(self, axis):
        """Only explicit initialization writes PID, enables servo, or defines home."""
        with self._lock:
            self._select_axis(axis)
            status = self._net.get_status_dict()
            if status.get("error"):
                raise MercuryC862Error(f"Invalid Mercury status: {status}")
            if not status["trajectory_complete"]:
                raise MercuryC862Error("Stop this axis before initializing it")
            params = self._params[axis]
            config = self._axis_config.get(axis, {})
            if self.ResetOnInit:
                self._net.reset()
            self._net.brake_off()
            high = config.get("limit_active_high", self.LimitActiveHigh)
            (self._net.limits_logic_high if high else self._net.limits_logic_low)()
            enabled = config.get("enable_limits", self.EnableLimits)
            (self._net.limits_on if enabled else self._net.limits_off)()
            for name, value in params.items():
                self._net._execute(f"{name}{value}", wait_response=False)
            if self.DefineHomeOnInit:
                self._net.define_home()
            # Capture present position before enabling the loop (MF can leave an old target).
            self._net.abort()
            self._net.motor_on()
            self._init_done.add(axis)

    def _read_status(self, axis):
        with self._lock:
            self._select_axis(axis)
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
            if status["excessive_error"] or (status["error_code"] and self.FaultOnErrorCode):
                return State.Fault, f"Mercury fault: {status['raw']}", limits
            if status["limit_exceeded"]:
                return State.Alarm, "Limit switch reached", limits
            if not status["servo_enabled"]:
                return State.Off, "Servo off; explicitly initialize this axis", limits
            if status["trajectory_complete"]:
                self._target.pop(axis, None)
                return State.On, f"Ready; {status['raw']}", limits
            return State.Moving, "Moving", limits
        except Exception as exc:
            return State.Fault, str(exc), 0

    def ReadOne(self, axis):
        with self._lock:
            self._select_axis(axis)
            return self._net.get_position() / self._scale[axis] + self._position_offsets[axis]

    def PreStartOne(self, axis, position):
        positive(self._scale[axis], "steps_per_unit")
        value = (float(position) - self._position_offsets[axis]) * self._scale[axis]
        integer(round(value), -2147483647, 2147483647, "encoder target")
        return True

    def StartOne(self, axis, position):
        self.PreStartOne(axis, position)
        with self._lock:
            self._select_axis(axis)
            status = self._net.get_status_dict()
            if status.get("error") or not status["servo_enabled"]:
                raise MercuryC862Error("Servo unavailable: initialize this axis explicitly")
            if status["excessive_error"] or (status["error_code"] and self.FaultOnErrorCode):
                raise MercuryC862Error(f"Mercury fault: {status['raw']}")
            pos = int(round((float(position) - self._position_offsets[axis]) * self._scale[axis]))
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
        if axis in self._axes and self._is_connected():
            with self._lock:
                self._select_axis(axis)
                self._net.abort()
                self._net.motor_off()
        self._axes.discard(axis)
        self._init_done.discard(axis)
        self._target.pop(axis, None)
        self._params.pop(axis, None)
        self._scale.pop(axis, None)
        self._position_offsets.pop(axis, None)

    def Close(self):
        with self._lock:
            if self._net is not None:
                try:
                    for axis in sorted(self._axes):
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
        if param not in self.PARAM_RANGES:
            raise ValueError(f"Unsupported parameter: {param}")
        value = integer(value, *self._bounds(axis, param), param)
        with self._lock:
            self._select_axis(axis)
            self._net._execute(f"{param}{value}", wait_response=False)
            self._params[axis][param] = value

    def GetAxisExtraPar(self, axis, name):
        name = name.lower()
        if name == "controlleraddress":
            return self._address(axis)
        if name == "initialized":
            return axis in self._init_done
        return self._params[axis][self.PARAM_ATTRIBUTES[name]]

    def SetAxisExtraPar(self, axis, name, value):
        self.set_param(axis, self.PARAM_ATTRIBUTES[name.lower()], value)

    def GetAxisPar(self, axis, name):
        name = name.lower()
        params = self._params[axis]
        if name == "step_per_unit":
            return self._scale[axis]
        if name == "velocity":
            return params["SV"] / self._scale[axis]
        if name in ("acceleration", "deceleration"):
            return params["SV"] / params["SA"]
        if name == "base_rate":
            return 0.0
        raise ValueError(f"Unsupported axis parameter: {name}")

    def SetAxisPar(self, axis, name, value):
        name = name.lower()
        if name == "step_per_unit":
            self._scale[axis] = positive(value, name)
        elif name == "velocity":
            seconds = self.GetAxisPar(axis, "acceleration")
            speed = integer(round(positive(value, name) * self._scale[axis]), *self._bounds(axis, "SV"), "SV")
            acc = integer(round(speed / seconds), *self._bounds(axis, "SA"), "SA")
            self.set_param(axis, "SV", speed)
            self.set_param(axis, "SA", acc)
        elif name in ("acceleration", "deceleration"):
            seconds = positive(value, name)
            self.set_param(axis, "SA", round(self._params[axis]["SV"] / seconds))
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
            self._position_offsets[axis] = position - self._net.get_position() / self._scale[axis]

    def SendToCtrl(self, command):
        """Pool SendToController: initialize <Sardana axis>."""
        words = command.split()
        if len(words) != 2 or words[0].lower() != "initialize":
            raise ValueError("Supported command: initialize <axis>")
        axis = int(words[1])
        self._init_axis(axis)
        return f"Initialized axis {axis} at Mercury address {self._address(axis)}"
