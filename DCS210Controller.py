#!/usr/bin/env python3
"""Zolix DCS210PC software-triggered photon counter over a native/USB COM port."""
import math
import re
import threading
import time

import serial
from sardana import State, DataAccess
from sardana.pool.controller import CounterTimerController, DefaultValue
from serial_support import is_auto_port, serial_ports, open_serial, positive, integer
from serial_support import stable_serial_port, serial_port_identity, serial_port_replaced
from device_config import controller_config, finite, save_profile_value, attribute_label


class AcquisitionCancelled(Exception):
    pass


def _read_serial_response(ser, timeout, cancelled=None):
    """Read a complete CR/CRLF response, including its final OK or error line."""
    deadline = time.monotonic() + positive(timeout, "response timeout")
    lines, line = [], bytearray()
    size = 0
    while time.monotonic() < deadline:
        if cancelled is not None and cancelled.is_set():
            raise AcquisitionCancelled()
        raw = ser.read(1)
        if not raw:
            continue
        size += 1
        if size > 65536:
            raise RuntimeError("DCS210 response is too long")
        if raw in (b"\r", b"\n"):
            text = line.decode("ascii").strip()
            line.clear()
            if not text:
                continue
            lines.append(text)
            if re.fullmatch(r"E\d\d", text):
                raise RuntimeError(f"DCS210 returned {text}")
            if text == "OK":
                return "\n".join(lines)
        else:
            line.extend(raw)
    raise TimeoutError(f"DCS210 response has no final OK: {lines!r}, {bytes(line)!r}")


def _hello(ser, timeout, attempts=3):
    # The real FTDI-backed DCS210PC can ignore the first command just after open.
    time.sleep(0.3)
    last_error = None
    for attempt in range(attempts):
        ser.reset_input_buffer()
        ser.write(b"Hello\r")
        ser.flush()
        try:
            return _read_serial_response(ser, timeout)
        except (TimeoutError, RuntimeError) as exc:
            last_error = exc
            if attempt + 1 < attempts:
                time.sleep(0.2)
    raise RuntimeError(f"DCS210 handshake failed after {attempts} attempts: {last_error}")


def _probe_dcs210_port(device, baudrate, timeout):
    with open_serial(device, baudrate, timeout) as ser:
        _hello(ser, timeout)
        ser.write(b"SYSTEMINFO?\r")
        info = _read_serial_response(ser, timeout)
        if not re.search(r"Zolix\s*,\s*DCS210PC\b", info, re.I):
            raise RuntimeError(f"Unexpected device identity: {info}")
        return info


def _autodetect_dcs210_port(baudrate, timeout, log=None):
    errors = []
    for port in serial_ports():
        try:
            _probe_dcs210_port(port.device, baudrate, timeout)
            return port.device
        except (OSError, serial.SerialException, RuntimeError, TimeoutError) as exc:
            errors.append(f"{port.device}: {exc}")
    raise RuntimeError("DCS210PC not found on serial ports: " + "; ".join(errors))


class DCS210Controller(CounterTimerController):
    """One photon channel and an optional software timer on one physical instrument.

    The counter itself is the timer by default. When configured, the separate
    timer participates in the same acquisition, regardless of StartOne ordering.
    """
    MaxDevice = 2
    default_timer = 1
    default_integration_time = 1.0
    ctrl_properties = {
        "SerialPort": {"type": str, DefaultValue: "auto"},
        "BaudRate": {"type": int, DefaultValue: 9600},
        "Timeout": {"type": float, DefaultValue: 2.0},
        "ReconnectInterval": {"type": float, DefaultValue: 2.0,
                              "description": "COM reopen and idle identity-check interval in seconds"},
        "Offline": {"type": bool, DefaultValue: False,
                    "description": "Register disconnected hardware without serial I/O"},
        "CounterAxis": {"type": int, DefaultValue: 1},
        "TimerAxis": {"type": int, DefaultValue: -1},
    }
    axis_attributes = {
        "ChannelName": {"type": str, "access": DataAccess.ReadOnly},
        "Offset": {"type": float, "access": DataAccess.ReadWrite},
        "RecoveryRequired": {"type": bool, "access": DataAccess.ReadOnly},
    }

    def __init__(self, inst, props, *args, **kwargs):
        props, self._axis_config, self._config_context = controller_config(inst, props, type(self), **kwargs)
        super().__init__(inst, props, *args, **kwargs)
        allowed = {'name', 'model', 'input_units', 'conversion', 'Offset'}
        for axis, config in self._axis_config.items():
            integer(axis, 1, 2, 'DCS210 axis')
            if set(config) - allowed:
                raise ValueError(f'Unknown DCS210 axis settings: {set(config) - allowed}')
            if 'Offset' not in config:
                raise ValueError(f'Set Offset in the profile for channel {axis}')
            finite(config['Offset'], 'Offset')
        positive(self.Timeout, "Timeout")
        positive(self.ReconnectInterval, "ReconnectInterval")
        self._counter_axis = self.CounterAxis if self.CounterAxis >= 0 else None
        self._timer_axis = self.TimerAxis if self.TimerAxis >= 0 else None
        if self._counter_axis is not None and self._counter_axis == self._timer_axis:
            raise ValueError("CounterAxis and TimerAxis must be different")
        for axis in (self._counter_axis, self._timer_axis):
            if axis is not None:
                integer(axis, 1, 2, "DCS210 axis")
        self.default_timer = self._timer_axis or self._counter_axis or 1
        self._serial = None
        self._serial_port = None
        self._connection_error = None
        self._lock = threading.RLock()
        self._lifecycle_lock = threading.RLock()
        self._is_acquiring = False
        self._acquisition_thread = None
        self._cancelled = threading.Event()
        self._acquisition_error = None
        self._current_time = self.default_integration_time
        self._elapsed = 0.0
        self._last_value = None
        self._offsets = {}
        self._devices = set()
        self._pending = set()
        self._identity = None
        self._expected_serial_number = None
        self._port_identity = None
        self._next_reconnect = 0.0
        self._next_health_check = 0.0
        self._closed = False
        self._ever_connected = False
        if self.Offline:
            self._connection_error = "Offline mode; configure SerialPort and set Offline=False before connecting"
            return
        port = self.SerialPort
        try:
            if is_auto_port(port):
                port = _autodetect_dcs210_port(self.BaudRate, self.Timeout, self._log)
            self._serial_port = stable_serial_port(port)
            self._connect()
        except (OSError, serial.SerialException, RuntimeError, TimeoutError) as exc:
            self._disconnect(exc)
            self._log.warning("DCS210PC unavailable: %s", exc)

    def _is_connected(self):
        return self._serial is not None and self._serial.is_open

    def _disconnect(self, error):
        self._connection_error = str(error)
        self._last_value = None
        if self._serial is not None:
            try:
                self._serial.close()
            except OSError:
                pass
        self._serial = None

    def _check_identity(self, info):
        match = re.search(r"Zolix\s*,\s*DCS210PC\s*,\s*([^,\s]+)", info, re.I)
        if not match:
            raise RuntimeError(f"Unexpected device identity: {info}")
        number = match.group(1)
        if self._expected_serial_number is not None and number != self._expected_serial_number:
            raise RuntimeError(f"Different DCS210PC connected: {number}; expected {self._expected_serial_number}")
        self._expected_serial_number = number

    def _connect(self):
        self._next_reconnect = time.monotonic() + self.ReconnectInterval
        self._last_value = None
        self._serial = open_serial(self._serial_port, self.BaudRate, self.Timeout)
        self._port_identity = serial_port_identity(self._serial_port)
        self._init_device(reconnecting=self._ever_connected)
        self._ever_connected = True
        self._connection_error = None
        self._next_health_check = time.monotonic() + self.ReconnectInterval

    def _ensure_connection(self, check_health=False):
        if self.Offline or self._closed:
            return False
        # Never take ownership of the acquisition reader's serial connection.
        if self._acquisition_thread and self._acquisition_thread.is_alive():
            return self._is_connected()
        with self._lock:
            if self._is_connected() and serial_port_replaced(self._serial_port, self._port_identity):
                self._disconnect('Serial device disappeared or by-id target changed')
            if not self._is_connected():
                if not self._serial_port or time.monotonic() < self._next_reconnect:
                    return False
                try:
                    self._connect()
                    self._log.info('DCS210PC serial connection restored on %s', self._serial_port)
                except (OSError, serial.SerialException, RuntimeError, TimeoutError) as exc:
                    self._disconnect(exc)
                    return False
            if check_health and time.monotonic() >= self._next_health_check:
                self._next_health_check = time.monotonic() + self.ReconnectInterval
                try:
                    self._check_identity(self._send_command('SYSTEMINFO?'))
                except (OSError, serial.SerialException, RuntimeError, TimeoutError) as exc:
                    self._disconnect(exc)
                    return False
            return True

    def _require_idle(self):
        if self._is_acquiring or (self._acquisition_thread and self._acquisition_thread.is_alive()):
            raise RuntimeError("DCS210 acquisition is still running")

    def _send_command(self, command, timeout=None, cancelled=None):
        if not self._is_connected():
            raise RuntimeError(f"DCS210 serial connection unavailable: {self._connection_error}")
        with self._lock:
            try:
                self._serial.reset_input_buffer()
                self._serial.write((command + "\r").encode("ascii"))
                self._serial.flush()
                return _read_serial_response(self._serial, timeout or self.Timeout, cancelled)
            except (OSError, serial.SerialException, TimeoutError) as exc:
                # Do not repeat DATA_COUNT? or any partially sent command.
                self._disconnect(exc)
                raise

    def _init_device(self, reconnecting=False):
        with self._lock:
            _hello(self._serial, self.Timeout)
        info = self._send_command("SYSTEMINFO?")
        self._check_identity(info)
        self._identity = info
        if reconnecting:
            # An interrupted measurement may still be running in the instrument.
            self._send_command('Stop')
        self._send_command("DAQ_MODE Q")
        self._send_command("COUNT_MODE 3")
        # One integration per DATA_COUNT?, independent of the device's previous setup.
        self._send_command("COUNT_PERIODNUMBER 1")
        self._send_command("COUNT_DWELLTIME 0")
        self._set_samplingtime(self._current_time)

    def _set_samplingtime(self, seconds):
        self._require_idle()
        seconds = positive(seconds, "Integration time")
        microseconds = integer(round(seconds * 1_000_000), 1, 100_000_000, "sampling time (us)")
        self._send_command(f"COUNT_SAMPLINGTIME {microseconds}")
        self._current_time = microseconds / 1_000_000.0

    def _read_counter_value(self):
        response = self._send_command("DATA_COUNT?", self._current_time + self.Timeout, self._cancelled)
        values = [re.fullmatch(r"DATA_COUNT\??\s+([+-]?\d+)", line, re.I)
                  for line in response.splitlines()]
        values = [m for m in values if m]
        if len(values) != 1:
            raise RuntimeError(f"Invalid DATA_COUNT response: {response}")
        return int(values[0].group(1))

    def _acquire(self):
        start = time.monotonic()
        try:
            value = self._read_counter_value()
            if not self._cancelled.is_set():
                self._last_value = value
                self._elapsed = self._current_time
        except AcquisitionCancelled:
            pass
        except Exception as exc:
            if not self._cancelled.is_set():
                self._acquisition_error = exc
        finally:
            if self._cancelled.is_set():
                self._elapsed = min(time.monotonic() - start, self._current_time)
            self._is_acquiring = False

    def _stop_acquisition(self):
        with self._lifecycle_lock:
            thread = self._acquisition_thread
            if thread is None or not thread.is_alive():
                return
            self._cancelled.set()
            # Reader checks the event every short serial read; it releases _lock.
            # STOP must still be sent even if the local reader has already exited.
            thread.join(timeout=0.5)
            if thread.is_alive():
                raise RuntimeError("DCS210 reader did not stop; serial connection retained")
            try:
                self._send_command("Stop")
            except Exception as exc:
                self._acquisition_error = exc
                raise
            self._pending.clear()

    def AddDevice(self, axis):
        integer(axis, 1, 2, "DCS210 axis")
        if axis not in (self._counter_axis, self._timer_axis):
            if self._counter_axis is None:
                self._counter_axis = axis
            elif self._timer_axis is None:
                self._timer_axis = axis
            else:
                raise ValueError("DCS210 supports one counter and one optional timer")
        self._devices.add(axis)
        self._offsets.setdefault(axis, finite(self._axis_config[axis]['Offset'], 'Offset'))
        self.default_timer = self._timer_axis or self._counter_axis

    def _axis_role(self, axis):
        if axis not in self._devices:
            raise ValueError(f"DCS210 axis {axis} has not been added")
        return "counter" if axis == self._counter_axis else "timer"

    def DeleteDevice(self, axis):
        self._stop_acquisition()
        self._devices.discard(axis)
        self._offsets.pop(axis, None)
        self._pending.discard(axis)

    def StateOne(self, axis):
        self._axis_role(axis)
        with self._lifecycle_lock:
            if self._acquisition_thread and self._acquisition_thread.is_alive():
                if (not self._is_connected() or
                        serial_port_replaced(self._serial_port, self._port_identity)):
                    self._acquisition_error = RuntimeError('COM lost during acquisition; acknowledge and start a new measurement')
                    self._last_value = None
                    self._cancelled.set()
                    return State.Fault, str(self._acquisition_error)
                return State.Moving, 'Acquiring'
            if not self._ensure_connection(check_health=True):
                state = State.Off if self.Offline or self._closed else State.Fault
                return state, f"DCS210 disconnected: {self._connection_error}"
            if self._acquisition_error is not None:
                return State.Fault, f'{self._acquisition_error}; send2ctrl <controller> acknowledge'
            return State.On, "Ready"

    def ReadOne(self, axis):
        role = self._axis_role(axis)
        if (self._serial_port and serial_port_replaced(self._serial_port, self._port_identity)):
            self._last_value = None
            raise RuntimeError('DCS210 serial device changed; wait for connection recovery')
        if self._acquisition_error is not None:
            raise RuntimeError(str(self._acquisition_error))
        if role == "timer":
            return self._elapsed
        if self._last_value is None:
            raise RuntimeError("No completed photon measurement available")
        return self._last_value + self._offsets[axis]

    def LoadOne(self, axis, value, repetitions=1, latency=0):
        self._axis_role(axis)
        if repetitions != 1 or latency != 0:
            raise NotImplementedError("Only single software-triggered integrations are supported")
        self._require_idle()
        if not self._ensure_connection():
            raise RuntimeError(f'DCS210 disconnected: {self._connection_error}')
        # Sardana loads the master timer, which may be the separate timer axis.
        self._set_samplingtime(value)

    def PreStartAll(self):
        self._require_idle()
        if not self._ensure_connection():
            raise RuntimeError(f'DCS210 disconnected: {self._connection_error}')
        self._pending.clear()

    def PreStartOne(self, axis, value=None):
        self._axis_role(axis)
        self._require_idle()
        if not self._is_connected():
            raise RuntimeError("DCS210 is disconnected")
        return True

    def StartOne(self, axis, value=None):
        self.PreStartOne(axis, value)
        self._pending.add(axis)

    def StartAll(self):
        with self._lifecycle_lock:
            self._require_idle()
            if not self._pending:
                return
            self._pending.clear()
            self._acquisition_error = None
            self._last_value = None
            self._elapsed = 0.0
            self._cancelled.clear()
            self._is_acquiring = True
            self._acquisition_thread = threading.Thread(target=self._acquire, daemon=True)
            self._acquisition_thread.start()

    def StopOne(self, axis):
        self._axis_role(axis)
        self._stop_acquisition()

    AbortOne = StopOne

    def GetAxisExtraPar(self, axis, name):
        if name.lower() == 'channelname':
            return attribute_label(self._axis_config.get(axis, {}).get('name', ''), self.GetAxisName(axis))
        self._axis_role(axis)
        if name.lower() == 'recoveryrequired':
            return self._acquisition_error is not None
        if name.lower() != "offset":
            raise ValueError(name)
        return self._offsets[axis]

    def SetAxisExtraPar(self, axis, name, value):
        self._axis_role(axis)
        value = float(value)
        if name.lower() != "offset" or not math.isfinite(value):
            raise ValueError("Offset must be finite")
        with self._lock:
            self._offsets[axis] = value
            save_profile_value(self._config_context, axis, "parameters", "Offset", value)

    def get_default_timer(self):
        return self.default_timer

    def Close(self):
        self._closed = True
        try:
            self._stop_acquisition()
        finally:
            with self._lock:
                self._disconnect('Connection intentionally closed')

    def SendToCtrl(self, command):
        if command.strip().lower() != 'acknowledge':
            raise ValueError('Supported command: acknowledge')
        with self._lifecycle_lock:
            self._require_idle()
            if not self._ensure_connection(check_health=True):
                raise RuntimeError(f'DCS210 disconnected: {self._connection_error}')
            self._acquisition_error = None
            self._last_value = None
            return 'Previous acquisition error acknowledged; start a new measurement explicitly'

    delete_device = Close
