"""Serial utilities shared by the three Sardana plugins (no device I/O on import)."""
import math
import os
import time
from pathlib import Path

import serial
from serial.tools import list_ports


def is_auto_port(port):
    return str(port).strip().lower() in ("", "auto", "autodetect", "usb", "usb-auto")


def serial_ports():
    """Enumerate both native UARTs and USB virtual COM ports; skip Bluetooth."""
    return sorted(
        (p for p in list_ports.comports()
         if "bluetooth" not in f"{p.device} {p.description} {p.hwid}".lower()),
        key=lambda p: p.device,
    )


def positive(value, name):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def integer(value, low, high, name):
    number = float(value)
    if not math.isfinite(number) or number != int(number) or not low <= number <= high:
        raise ValueError(f"{name} must be an integer in {low}..{high}")
    return int(number)


def open_serial(port, baudrate, timeout):
    timeout = positive(timeout, "Timeout")
    return serial.Serial(
        port=str(port), baudrate=int(baudrate), bytesize=8, parity="N", stopbits=1,
        timeout=min(timeout, 0.05), write_timeout=timeout,
        xonxoff=False, rtscts=False, dsrdtr=False,
        **({"exclusive": True} if os.name == "posix" else {}),
    )


def stable_serial_port(port):
    """Pin an enumerated ttyUSB name to its by-id symlink when available."""
    port = str(port)
    if os.name == "posix" and port.startswith("/dev/tty"):
        directory = Path('/dev/serial/by-id')
        if directory.is_dir():
            for candidate in sorted(directory.iterdir()):
                if os.path.realpath(candidate) == os.path.realpath(port):
                    return str(candidate)
    return port


def serial_port_identity(port):
    """Identity of the symlink TARGET, not its path (USB0 may become USB2)."""
    if os.name != 'posix':
        return None
    try:
        stat = os.stat(port)
    except OSError:
        return None
    return stat.st_dev, stat.st_ino, stat.st_rdev


def serial_port_replaced(port, previous_identity):
    return previous_identity is not None and serial_port_identity(port) != previous_identity


def read_exact(ser, size, deadline):
    data = bytearray()
    while len(data) < size:
        if time.monotonic() >= deadline:
            raise TimeoutError(f"Serial response incomplete: {len(data)}/{size} bytes")
        data.extend(ser.read(size - len(data)))
    return bytes(data)
