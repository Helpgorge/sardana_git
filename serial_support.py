"""Serial utilities shared by the three Sardana plugins (no device I/O on import)."""
import math
import os
import time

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


def read_exact(ser, size, deadline):
    data = bytearray()
    while len(data) < size:
        if time.monotonic() >= deadline:
            raise TimeoutError(f"Serial response incomplete: {len(data)}/{size} bytes")
        data.extend(ser.read(size - len(data)))
    return bytes(data)
