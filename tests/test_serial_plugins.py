"""Real pySerial + POSIX pseudo-terminal integration tests, without real devices."""
import json
import os
import select
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import pytest
from sardana import State
from sardana.pool.controller import DefaultValue

from mercury_c862_ctrl import MercuryC862Controller, MercuryNetwork, MercuryC862Error
from DCS210Controller import DCS210Controller, _read_serial_response
from smcd_z15_ctrl import (
    SMCDZ15Controller, SMCDSerial, SMCDError, encode_position,
    decode_position, speed_from_code, code_from_speed,
)
from serial_support import open_serial, serial_ports


class Emulator:
    """Keep both PTY ends open; the plugin opens the slave through pySerial."""
    def __init__(self, kind, **options):
        import pty
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        self.kind = kind
        self.options = options
        self.records = []
        self.errors = []
        self.positions = {0: 100, 5: -200, 15: 12345}
        self.statuses = {}
        self.selected = None
        self.settings = {}
        self.hello_attempts = 0
        self.smcd_position = 0
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def emit(self, data):
        if self.options.get("fragmented", True):
            for byte in data:
                os.write(self.master, bytes([byte]))
                time.sleep(0.0001)
        else:
            os.write(self.master, data)

    def run(self):
        buffer = bytearray()
        try:
            while not self._stop.is_set():
                if not select.select([self.master], [], [], 0.02)[0]:
                    continue
                buffer.extend(os.read(self.master, 1024))
                while buffer:
                    if self.kind == "mercury" and buffer[0] == 1:
                        if len(buffer) < 2:
                            break
                        self.selected = int(chr(buffer[1]), 16)
                        del buffer[:2]
                        continue
                    if self.kind == "smcd":
                        if len(buffer) < 5 or len(buffer) < 5 + buffer[4]:
                            break
                        length = 5 + buffer[4]
                        packet = bytes(buffer[:length])
                        del buffer[:length]
                        self.handle_smcd(packet)
                    else:
                        if 13 not in buffer:
                            break
                        i = buffer.index(13)
                        command = bytes(buffer[:i]).decode("ascii")
                        del buffer[:i+1]
                        if command:
                            getattr(self, "handle_" + self.kind)(command)
        except Exception as exc:
            if not self._stop.is_set():
                self.errors.append(exc)

    def handle_mercury(self, cmd):
        address = self.selected
        self.records.append((address, cmd))
        if address not in self.positions:
            return
        if cmd == "TS":
            status = self.statuses.get(address, "04 A8 04 03 02 00")
            self.emit(("S:" + status + "\r\n\x03").encode())
        elif cmd == "TP":
            self.emit(f"P:{self.positions[address]:+011d}\r\n\x03".encode())
        elif cmd.startswith("MA"):
            self.positions[address] = int(cmd[2:])
        elif cmd == "MN":
            self.statuses[address] = "04 A8 04 03 02 00"
        elif cmd == "MF":
            self.statuses[address] = "84 A8 04 03 02 00"
        elif cmd[:2] in ("DP", "DI", "DD", "DL", "SA", "SV", "SM"):
            self.settings[address, cmd[:2]] = int(cmd[2:])

    def handle_dcs(self, cmd):
        self.records.append(cmd)
        if cmd == "Hello":
            self.hello_attempts += 1
            if self.hello_attempts <= self.options.get("drop_hello", 0):
                return
            self.emit(b"OK\r\n")
        elif cmd == "SYSTEMINFO?":
            if self.options.get('drop_systeminfo'):
                return
            model = self.options.get("model", "DCS210PC")
            number = self.options.get('serial_number', '051017')
            self.emit(f"SYSTEMINFO? Zolix,{model},{number},20051018,V1.0\rOK\r".encode())
        elif cmd == "DATA_COUNT?":
            if not self.options.get("hold"):
                self.emit(self.options.get("count_reply", b"DATA_COUNT 123456789\rOK\r"))
        else:
            if " " in cmd:
                k, v = cmd.split(" ", 1)
                self.settings[k] = v
            self.emit(b"OK\r")

    def handle_smcd(self, packet):
        self.records.append(packet)
        cmd, payload = packet[2:4], packet[5:]
        if packet[1] != ord("1"):
            return
        if "ack" in self.options:
            self.emit(bytes([self.options["ack"]]))
            return
        response = b"\x0f"
        if cmd == b"RP":
            response += encode_position(self.smcd_position)
        elif cmd == b"RM":
            response += b"0"
        elif cmd == b"RL":
            response += bytes([self.options.get("limits", 0x43)])
        elif cmd == b"MJ":
            amount = int.from_bytes(payload[1:], "big")
            self.smcd_position += amount if payload[:1] == b"+" else -amount
            response += b"\xf0"
        elif cmd == b"SP":
            self.smcd_position = decode_position(payload)
        self.emit(response)

    def close(self):
        self._stop.set()
        self.thread.join(timeout=1)
        os.close(self.master)
        os.close(self.slave)
        assert not self.errors, self.errors


@pytest.fixture
def emulators():
    items = []
    def make(kind, **kwargs):
        emu = Emulator(kind, **kwargs)
        items.append(emu)
        return emu
    yield make
    for emu in items:
        emu.close()


def make_controller(cls, port, **kwargs):
    props = {k: v[DefaultValue] for k, v in cls.ctrl_properties.items() if DefaultValue in v}
    props.update(SerialPort=port, Timeout=0.2, **kwargs)
    return cls("test_" + cls.__name__, props)


def wait_until(condition, seconds=2):
    deadline = time.monotonic() + seconds
    while not condition():
        if time.monotonic() >= deadline:
            pytest.fail("Timed out waiting for emulator/worker")
        time.sleep(0.005)


def test_mercury_chain_independent_configuration_and_coordinates(emulators, tmp_path):
    emu = emulators("mercury")
    config = tmp_path / "axes.json"
    config.write_text(json.dumps({"axes": {
        "1": {"address": 0, "DP": 100, "SV": 1000, "steps_per_unit": 10},
        "2": {"address": 5, "DP": 250, "SV": 2000},
        "3": {"address": 15, "DP": 150},
    }}))
    ctrl = make_controller(MercuryC862Controller, emu.port, AxisConfigFile=str(config))
    try:
        for axis in (1, 2, 3):
            ctrl.AddDevice(axis)
        assert ctrl.ReadOne(1) == 10
        assert ctrl.ReadOne(2) == -200
        assert ctrl.ReadOne(3) == 12345
        assert ctrl.StateOne(1)[0] == State.On
        assert all(c not in ("RT", "DH", "MN", "BF") and not c.startswith("DP") for _, c in emu.records)
        ctrl.SendToCtrl("initialize 2")
        ctrl.SetAxisExtraPar(2, "ProportionalGain", 321)
        ctrl.StartOne(1, 12.5)
        assert ctrl.ReadOne(1) == 12.5
        assert ctrl.ReadOne(2) == -200
        assert emu.settings[5, "DP"] == 321
        assert ctrl.GetAxisExtraPar(2, "ProportionalGain") == 321
        assert (0, "DP321") not in emu.records
        assert ctrl.GetAxisPar(1, "velocity") == 100
        ctrl.DefinePosition(1, 0)
        assert ctrl.ReadOne(1) == 0
        ctrl.StartOne(1, 1)
        assert ctrl.ReadOne(1) == 1
    finally:
        ctrl.Close()


def test_mercury_deleting_one_axis_preserves_other_connection(emulators):
    emu = emulators("mercury")
    ctrl = make_controller(MercuryC862Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        ctrl.AddDevice(6)
        ctrl.DeleteDevice(1)
        assert ctrl._is_connected()
        assert ctrl.ReadOne(6) == -200
        wait_until(lambda: (0, "MF") in emu.records)
        assert (5, "MF") not in emu.records
    finally:
        ctrl.Close()


def test_mercury_concurrent_queries_keep_address_and_response_together(emulators):
    emu = emulators("mercury")
    ctrl = make_controller(MercuryC862Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        ctrl.AddDevice(6)
        axes = [1, 6] * 10
        with ThreadPoolExecutor(4) as pool:
            values = list(pool.map(ctrl.ReadOne, axes))
        assert values == [100, -200] * 10
    finally:
        ctrl.Close()


def test_mercury_does_not_enable_servo_on_state_or_move(emulators):
    emu = emulators("mercury")
    emu.statuses[0] = "84 A8 04 03 02 00"
    ctrl = make_controller(MercuryC862Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        assert ctrl.StateOne(1)[0] == State.Off
        with pytest.raises(MercuryC862Error, match="initialize"):
            ctrl.StartOne(1, 10)
        assert (0, "MN") not in emu.records
    finally:
        ctrl.Close()


@pytest.mark.parametrize("status,expected_mask", [("04 A8 04 03 06 00", 2), ("04 A8 04 01 0A 00", 2)])
def test_mercury_limit_polarity(emulators, status, expected_mask):
    emu = emulators("mercury")
    emu.statuses[0] = status
    ctrl = make_controller(MercuryC862Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        assert ctrl.StateOne(1)[2] == expected_mask
    finally:
        ctrl.Close()


def test_mercury_missing_address_times_out_without_hanging(emulators):
    emu = emulators("mercury")
    net = MercuryNetwork(emu.port, timeout=0.1)
    try:
        net.select(2)
        start = time.monotonic()
        with pytest.raises(MercuryC862Error, match="Timeout"):
            net.get_status()
        assert time.monotonic() - start < 0.5
    finally:
        net.close()


def test_mercury_duplicate_address_configuration_rejected(tmp_path):
    path = tmp_path / "bad.json"
    path.write_text('{"axes":{"1":{"address":0},"2":{"address":0}}}')
    with pytest.raises(ValueError, match="unique"):
        make_controller(MercuryC862Controller, "/missing", AxisConfigFile=str(path))


def test_mercury_parameter_changes_survive_initialize(emulators):
    emu = emulators("mercury")
    ctrl = make_controller(MercuryC862Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        ctrl.set_param(1, "SV", 1234)
        ctrl.SendToCtrl("initialize 1")
        ctrl.ReadOne(1)
        assert emu.settings[0, "SV"] == 1234
        assert ctrl.GetAxisPar(1, "velocity") == 1234
        ctrl.SetAxisPar(1, "acceleration", 0.1)
        ctrl.ReadOne(1)
        assert emu.settings[0, "SA"] == 12340
    finally:
        ctrl.Close()


def start_dcs(ctrl, axes=(1,)):
    ctrl.PreStartAll()
    for axis in axes:
        assert ctrl.PreStartOne(axis, 0.01)
    for axis in axes:
        ctrl.StartOne(axis, 0.01)
    ctrl.StartAll()


def test_dcs_timer_axis_load_and_single_start_in_any_axis_order(emulators):
    emu = emulators("dcs")
    ctrl = make_controller(DCS210Controller, emu.port, TimerAxis=2)
    try:
        ctrl.AddDevice(2)
        ctrl.AddDevice(1)
        assert ctrl.default_timer == 2
        ctrl.LoadOne(2, 0.012345, 1, 0)
        start_dcs(ctrl, (2, 1))
        wait_until(lambda: not ctrl._is_acquiring)
        assert ctrl.ReadOne(1) == 123456789
        assert ctrl.ReadOne(2) == 0.012345
        assert emu.settings["COUNT_SAMPLINGTIME"] == "12345"
        assert emu.settings["COUNT_PERIODNUMBER"] == "1"
        assert emu.records.count("DATA_COUNT?") == 1
        ctrl.SetAxisExtraPar(1, "Offset", -10)
        assert ctrl.ReadOne(1) == 123456779
    finally:
        ctrl.Close()


def test_dcs_counter_is_its_own_timer_by_default(emulators):
    emu = emulators("dcs")
    ctrl = make_controller(DCS210Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        ctrl.LoadOne(1, 0.001, 1, 0)
        start_dcs(ctrl)
        wait_until(lambda: not ctrl._is_acquiring)
        assert ctrl.ReadOne(1) == 123456789
    finally:
        ctrl.Close()


@pytest.mark.parametrize("reply", [b"DATA_COUNT 99\r", b"E03\r", b"DATA_COUNT banana\rOK\r", b"unrelated 8\rOK\r"])
def test_dcs_bad_or_incomplete_measurement_faults_instead_of_publishing(emulators, reply):
    emu = emulators("dcs", count_reply=reply)
    ctrl = make_controller(DCS210Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        ctrl.LoadOne(1, 0.001)
        start_dcs(ctrl)
        wait_until(lambda: not ctrl._is_acquiring)
        assert ctrl.StateOne(1)[0] == State.Fault
        with pytest.raises(RuntimeError):
            ctrl.ReadOne(1)
    finally:
        ctrl.Close()


def test_dcs_stop_discards_cancelled_measurement_and_can_restart(emulators):
    emu = emulators("dcs", hold=True)
    ctrl = make_controller(DCS210Controller, emu.port, TimerAxis=2)
    try:
        ctrl.AddDevice(1)
        ctrl.AddDevice(2)
        ctrl.LoadOne(2, 100)
        start_dcs(ctrl, (1, 2))
        wait_until(lambda: "DATA_COUNT?" in emu.records)
        start = time.monotonic()
        ctrl.StopOne(2)
        assert time.monotonic() - start < 1
        assert not ctrl._acquisition_thread.is_alive()
        assert "Stop" in emu.records
        with pytest.raises(RuntimeError, match="No completed"):
            ctrl.ReadOne(1)
        emu.options["hold"] = False
        ctrl.LoadOne(1, 0.001)
        start_dcs(ctrl)
        wait_until(lambda: not ctrl._is_acquiring)
        assert ctrl.ReadOne(1) == 123456789
    finally:
        ctrl.Close()


def test_dcs_wrong_device_identity_is_not_accepted(emulators):
    emu = emulators("dcs", model="OTHER")
    ctrl = make_controller(DCS210Controller, emu.port)
    assert not ctrl._is_connected()
    assert "identity" in ctrl._connection_error
    ctrl.Close()


@pytest.mark.parametrize("seconds", [0, -1, float("nan"), float("inf"), 101, 0.0000001])
def test_dcs_invalid_integration_time_is_rejected(emulators, seconds):
    emu = emulators("dcs")
    ctrl = make_controller(DCS210Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        with pytest.raises(ValueError):
            ctrl.LoadOne(1, seconds)
    finally:
        ctrl.Close()


@pytest.mark.parametrize("position", [-8388607, -256, -1, 0, 1, 8388607])
def test_smcd_sign_and_magnitude_position_encoding(position):
    assert decode_position(encode_position(position)) == position
    if position == -1:
        assert encode_position(position) == b"\x80\x00\x01"


def test_smcd_binary_motion_payload_events_and_limits(emulators):
    emu = emulators("smcd", limits=0x42)
    ctrl = make_controller(SMCDZ15Controller, emu.port)
    try:
        ctrl.AddDevice(1)
        ctrl.DefinePosition(1, -100)
        assert ctrl.ReadOne(1) == -100
        ctrl.StartOne(1, 140)
        # Relative MJ, 240 steps; F0 event occurs before the next ACK.
        assert ctrl.ReadOne(1) == 140
        assert b"$1MJ\x04+\x00\x00\xf0" in emu.records
        assert ctrl._net.last_event == 0xF0
        assert ctrl.StateOne(1) == (State.Alarm, "Limit switch active", 4)
        ctrl.SetAxisExtraPar(1, "SpeedCode", 255)
        ctrl.ReadOne(1)
        assert b"$1SS\x01\xff" in emu.records
        assert ctrl.GetAxisPar(1, "velocity") == 5000
        # F0 inside an RP payload is data, not an event.
        emu.smcd_position = 0xF0
        assert ctrl.ReadOne(1) == 0xF0
    finally:
        ctrl.Close()


@pytest.mark.parametrize("ack", [0xE0, 0xE1, 0x99])
def test_smcd_error_acknowledgements(emulators, ack):
    emu = emulators("smcd", ack=ack)
    net = SMCDSerial(emu.port, timeout=0.1)
    try:
        with pytest.raises(SMCDError):
            net.get_state()
    finally:
        net.close()


def test_smcd_missing_response_has_deadline(emulators):
    emu = emulators("smcd")
    net = SMCDSerial(emu.port, address=8, timeout=0.1)
    try:
        with pytest.raises(TimeoutError):
            net.get_position()
    finally:
        net.close()


@pytest.mark.parametrize("code", [1, 10, 11, 20, 25, 255])
def test_smcd_speed_codes(code):
    assert code_from_speed(speed_from_code(code)) == code


def test_smcd_unrepresentable_speed_is_not_silently_rounded():
    with pytest.raises(ValueError):
        code_from_speed(110)


def test_serial_port_discovery_includes_real_and_usb_uart(monkeypatch):
    from types import SimpleNamespace
    from serial.tools import list_ports
    values = [SimpleNamespace(device=p, description=d, hwid="") for p, d in
              [("/dev/ttyS0", "UART"), ("/dev/ttyUSB0", "USB"), ("COM3", "UART"), ("COM4", "Bluetooth")]]
    monkeypatch.setattr(list_ports, "comports", lambda: values)
    assert {p.device for p in serial_ports()} == {"/dev/ttyS0", "/dev/ttyUSB0", "COM3"}

@pytest.mark.parametrize("library,klass,kind", [
    ("mercury_c862_ctrl.py", "MercuryC862Controller", "mercury"),
    ("DCS210Controller.py", "DCS210Controller", "dcs"),
    ("smcd_z15_ctrl.py", "SMCDZ15Controller", "smcd"),
])
def test_sardana_loads_plugin_metadata_and_instantiates_controller(emulators, library, klass, kind):
    from pathlib import Path
    from sardana.pool.test import FakePool, createPoolController, dummyPoolCTCtrlConf01
    pool = FakePool(poolpath=[str(Path(__file__).resolve().parents[1])])
    emu = emulators(kind)
    config = dict(dummyPoolCTCtrlConf01, name="offline", full_name="offline", library=library,
                  klass=klass, properties={"SerialPort": emu.port, "Timeout": 0.2})
    pc = createPoolController(pool, config)
    try:
        assert pc.is_online(), pc.get_status()
        assert type(pc.ctrl).__name__ == klass
        pc.ctrl.AddDevice(1)
        assert pc.ctrl.StateOne(1)[0] == State.On
    finally:
        pc.ctrl.Close()
        pool.cleanup()


@pytest.mark.parametrize("separate_timer", [False, True])
def test_sardana_measurement_group_acquires_real_serial_counter(emulators, separate_timer):
    """Exercise the real Sardana acquisition engine, without a Tango database."""
    from pathlib import Path
    from sardana.pool.test import (
        FakePool, createPoolController, createPoolCounterTimer,
        createPoolMeasurementGroup, dummyPoolCTCtrlConf01,
        dummyCounterTimerConf01, dummyCounterTimerConf02, dummyMeasurementGroupConf01,
    )
    pool = FakePool(poolpath=[str(Path(__file__).resolve().parents[1])])
    emu = emulators("dcs")
    config = dict(dummyPoolCTCtrlConf01, library="DCS210Controller.py", klass="DCS210Controller",
                  properties={"SerialPort": emu.port, "Timeout": 0.2,
                              "TimerAxis": 2 if separate_timer else -1})
    pc = createPoolController(pool, config)
    try:
        assert pc.is_online(), pc.get_status()
        counter = createPoolCounterTimer(pool, pc, dict(dummyCounterTimerConf01, name="photons"))
        pool.add_element(pc)
        pool.add_element(counter)
        mg_config = dict(dummyMeasurementGroupConf01)
        if separate_timer:
            timer = createPoolCounterTimer(pool, pc, dict(dummyCounterTimerConf02, name="exposure_timer"))
            pool.add_element(timer)
            mg_config["user_elements"] = [2, 3]
        mg = createPoolMeasurementGroup(pool, mg_config)
        pool.add_element(mg)
        mg.integration_time = 0.01
        mg.prepare()
        mg.start_acquisition()
        wait_until(lambda: not mg.acquisition.is_running(), seconds=5)
        assert counter.value.value == 123456789
        assert emu.settings["COUNT_SAMPLINGTIME"] == "10000"
    finally:
        pc.ctrl.Close()
        pool.cleanup()

@pytest.mark.parametrize("encoding,negative_one", [
    ("sign_magnitude", b"\x80\x00\x01"),
    ("twos_complement", b"\xff\xff\xff"),
])
def test_smcd_selectable_position_encoding(encoding, negative_one):
    assert encode_position(-1, encoding) == negative_one
    assert decode_position(negative_one, encoding) == -1


def test_mercury_motor_specific_parameter_limits(emulators, tmp_path):
    emu = emulators("mercury")
    path = tmp_path / "limits.json"
    path.write_text('{"axes":{"1":{"SV":500,"ranges":{"SV":[1,1000]}}}}')
    ctrl = make_controller(MercuryC862Controller, emu.port, AxisConfigFile=str(path))
    try:
        ctrl.AddDevice(1)
        with pytest.raises(ValueError, match="SV"):
            ctrl.set_param(1, "SV", 1001)
        assert (0, "SV1001") not in emu.records
    finally:
        ctrl.Close()


@pytest.mark.parametrize("library,klass,kind", [
    ("mercury_c862_ctrl.py", "MercuryC862Controller", "mercury"),
    ("smcd_z15_ctrl.py", "SMCDZ15Controller", "smcd"),
])
def test_sardana_motor_engine_moves_serial_motor(emulators, library, klass, kind):
    from pathlib import Path
    from sardana.pool.test import (
        FakePool, createPoolController, createPoolMotor,
        dummyPoolMotorCtrlConf01, dummyMotorConf01,
    )
    pool = FakePool(poolpath=[str(Path(__file__).resolve().parents[1])])
    emu = emulators(kind)
    config = dict(dummyPoolMotorCtrlConf01, library=library, klass=klass,
                  properties={"SerialPort": emu.port, "Timeout": 0.2})
    pc = createPoolController(pool, config)
    try:
        assert pc.is_online(), pc.get_status()
        motor = createPoolMotor(pool, pc, dummyMotorConf01)
        pc.add_element(motor)
        pool.add_element(pc)
        pool.add_element(motor)
        pc.set_axis_par(1, "step_per_unit", 1)
        if kind == "mercury":
            pc.set_axis_attr(1, "ProportionalGain", 321)
            assert pc.get_axis_attr(1, "ProportionalGain") == 321
        else:
            pc.set_axis_attr(1, "SpeedCode", 25)
            assert pc.get_axis_attr(1, "SpeedCode") == 25
        motor.start_move(240)
        wait_until(lambda: not motor.motion.is_running(), seconds=5)
        assert motor.get_position(cache=False).value == 240
    finally:
        pc.ctrl.Close()
        pool.cleanup()

@pytest.mark.parametrize('klass', [MercuryC862Controller, DCS210Controller, SMCDZ15Controller])
def test_offline_registration_never_opens_or_probes_ports(monkeypatch, klass):
    import serial
    def forbidden(*args, **kwargs):
        pytest.fail('Offline mode must not access serial ports')
    monkeypatch.setattr(serial, 'Serial', forbidden)
    ctrl = make_controller(klass, 'auto', Offline=True)
    try:
        ctrl.AddDevice(1)
        assert ctrl.StateOne(1)[0] == State.Off
    finally:
        ctrl.Close()


def test_dcs_retries_hello_ignored_after_open(emulators):
    emu = emulators('dcs', drop_hello=1)
    ctrl = make_controller(DCS210Controller, emu.port)
    try:
        assert ctrl._is_connected(), ctrl._connection_error
        assert emu.hello_attempts == 2
        ctrl.AddDevice(1)
        assert ctrl.StateOne(1)[0] == State.On
    finally:
        ctrl.Close()


def test_mercury_by_id_retargets_new_tty_without_replaying_motion(emulators, tmp_path):
    """Exactly the observed USB0 -> USB2 scenario: same symlink, new tty target."""
    first, second = emulators('mercury'), emulators('mercury')
    link = tmp_path / 'usb-mercury-by-id'
    link.symlink_to(first.port)
    ctrl = make_controller(MercuryC862Controller, str(link), ReconnectInterval=0.01)
    try:
        ctrl.AddDevice(1)
        ctrl.AddDevice(6)
        ctrl.StartOne(1, 555)
        assert ctrl.ReadOne(1) == 555
        second.positions[0] = 555
        link.unlink()
        link.symlink_to(second.port)
        assert ctrl.StateOne(1)[0] == State.Fault
        assert ctrl.ReadOne(1) == 555
        assert ctrl.ReadOne(6) == -200
        assert ctrl.GetAxisExtraPar(1, 'RecoveryRequired')
        assert ctrl.GetAxisExtraPar(6, 'RecoveryRequired')
        assert not ctrl._target
        assert all(cmd in ('EF', 'TS', 'TP') for _, cmd in second.records)
        with pytest.raises(MercuryC862Error, match='acknowledge'):
            ctrl.StartOne(1, 556)
        ctrl.SendToCtrl('acknowledge 1')
        assert ctrl.StateOne(1)[0] == State.On
        assert ctrl.StateOne(6)[0] == State.Fault
        assert all(cmd in ('EF', 'TS', 'TP') for _, cmd in second.records)
    finally:
        ctrl.Close()


def test_mercury_missing_port_reopen_attempts_are_throttled(emulators, tmp_path, monkeypatch):
    emu = emulators('mercury')
    link = tmp_path / 'by-id'
    link.symlink_to(emu.port)
    ctrl = make_controller(MercuryC862Controller, str(link), ReconnectInterval=5)
    ctrl.AddDevice(1)
    calls = []
    namespace = ctrl._net._ensure_connection.__func__.__globals__
    original = namespace['open_serial']
    def counted(*args, **kwargs):
        calls.append(args[0])
        return original(*args, **kwargs)
    monkeypatch.setitem(namespace, 'open_serial', counted)
    try:
        link.unlink()
        ctrl._net._next_attempt = 0
        for _ in range(5):
            assert ctrl.StateOne(1)[0] == State.Fault
        assert calls == [str(link)]
        ctrl.Close()
        # Closing, or reads after an intentional close, never reopen the port.
        assert ctrl.StateOne(1)[0] == State.Off
        assert calls == [str(link)]
    finally:
        ctrl.Close()


def test_mercury_can_start_without_usb_then_connect_on_poll(emulators, tmp_path):
    emu = emulators('mercury')
    link = tmp_path / 'initially-absent-by-id'
    ctrl = make_controller(MercuryC862Controller, str(link), ReconnectInterval=0.01)
    try:
        ctrl.AddDevice(1)
        assert ctrl.StateOne(1)[0] == State.Fault
        link.symlink_to(emu.port)
        wait_until(lambda: ctrl.StateOne(1)[0] == State.On)
        assert ctrl.ReadOne(1) == 100
        assert all(cmd in ('EF', 'TS', 'TP') for _, cmd in emu.records)
    finally:
        ctrl.Close()


def test_mercury_io_error_drops_old_handle_and_does_not_replay_write(emulators, monkeypatch):
    import errno
    emu = emulators('mercury')
    ctrl = make_controller(MercuryC862Controller, emu.port, ReconnectInterval=0.01)
    try:
        ctrl.AddDevice(1)
        old_serial = ctrl._net.serial
        original = ctrl._net._send_raw
        def uncertain_write(command):
            original(command)
            if command.startswith('MA'):
                raise OSError(errno.EIO, 'Input/output error after write')
        monkeypatch.setattr(ctrl._net, '_send_raw', uncertain_write)
        with pytest.raises(OSError):
            ctrl.StartOne(1, 999)
        assert not old_serial.is_open
        assert ctrl._net.serial is None
        monkeypatch.setattr(ctrl._net, '_send_raw', original)
        wait_until(lambda: ctrl.StateOne(1)[0] == State.Fault and ctrl._net.serial is not None)
        assert ctrl.ReadOne(1) == 999
        assert emu.records.count((0, 'MA999')) == 1
        assert ctrl.GetAxisExtraPar(1, 'RecoveryRequired')
    finally:
        ctrl.Close()


def test_dcs_idle_usb_replacement_recovers_without_counting(emulators, tmp_path):
    first = emulators('dcs')
    second = emulators('dcs', count_reply=b'DATA_COUNT 42\rOK\r')
    link = tmp_path / 'usb-dcs-by-id'
    link.symlink_to(first.port)
    ctrl = make_controller(DCS210Controller, str(link), ReconnectInterval=0.01)
    try:
        ctrl.AddDevice(1)
        ctrl.LoadOne(1, 0.007)
        start_dcs(ctrl)
        wait_until(lambda: not ctrl._is_acquiring)
        assert ctrl.ReadOne(1) == 123456789
        old_serial = ctrl._serial
        link.unlink()
        link.symlink_to(second.port)
        assert ctrl.StateOne(1)[0] == State.On
        assert not old_serial.is_open
        assert 'DATA_COUNT?' not in second.records
        assert 'Stop' in second.records
        assert second.settings['COUNT_SAMPLINGTIME'] == '7000'
        with pytest.raises(RuntimeError, match='No completed'):
            ctrl.ReadOne(1)
        start_dcs(ctrl)
        wait_until(lambda: not ctrl._is_acquiring)
        assert ctrl.ReadOne(1) == 42
    finally:
        ctrl.Close()


def test_dcs_usb_loss_during_count_does_not_restart_or_publish_old_data(emulators, tmp_path):
    first, second = emulators('dcs', hold=True), emulators('dcs')
    link = tmp_path / 'by-id'
    link.symlink_to(first.port)
    ctrl = make_controller(DCS210Controller, str(link), ReconnectInterval=0.01)
    try:
        ctrl.AddDevice(1)
        ctrl.LoadOne(1, 100)
        start_dcs(ctrl)
        wait_until(lambda: 'DATA_COUNT?' in first.records)
        link.unlink()
        link.symlink_to(second.port)
        assert ctrl.StateOne(1)[0] == State.Fault
        wait_until(lambda: not ctrl._acquisition_thread.is_alive())
        # Reconnect transport, keep the interrupted measurement visibly failed.
        assert ctrl.StateOne(1)[0] == State.Fault
        assert ctrl._is_connected()
        assert ctrl.GetAxisExtraPar(1, 'RecoveryRequired')
        assert 'DATA_COUNT?' not in second.records
        with pytest.raises(RuntimeError):
            ctrl.ReadOne(1)
        ctrl.SendToCtrl('acknowledge')
        assert ctrl.StateOne(1)[0] == State.On
        assert 'DATA_COUNT?' not in second.records
        ctrl.LoadOne(1, 0.001)
        start_dcs(ctrl)
        wait_until(lambda: not ctrl._is_acquiring)
        assert ctrl.ReadOne(1) == 123456789
    finally:
        ctrl.Close()


def test_dcs_reconnect_rejects_different_detector(emulators, tmp_path):
    first = emulators('dcs')
    second = emulators('dcs', serial_number='OTHER')
    link = tmp_path / 'by-id'
    link.symlink_to(first.port)
    ctrl = make_controller(DCS210Controller, str(link), ReconnectInterval=0.01)
    try:
        ctrl.AddDevice(1)
        link.unlink()
        link.symlink_to(second.port)
        assert ctrl.StateOne(1)[0] == State.Fault
        assert not ctrl._is_connected()
        assert 'Different DCS210PC' in ctrl._connection_error
        assert second.records == ['Hello', 'SYSTEMINFO?']
    finally:
        ctrl.Close()


def test_dcs_missing_at_start_and_later_appears(emulators, tmp_path):
    emu = emulators('dcs')
    link = tmp_path / 'missing-by-id'
    ctrl = make_controller(DCS210Controller, str(link), ReconnectInterval=0.01)
    try:
        ctrl.AddDevice(1)
        assert ctrl.StateOne(1)[0] == State.Fault
        link.symlink_to(emu.port)
        wait_until(lambda: ctrl.StateOne(1)[0] == State.On)
    finally:
        ctrl.Close()


def test_dcs_idle_heartbeat_detects_unresponsive_device(emulators):
    emu = emulators('dcs')
    ctrl = make_controller(DCS210Controller, emu.port, ReconnectInterval=0.01)
    try:
        ctrl.AddDevice(1)
        emu.options['drop_systeminfo'] = True
        ctrl._next_health_check = 0
        old_serial = ctrl._serial
        assert ctrl.StateOne(1)[0] == State.Fault
        assert not old_serial.is_open
        assert not ctrl._is_connected()
        assert 'DATA_COUNT?' not in emu.records
    finally:
        ctrl.Close()


def test_dcs_intentional_close_never_reconnects(emulators, monkeypatch):
    emu = emulators('dcs')
    ctrl = make_controller(DCS210Controller, emu.port)
    ctrl.AddDevice(1)
    ctrl.Close()
    namespace = ctrl._ensure_connection.__func__.__globals__
    def forbidden(*args, **kwargs):
        pytest.fail('Intentional close must not reconnect')
    monkeypatch.setitem(namespace, 'open_serial', forbidden)
    assert ctrl.StateOne(1)[0] == State.Off
    ctrl.Close()


def test_mercury_can_delete_axis_while_usb_absent_without_reopening(emulators, tmp_path, monkeypatch):
    emu = emulators('mercury')
    link = tmp_path / 'by-id'
    link.symlink_to(emu.port)
    ctrl = make_controller(MercuryC862Controller, str(link))
    ctrl.AddDevice(1)
    link.unlink()
    namespace = ctrl._net._ensure_connection.__func__.__globals__
    def forbidden(*args, **kwargs):
        pytest.fail('Deletion must not reconnect')
    monkeypatch.setitem(namespace, 'open_serial', forbidden)
    ctrl.DeleteDevice(1)
    assert 1 not in ctrl._axes
    ctrl.Close()


def test_dcs_reopen_failures_are_throttled(emulators, tmp_path, monkeypatch):
    emu = emulators('dcs')
    link = tmp_path / 'by-id'
    link.symlink_to(emu.port)
    ctrl = make_controller(DCS210Controller, str(link), ReconnectInterval=5)
    ctrl.AddDevice(1)
    calls = []
    namespace = ctrl._ensure_connection.__func__.__globals__
    original = namespace['open_serial']
    def counted(*args, **kwargs):
        calls.append(args[0])
        return original(*args, **kwargs)
    monkeypatch.setitem(namespace, 'open_serial', counted)
    try:
        link.unlink()
        ctrl._next_reconnect = 0
        for _ in range(5):
            assert ctrl.StateOne(1)[0] == State.Fault
        assert calls == [str(link)]
    finally:
        ctrl.Close()


def test_sardana_counter_group_recovers_after_usb_error_without_pool_restart(emulators, tmp_path):
    from pathlib import Path
    from sardana.pool.test import (
        FakePool, createPoolController, createPoolCounterTimer,
        createPoolMeasurementGroup, dummyPoolCTCtrlConf01,
        dummyCounterTimerConf01, dummyMeasurementGroupConf01,
    )
    first, second = emulators('dcs', hold=True), emulators('dcs')
    link = tmp_path / 'by-id'
    link.symlink_to(first.port)
    pool = FakePool(poolpath=[str(Path(__file__).resolve().parents[1])])
    config = dict(dummyPoolCTCtrlConf01, library='DCS210Controller.py', klass='DCS210Controller',
                  properties={'SerialPort': str(link), 'Timeout': 0.2, 'ReconnectInterval': 0.01})
    pc = createPoolController(pool, config)
    try:
        counter = createPoolCounterTimer(pool, pc, dict(dummyCounterTimerConf01, name='photons'))
        pool.add_element(pc)
        pool.add_element(counter)
        mg = createPoolMeasurementGroup(pool, dummyMeasurementGroupConf01)
        pool.add_element(mg)
        mg.integration_time = 0.01
        mg.prepare()
        mg.start_acquisition()
        wait_until(lambda: 'DATA_COUNT?' in first.records)
        link.unlink()
        link.symlink_to(second.port)
        wait_until(lambda: not mg.acquisition.is_running(), seconds=5)
        wait_until(lambda: not pc.ctrl._acquisition_thread.is_alive())
        assert pc.ctrl.StateOne(1)[0] == State.Fault
        assert pc.ctrl._is_connected()
        assert 'DATA_COUNT?' not in second.records
        pc.ctrl.SendToCtrl('acknowledge')
        mg.prepare()
        mg.start_acquisition()
        wait_until(lambda: not mg.acquisition.is_running(), seconds=5)
        assert counter.value.value == 123456789
        assert second.records.count('DATA_COUNT?') == 1
    finally:
        pc.ctrl.Close()
        pool.cleanup()
