#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Tools/telemetry: reading both kinds of CANable, the log, the shared message list and the page."""
import json
import os
import pty
import socket
import struct
import sys
import tempfile
import threading
import time
import tty
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ROOT / "Tools/telemetry"))
sys.dont_write_bytecode = True
import telemetry  # noqa: E402
from dbc import Dbc  # noqa: E402
from decode_can_log import iter_records  # noqa: E402

TORQUE = bytes((0x2C, 1, 0, 0, 1, 0x11, 0, 0))     # 30.0 Nm, enabled


def wait(what, seconds=5):
    end = time.monotonic() + seconds
    while not what():
        assert time.monotonic() < end, "too slow"
        time.sleep(0.01)


def test_serial_firmware():
    """The adapter gets the four set-up commands and not one byte more."""
    adapter, port = pty.openpty()
    tty.setraw(adapter)
    car = telemetry.Car()
    thread = threading.Thread(target=lambda: swallow(telemetry.read_slcan, car, os.ttyname(port)), daemon=True)
    thread.start()
    wait(lambda: car.link)
    os.write(adapter, b"t0C082C0100000111")
    time.sleep(0.05)                                                # cut in the middle
    os.write(adapter, b"0000\r\at7FF0\rT18FF00012ABCD\rr6804\rt0C08zz\r")
    wait(lambda: car.total == 4 and car.lost == 1)
    assert car.seen[(0x0C0, True)][2] == TORQUE
    assert car.seen[(0x18FF0001, False)][2] == b"\xAB\xCD"
    assert car.seen[(0x680, True)][2] == b""                        # remote frame
    assert os.read(adapter, 100) == b"C\rS8\rM1\rO\r"
    os.close(adapter)
    os.close(port)


def swallow(function, *args):
    try:
        function(*args)
    except (OSError, telemetry.Trouble, ValueError):
        pass


def shown(modes, bitrate=1_000_000):
    return json.dumps([{"linkinfo": {"info_data": {"ctrlmode": modes, "bittiming": {"bitrate": bitrate}}}}])


def test_can0():
    """An interface that is not listen-only is switched off again and never opened."""
    assert telemetry.is_listen_only(shown(["LISTEN-ONLY"]))
    assert not telemetry.is_listen_only(shown(["LISTEN-ONLY"], 500_000))
    for bad in (shown([]), shown(["LOOPBACK"]), "[]", "", "[{}]"):
        assert not telemetry.is_listen_only(bad)

    calls, answer, real_ip, real_socket = [], [shown([])], telemetry.ip, socket.socket
    telemetry.ip = lambda *words: calls.append(words) or answer[0]
    try:
        try:
            telemetry.read_socketcan(telemetry.Car(), "can0")
            raise AssertionError("it read from an adapter that can send")
        except telemetry.Trouble:
            pass
        assert calls[-1] == ("link", "set", "can0", "down")

        frame = struct.Struct("=IB3x8s")
        lost = [(socket.SOL_SOCKET, 40, struct.pack("=I", 7))]
        frames = [(frame.pack(0x0C0, 8, TORQUE), []), (frame.pack(0x80000000 | 0x18FF0001, 2, b"\xAB\xCD"), lost),
                  (frame.pack(0x40000000 | 0x680, 4, b""), []), (frame.pack(0x20000000 | 4, 8, b""), [])]

        class Can:
            def __init__(self, *_): pass
            def __enter__(self): return self
            def __exit__(self, *_): pass
            def setsockopt(self, *_): pass
            def settimeout(self, _): pass
            def bind(self, _): pass

            def recvmsg(self, *_):
                if not frames:
                    raise OSError("Network is down")
                return (*frames.pop(0), 0, None)

        answer[0], socket.socket, car = shown(["LISTEN-ONLY"]), Can, telemetry.Car()
        swallow(telemetry.read_socketcan, car, "can0")
        assert (car.total, car.bus_errors, car.lost) == (3, 1, 7)
        assert car.seen[(0x18FF0001, False)][2] == b"\xAB\xCD" and car.seen[(0x680, True)][2] == b""
    finally:
        telemetry.ip, socket.socket = real_ip, real_socket


def test_log(folder):
    """Every message is in the log, known or not, and a quiet bus starts a new file."""
    recorder = telemetry.Recorder(folder)
    recorder.add(100.0, 0x0C0, 8, 1, TORQUE)
    recorder.add(100.25, 0x123, 2, 1, b"\x01\x02")
    recorder.add(100.5, 0x18FF0001, 0, 0, b"")
    wait(lambda: recorder.name)
    recorder.add(100.5 + telemetry.SILENCE_S + 1, 0x0C0, 8, 1, TORQUE)
    recorder.close()
    first, second = (list(iter_records((folder / f"PI000{n}.BIN").read_bytes())) for n in (1, 2))
    assert first == [(0, 0, 0x0C0, 8, 1, TORQUE), (250, 1, 0x123, 2, 1, b"\x01\x02".ljust(8, b"\0")),
                     (500, 2, 0x18FF0001, 0, 0, bytes(8))]
    assert second == [(0, 0, 0x0C0, 8, 1, TORQUE)]

    keep, telemetry.KEEP_FREE_BYTES = telemetry.KEEP_FREE_BYTES, 1 << 62
    try:
        full = telemetry.Recorder(folder)
        full.add(1.0, 1, 0, 1, b"")
        full.close()
        assert "full" in full.error and not (folder / "PI0003.BIN").exists()
    finally:
        telemetry.KEEP_FREE_BYTES = keep


def test_message_list(folder):
    path = folder / "new.dbc"
    path.write_text('BO_ 1808 pedals: 8 ECU\n SG_ page M : 7|8@0+ (1,0) [0|255] "" PI\n'
                    ' SG_ travel m0 : 15|16@0+ (0.1,0) [0|100] "%" PI\n SG_ raw m1 : 16|12@1- (1,-5) [0|1] "" PI\n\n'
                    'BO_ 2566848513 far: 2 ECU\n SG_ x : 0|1@0+ (1,0) [0|1] "" PI\n')
    listed = Dbc([path])
    assert listed.decode(1808, bytes((0, 1, 0xF4, 0, 0, 0, 0, 0))) == {"ecu/pedals/page": 0, "ecu/pedals/travel_pct": 50.0}
    assert listed.decode(1808, bytes((1, 0, 0xFE, 0x0F, 0, 0, 0, 0))) == {"ecu/pedals/page": 1, "ecu/pedals/raw": -7}
    assert listed.decode(1808, b"\0") == {"ecu/pedals/page": 0}      # shorter than the list says
    assert "ecu/ecu_acceleration/x_g" not in telemetry.values_of(0x706, b"\x80" + bytes(7)), "0x8000 is not known"
    assert telemetry.values_of(0x684, bytes.fromhex("2101044C00000000"))["ams/discharge_limit/current_A"] == 110.0

    keep, telemetry.LISTED = telemetry.LISTED, listed
    try:
        car = telemetry.Car()
        car.feed(2566848513 & 0x1FFFFFFF, b"\x01\x00", standard=False)
        car.feed(0x7F0, bytes(8))
        car.step()
        assert car.names == [("ecu/far/x", 0x18FF0001, 0)] and car.values[0][0] == 1
        assert not car.bad
    finally:
        telemetry.LISTED = keep


def news(address, last=""):
    request = urllib.request.Request(address + "/stream", headers={"Last-Event-ID": last})
    with urllib.request.urlopen(request, timeout=5) as stream:
        number = stream.readline().decode()[4:].strip()
        return number, json.loads(stream.readline()[6:])


def test_page(folder):
    car = telemetry.Car()
    server = telemetry.serve(car, folder, 0)
    address = f"http://127.0.0.1:{server.server_address[1]}"
    car.feed(0x0C0, TORQUE)
    car.feed(0x123, b"\xFF")
    wait(lambda: car.names)
    number, first = news(address)
    at = [n[0] for n in first["names"]].index("ecu/torque_request_Nm")
    assert first["v"][str(at)] == 30.0 and first["h"][-1][0] == 30.0
    assert [i[0] for i in first["ids"]] == [0x0C0, 0x123]            # an unknown id is listed too
    time.sleep(0.5)
    _, second = news(address, number)
    assert second["resumed"] and len(second["h"]) < 10              # only what it missed
    assert not news(address, "other-3")[1]["resumed"]
    time.sleep(1)
    assert news(address)[1]["h"][-1][0] is None                     # nothing new: a gap, not a flat line

    assert b"DER26 live" in urllib.request.urlopen(address + "/").read()
    assert json.load(urllib.request.urlopen(address + "/logs"))[0][0] == "PI0002.BIN"
    assert urllib.request.urlopen(address + "/logs/PI0001.BIN").read() == (folder / "PI0001.BIN").read_bytes()
    for bad in ("/logs/new.dbc", "/logs/../telemetry.py", "/logs/PI9.BIN", "/telemetry.py"):
        try:
            urllib.request.urlopen(address + bad)
            raise AssertionError(bad)
        except urllib.error.HTTPError as error:
            assert error.code == 404
    server.shutdown()


with tempfile.TemporaryDirectory() as name:
    test_serial_firmware()
    test_can0()
    test_log(Path(name))
    test_message_list(Path(name))
    test_page(Path(name))
print("telemetry: ok")
