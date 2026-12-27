#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Live CAN on the car: a Raspberry Pi saves every CAN message and shows the values on a web page.

    python3 telemetry.py                        CANable on USB, page on port 8080
    python3 telemetry.py --replay PI0001.BIN    play a log back, also on a laptop

It only listens. There is no code here that sends a CAN message, and the adapter is set to
listen-only, so it does not even acknowledge messages. Logs have the format of the ECU's
CAN###.BIN, so Tools/logs/decode_can_log.py reads them. Needs Python 3.9 and nothing else.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "logs"))
from decode_can_log import HEADER_SIZE, ID_NAMES, RECORD, decode_fields, iter_records  # noqa: E402
from dbc import Dbc  # noqa: E402
from plot_signals import signals  # noqa: E402

BITRATE = 1_000_000
TICK_S = 0.2                # the page gets news this often
HISTORY_TICKS = 1500        # 5 minutes, also fills the gap after a lost connection
SILENCE_S = 10              # a quiet bus for this long starts a new log file
KEEP_FREE_BYTES = 300_000_000
STANDARD, REMOTE, AMS, CM200 = 1, 2, 4, 8       # flags of a log record

# The shared message list. A message that is added there needs no change here.
LISTED = Dbc(sorted((HERE.parent.parent / "can").glob("*.dbc")))
NAMES = LISTED.names | ID_NAMES | {
    0x0A0: "CM200_TEMPS_1", 0x0A1: "CM200_TEMPS_2", 0x0A2: "CM200_TEMPS_3", 0x0A5: "CM200_MOTOR",
    0x0A6: "CM200_CURRENT", 0x0A7: "CM200_VOLTAGE", 0x0AA: "CM200_STATES", 0x0AB: "CM200_FAULTS",
    0x0AC: "CM200_TORQUE", 0x0B1: "CM200_TORQUE_LIMIT", 0x0C0: "ECU_TORQUE_COMMAND",
}
# One history row has these, in this order. The page draws them.
CHARTED = (
    "ecu/torque_request_Nm", "cm200/torque/feedback_Nm", "cm200/motor_rpm",
    "ams/current/pack_current_a", "ams/discharge_limit/current_A",
    "ams/electrical/min_cell_mV", "ams/electrical/max_cell_mV",
    "ams/thermal/max_temp_C", "cm200/temp/motor_C", "cm200/temp/inverter_hotspot_C", "cm200/temp/coolant_C",
)


def values_of(can_id: int, data: bytes, standard: bool = True) -> dict[str, float]:
    """The log tools know most messages, the shared list has the rest."""
    if standard and len(data) == 8:
        if can_id == 0x0C0:
            return {"ecu/torque_request_Nm": int.from_bytes(data[:2], "little", signed=True) / 10,
                    "ecu/inverter_enable": data[5] & 1}
        known = signals(can_id, data, decode_fields)
        if known:
            return known
    return LISTED.decode(can_id if standard else can_id | 1 << 31, data)


class Recorder:
    """Writes the log from its own thread, so a slow SD card does not hold up reading."""

    def __init__(self, folder: Path):
        self.folder, self.lock, self.closing = folder, threading.Lock(), threading.Event()
        self.waiting: list[tuple[bool, bytes]] = []     # starts a new file, records
        self.name, self.error, self.sequence, self.started, self.last = "", "", 0, 0.0, None
        self.file = None
        folder.mkdir(parents=True, exist_ok=True)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def add(self, now: float, can_id: int, dlc: int, flags: int, data: bytes) -> None:
        new = self.last is None or now - self.last > SILENCE_S
        if new:
            self.started, self.sequence = now, 0
        self.last = now
        record = RECORD.pack(int((now - self.started) * 1000), self.sequence, can_id, dlc, flags,
                             data.ljust(8, b"\0"), 0)
        self.sequence += 1
        with self.lock:
            self.waiting.append((new, record))

    def close(self) -> None:
        self.closing.set()
        self.thread.join()

    def _run(self) -> None:
        while not self.closing.wait(0.5):
            self._write()
        self._write()
        if self.file:
            self.file.close()

    def _write(self) -> None:
        with self.lock:
            batch, self.waiting = self.waiting, []
        if not batch:
            return
        try:
            if shutil.disk_usage(self.folder).free < KEEP_FREE_BYTES:
                raise OSError("the SD card is full")
            for new, record in batch:
                if new or not self.file:
                    self._open()
                self.file.write(record)
            self.file.flush()
            os.fsync(self.file.fileno())        # the car can cut the power at any time
            self.error = ""
        except OSError as error:
            self.error = f"not logging: {error.strerror or error}"
            if self.file:                       # a half record would shift all that follow
                try:
                    self.file.close()
                except OSError:
                    pass
                self.file = None

    def _open(self) -> None:
        if self.file:
            self.file.close()
            self.file = None
        used = [int(p.stem[2:]) for p in self.folder.glob("PI[0-9]*.BIN") if p.stem[2:].isdigit()]
        path = self.folder / f"PI{max(used, default=0) + 1:04}.BIN"
        self.file = path.open("xb")
        header = bytearray(HEADER_SIZE)
        header[:7], header[8], header[10] = b"DERCAN1", 1, RECORD.size
        self.file.write(header)
        self.name = path.name


class Car:
    """The latest of everything on the bus. feed() is called for each message, the rest every tick."""

    def __init__(self, recorder: Recorder | None = None):
        self.recorder = recorder
        self.boot = f"{time.time_ns() & 0xFFFFFFFF:x}"
        self.source, self.problem, self.link = "", "starting", ""
        self.total = self.lost = self.bus_errors = self.bad = 0
        self.seen: dict[tuple[int, bool], list] = {}      # (id, standard): count, time, data
        self.lock = threading.Lock()                    # for the two below
        self.newest: dict[int, bytes] = {}              # inverter: fast, only the last one matters
        self.queue: list[tuple[int, bytes, bool]] = []  # the rest can have pages, so all of them
        self.news = threading.Condition()               # for all below
        self.tick, self.rate, self.rate_from = 0, 0, (0, time.monotonic())
        self.names: list[tuple[str, int, int]] = []      # value, id, standard
        self.index: dict[str, int] = {}
        self.values: list[list] = []                    # value, tick of the last change
        self.history: deque[tuple[int, list]] = deque(maxlen=HISTORY_TICKS)

    def feed(self, can_id: int, data: bytes, standard: bool = True, remote: bool = False,
             dlc: int | None = None) -> None:
        now = time.monotonic()
        self.total += 1
        entry = self.seen.setdefault((can_id, standard), [0, 0.0, b""])
        entry[0], entry[1], entry[2] = entry[0] + 1, now, data
        if self.recorder:
            flags = STANDARD * standard | REMOTE * remote
            if standard:
                flags |= AMS * (0x680 <= can_id <= 0x6EF) | CM200 * (0x0A0 <= can_id <= 0x0B1)
            self.recorder.add(now, can_id, len(data) if dlc is None else dlc, flags, data)
        if not remote:
            with self.lock:
                if standard and 0x0A0 <= can_id <= 0x0C0:
                    self.newest[can_id] = data
                else:
                    self.queue.append((can_id, data, standard))

    def step(self) -> None:
        with self.lock:
            batch = [(i, data, True) for i, data in self.newest.items()] + self.queue
            self.newest, self.queue = {}, []
        found: dict[str, tuple[float, int, bool]] = {}
        for can_id, data, standard in batch:
            try:
                found.update({k: (v, can_id, standard) for k, v in values_of(can_id, data, standard).items()})
            except Exception:               # one odd message must not stop the page
                self.bad += 1                           # shown as raw data all the same
        now = time.monotonic()
        with self.news:
            self.tick += 1
            for name, (value, can_id, standard) in found.items():
                at = self.index.get(name)
                if at is None:
                    self.index[name] = len(self.names)
                    self.names.append((name, can_id, int(standard)))
                    self.values.append([value, self.tick])
                elif self.values[at][0] != value:
                    self.values[at] = [value, self.tick]
            self.history.append((self.tick, [self._fresh(name, now) for name in CHARTED]))
            if now - self.rate_from[1] >= 1:
                self.rate = round((self.total - self.rate_from[0]) / (now - self.rate_from[1]))
                self.rate_from = (self.total, now)
            self.news.notify_all()

    def _fresh(self, name: str, now: float) -> float | None:
        """None leaves a gap in the chart instead of a flat line."""
        at = self.index.get(name)
        if at is None or now - self.seen[self.names[at][1:]][1] > 1:
            return None
        return self.values[at][0]

    def status(self) -> dict:
        log = self.recorder
        return {"source": self.source, "problem": self.problem, "link": self.link, "rate": self.rate,
                "total": self.total, "lost": self.lost, "bus_errors": self.bus_errors, "bad": self.bad,
                "log": log.name if log else "", "log_error": log.error if log else ""}

    def message(self, since: int, history_since: int, names: int) -> tuple[dict, int, int]:
        """What a page is missing. Call with news held."""
        out = {
            "n": self.tick, "names": self.names[names:],
            "v": {i: v for i, (v, changed) in enumerate(self.values) if changed > since},
            "h": [row for tick, row in self.history if tick > history_since],
        }
        if since == 0 or self.tick // 5 != since // 5:       # once a second
            now = time.monotonic()
            out["status"] = self.status()
            out["ids"] = [[i, int(std), n, round(now - at, 1), data.hex().upper(), NAMES.get(i if std else i | 1 << 31, "")]
                          for (i, std), (n, at, data) in sorted(self.seen.copy().items())]
        return out, self.tick, len(self.names)


# ---- where the messages come from ----

class Trouble(Exception):
    """No adapter, or not safe to use. Shown on the page, tried again."""


def ip(*words: str) -> str:
    try:
        done = subprocess.run(["ip", *words], capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise Trouble(f"ip: {error}") from error
    if done.returncode:
        raise Trouble(f"ip {' '.join(words)}: {done.stderr.strip()}")
    return done.stdout


def is_listen_only(shown: str) -> bool:
    """shown: what `ip -details -json link show can0` prints."""
    try:
        data = json.loads(shown)[0]["linkinfo"]["info_data"]
        return "LISTEN-ONLY" in data["ctrlmode"] and data["bittiming"]["bitrate"] == BITRATE
    except (ValueError, LookupError, TypeError):
        return False


def read_socketcan(car: Car, name: str) -> None:
    """CANable with candleLight firmware, or any other adapter that shows up as can0."""
    ip("link", "set", name, "down")
    ip("link", "set", name, "type", "can", "bitrate", str(BITRATE), "listen-only", "on")
    ip("link", "set", name, "up")
    if not is_listen_only(ip("-details", "-json", "link", "show", name)):
        ip("link", "set", name, "down")
        raise Trouble(f"{name} did not go to listen-only at 1 Mbit/s, so it is off")
    frame, so_rxq_ovfl, before = struct.Struct("=IB3x8s"), 40, car.lost
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
        can.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        can.setsockopt(socket.SOL_SOCKET, so_rxq_ovfl, 1)
        can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, socket.CAN_ERR_MASK)
        can.settimeout(1)
        can.bind((name,))
        car.link, car.problem = f"{name}, listen-only", ""
        while True:
            try:
                raw, extra, _, _ = can.recvmsg(frame.size, 64)
            except socket.timeout:
                if not Path("/sys/class/net", name).exists():
                    raise Trouble("the CAN adapter was unplugged") from None
                continue
            for level, kind, value in extra:
                if level == socket.SOL_SOCKET and kind == so_rxq_ovfl:
                    car.lost = before + struct.unpack("=I", value[:4])[0]
            word, dlc, data = frame.unpack(raw)
            if word & socket.CAN_ERR_FLAG:
                car.bus_errors += 1
                continue
            standard, remote = not word & socket.CAN_EFF_FLAG, bool(word & socket.CAN_RTR_FLAG)
            car.feed(word & (socket.CAN_SFF_MASK if standard else socket.CAN_EFF_MASK),
                     b"" if remote else data[:min(dlc, 8)], standard, remote, min(dlc, 8))


SLCAN = re.compile(rb"(?:([tr])([0-7][0-9A-F]{2})|([TR])([01][0-9A-F]{7}))([0-8])((?:[0-9A-F]{2})*)", re.I)


def parse_slcan(line: bytes) -> tuple[int, bytes, bool, bool, int] | None:
    """One line of the CANable's own firmware, as the arguments of feed()."""
    match = SLCAN.fullmatch(line)
    if not match:
        return None
    kind, dlc = match[1] or match[3], int(match[5])
    data, remote = bytes.fromhex(match[6].decode()), kind in b"rR"
    if len(data) != (0 if remote else dlc):
        return None
    return int(match[2] or match[4], 16), data, kind in b"tr", remote, dlc


def read_slcan(car: Car, port: str) -> None:
    """CANable with the firmware it is sold with: a serial port with text lines."""
    import termios
    import tty
    try:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError as error:
        raise Trouble(f"{port}: {error.strerror}") from error
    try:
        tty.setraw(fd)
        # Close, 1 Mbit/s, silent mode, open. Nothing else is ever written to the adapter.
        for command in (b"C\r", b"S8\r", b"M1\r", b"O\r"):
            os.write(fd, command)
            time.sleep(0.05)
            if command == b"C\r":
                termios.tcflush(fd, termios.TCIFLUSH)
        car.link, car.problem = f"{Path(port).name[:40]}, silent mode (this firmware can't confirm it)", ""
        rest = b""
        while True:
            if not select.select([fd], [], [], 1)[0]:
                if not os.path.exists(port):
                    raise Trouble("the CAN adapter was unplugged")
                continue
            chunk = os.read(fd, 65536)
            if not chunk:
                raise Trouble("the CAN adapter was unplugged")
            *lines, rest = (rest + chunk).replace(b"\a", b"").split(b"\r")
            rest = rest[-64:]
            for line in lines:
                message = parse_slcan(line)
                if message:
                    car.feed(*message)
                elif line[:1] in b"tTrR" and line:
                    car.lost += 1                       # a cut line
    finally:
        os.close(fd)


def read_replay(car: Car, path: Path) -> None:
    raw = path.read_bytes()
    if raw[:7] != b"DERCAN1":
        raise SystemExit(f"{path} is not a CAN log of the ECU or the Pi")
    car.link, car.problem = path.name, ""
    start, first = time.monotonic(), None
    for ts, _, can_id, dlc, flags, data in iter_records(raw):
        first = ts if first is None else first
        ahead = (ts - first) / 1000 - (time.monotonic() - start)
        if ahead > 0:
            time.sleep(ahead)
        remote = bool(flags & REMOTE)
        car.feed(can_id, b"" if remote else data[:dlc], bool(flags & STANDARD), remote, dlc)
    car.problem = "end of the log"


def find_adapter() -> tuple[str, str]:
    cans = sorted(p.name for p in Path("/sys/class/net").glob("can[0-9]*"))
    if cans:
        return "can", cans[0]
    ports = sorted(p for p in glob.glob("/dev/serial/by-id/*") if re.search("can(able|tact)", p, re.I))
    if ports:
        return "serial", ports[0]
    raise Trouble("no CAN adapter on USB")


def read_forever(car: Car, port: str | None) -> None:
    """The adapter can be plugged in late, pulled out or reset: always try again."""
    while True:
        try:
            kind, name = ("serial" if "/" in port else "can", port) if port else find_adapter()
            (read_slcan if kind == "serial" else read_socketcan)(car, name)
        except (Trouble, OSError) as error:
            text = str(error)
            if text != car.problem:
                print(text, flush=True)
            car.link, car.problem = "", text
        time.sleep(2)


# ---- the web page ----

class Page(BaseHTTPRequestHandler):
    car: Car
    logs: Path | None
    protocol_version = "HTTP/1.1"
    timeout = 10            # a phone that went out of range must not keep its thread

    def do_GET(self) -> None:
        path = self.path.split("?")[0]
        try:
            if path == "/":
                self.reply("text/html; charset=utf-8", (HERE / "page.html").read_bytes())
            elif path == "/stream":
                self.stream()
            elif path == "/logs":
                self.reply("application/json", json.dumps(self.log_list()).encode())
            elif self.logs and re.fullmatch(r"/logs/PI\d+\.BIN", path):
                self.download(self.logs / path[6:])
            else:
                self.send_error(404)
        except OSError:                 # includes a connection that is gone
            self.close_connection = True

    def reply(self, kind: str, body: bytes) -> None:
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_list(self) -> list:
        files = self.logs.glob("PI[0-9]*.BIN") if self.logs else ()
        return [[p.name, p.stat().st_size, int(p.stat().st_mtime)] for p in sorted(files, reverse=True)]

    def download(self, path: Path) -> None:
        if not path.is_file():
            return self.send_error(404)
        with path.open("rb") as stream:
            left = os.fstat(stream.fileno()).st_size    # the newest one still grows
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(left))
            self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
            self.end_headers()
            while left > 0 and (block := stream.read(min(left, 65536))):
                self.wfile.write(block)
                left -= len(block)

    def stream(self) -> None:
        """Server-sent events. A slow link gets fewer, larger updates instead of a growing queue."""
        car = self.car
        self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32768)
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        boot, _, tick = self.headers.get("Last-Event-ID", "").partition("-")
        history = int(tick) if boot == car.boot and tick.isdigit() else 0
        since = names = 0
        first = {"boot": car.boot, "charted": CHARTED, "tick_s": TICK_S, "resumed": history > 0}
        while True:
            with car.news:
                if not car.news.wait_for(lambda: car.tick > since, 5):
                    continue
                out, since, names = car.message(since, history, names)
            history = since
            out |= first
            first = {}
            text = json.dumps(out, separators=(",", ":"), allow_nan=False)
            self.wfile.write(f"id: {car.boot}-{since}\ndata: {text}\n\n".encode())

    def log_message(self, *_: object) -> None:
        pass


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address) -> None:
        if not isinstance(sys.exc_info()[1], OSError):
            super().handle_error(request, client_address)


def tick_forever(car: Car) -> None:
    due = time.monotonic()
    while True:
        car.step()
        due = max(due + TICK_S, time.monotonic())
        time.sleep(max(0.0, due - time.monotonic()))


def serve(car: Car, logs: Path | None, port: int) -> Server:
    handler = type("CarPage", (Page,), {"car": car, "logs": logs})
    server = Server(("", port), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=tick_forever, args=(car,), daemon=True).start()
    return server


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--adapter", help="can0 or /dev/ttyACM0, if it does not find the right one")
    parser.add_argument("--logs", type=Path, default=Path("can-logs"), help="folder of the logs")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--replay", type=Path, help="play this log instead of reading the car")
    args = parser.parse_args()

    recorder = None if args.replay else Recorder(args.logs)
    car = Car(recorder)
    car.source = "replay" if args.replay else "car"
    signal.signal(signal.SIGTERM, signal.default_int_handler)      # systemctl stop: finish the log
    server = serve(car, None if args.replay else args.logs, args.port)
    print(f"page on http://localhost:{args.port}", flush=True)
    try:
        if args.replay:
            read_replay(car, args.replay)
            threading.Event().wait()
        read_forever(car, args.adapter)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        if recorder:
            recorder.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
