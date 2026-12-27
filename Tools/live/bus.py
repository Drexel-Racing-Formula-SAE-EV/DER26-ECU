# Author: Mahad Faisal* (2026)
"""Where the messages come from: a USB CAN adapter through python-can, or a CAN###.BIN log."""
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools/logs"))
from decode_can_log import HEADER_SIZE, RECORD, iter_records  # noqa: E402

BITRATE = 1_000_000
INSTALL = "python-can is missing: python -m pip install python-can pyserial gs_usb"


def play(path, speed):
    """(time in s, id, data) of a log. speed 1 is as recorded, 0 without waiting."""
    raw = Path(path).read_bytes()
    if raw[:7] != b"DERCAN1" or len(raw) < HEADER_SIZE or int.from_bytes(raw[10:12], "little") != RECORD.size:
        sys.exit(f"{path} is not a CAN###.BIN log")
    begin, first = time.monotonic(), None
    for ms, _, can_id, dlc, flags, data in iter_records(raw):
        if flags & 2 or not flags & 1:          # remote or 29-bit id
            continue
        first = ms if first is None else first
        if speed:
            wait = (ms - first) / 1000 / speed - (time.monotonic() - begin)
            if wait > 0:
                yield None                      # a chance to draw before the wait
                time.sleep(wait)
        yield ms / 1000, can_id, data[:min(dlc, 8)]


def find_slcan():
    """The serial port of an adapter with slcan firmware, the one that CANable comes with."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    for port in list_ports.comports():
        if (port.vid, port.pid) in ((0xAD50, 0x60C4), (0x16D0, 0x117E)) or "canable" in (port.description or "").lower():
            return port.device
    return None


class Adapter:
    """interface: slcan (channel COM5 or /dev/ttyACM0), gs_usb (candleLight firmware), socketcan (can0) ..."""

    def __init__(self, interface=None, channel=None):
        try:
            import can
        except ImportError:
            sys.exit(INSTALL)
        self.can = can
        if channel is None and interface in (None, "slcan"):
            channel = find_slcan()
            interface = "slcan" if channel else interface
        interface = interface or ("slcan" if channel and channel.upper().startswith(("COM", "/DEV/")) else "gs_usb")
        options = {"index": 0} if interface == "gs_usb" else {}
        try:
            self.bus = can.Bus(interface=interface, channel=channel or 0, bitrate=BITRATE, **options)
        except Exception as error:      # each driver has its own
            sys.exit(f"no CAN adapter ({interface} {channel or ''}): {error}\nTry --interface slcan --channel COM5")
        self.name = f"{interface} {channel or ''}".strip()
        self.begin = time.monotonic()

    def only(self, ids):
        """receive() gives only these messages."""
        self.bus.set_filters([{"can_id": i, "can_mask": 0x7FF, "extended": False} for i in ids])

    def receive(self, timeout):
        """(time in s, id, data) or None."""
        m = self.bus.recv(timeout)
        if m is None or m.is_extended_id or m.is_remote_frame or m.is_error_frame:
            return None
        return time.monotonic() - self.begin, m.arbitration_id, bytes(m.data)

    def send(self, can_id, data):
        try:
            self.bus.send(self.can.Message(arbitration_id=can_id, data=data, is_extended_id=False), timeout=0.1)
        except self.can.CanError:
            pass            # no board on the bus: the same as a lost message

    def close(self):
        self.bus.shutdown()
