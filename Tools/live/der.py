#!/usr/bin/env python3
"""Values of the car on a laptop with a USB CAN adapter. It only reads: nothing on the car changes.

  der live                          everything that is on the bus anyway
  der live torque pack              only names with "torque" or "pack" in them
  der live --log CAN042.BIN         play a log of the ECU or the Pi, --speed 10 for ten times as fast
  der live --csv run.csv            also save every value to a file
"""
import argparse
import csv
import os
import shutil
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bus  # noqa: E402
from values import values_of  # noqa: E402

DRAW_S = 0.2
OLD_S = 1.0         # a value without news for this long is marked


def show(number):
    return f"{number:.6g}" if isinstance(number, float) else str(number)


class Csv:
    """time, name, value: one row for each value that came in."""

    def __init__(self, path):
        self.file = open(path, "w", newline="") if path else None
        self.rows = csv.writer(self.file) if self.file else None
        if self.rows:
            self.rows.writerow(["time_s", "name", "value"])

    def add(self, now, name, value):
        if self.rows:
            self.rows.writerow([f"{now:.3f}", name, show(value)])

    def close(self):
        if self.file:
            self.file.close()


class Screen:
    """A table that stays in place. Not a terminal: nothing until the end, then the table once."""

    def __init__(self, title):
        self.title, self.next, self.live = title, 0.0, sys.stdout.isatty()
        if self.live and os.name == "nt":
            os.system("")           # lets the Windows console move the cursor

    def draw(self, values, now, last=False):
        """values: name to (value, time)."""
        if not last and (not self.live or time.monotonic() < self.next):
            return
        self.next = time.monotonic() + DRAW_S
        size = shutil.get_terminal_size()
        rows = [f"{name:<52} {show(v):>14}{'  old' if now - at > OLD_S else ''}" for name, (v, at) in sorted(values.items())]
        room = size.lines - 3
        if self.live and not last:
            more = len(rows) - room
            rows = [r[:size.columns - 1] for r in rows[:room]] + ([f"... {more} more, give a name to see fewer"] if more > 0 else [])
            print("\x1b[H" + "".join(r + "\x1b[K\n" for r in [f"{self.title}  {now:.1f} s", *rows]) + "\x1b[J", end="", flush=True)
        else:
            print("\n".join(rows))


def live(args):
    wanted = [w.lower() for w in args.names]
    source = None if args.log else bus.Adapter(args.interface, args.channel)
    messages = bus.play(args.log, args.speed) if args.log else iter(lambda: source.receive(DRAW_S), 0)
    screen, log, latest, now = Screen(args.log or source.name), Csv(args.csv), {}, 0.0
    begin, unknown = time.monotonic(), set()
    try:
        for message in messages:
            if message is not None:
                now, can_id, data = message
                found = values_of(can_id, data)
                if not found:
                    unknown.add(can_id)
                for name, value in found.items():
                    if not wanted or any(w in name.lower() for w in wanted):
                        latest[name] = value, now
                        log.add(now, name, value)
            elif source:
                now = time.monotonic() - source.begin
            screen.draw(latest, now)
            if args.seconds and time.monotonic() - begin > args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        if source:
            source.close()
    screen.draw(latest, now, last=True)
    if not latest:
        print("no such value in the log" if args.log else "nothing on the bus: check the wires, the 1 Mbit/s and that a board is on")
    if unknown:
        print("no names for: " + ", ".join(f"0x{i:X}" for i in sorted(unknown)))
    return 0 if latest else 1


def main(argv=None):
    parser = argparse.ArgumentParser(prog="der", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    adapter = argparse.ArgumentParser(add_help=False)
    adapter.add_argument("--interface", help="slcan, gs_usb, socketcan ... of python-can. Without it: the first CANable")
    adapter.add_argument("--channel", help="COM5, /dev/ttyACM0, can0 ...")
    adapter.add_argument("--csv", help="also save every value to this file")
    adapter.add_argument("--seconds", type=float, help="stop after this time")
    p = commands.add_parser("live", parents=[adapter], help="the messages that are on the bus anyway")
    p.add_argument("names", nargs="*", help="show only names with one of these in them")
    p.add_argument("--log", help="play this CAN###.BIN instead of an adapter")
    p.add_argument("--speed", type=float, default=1.0, help="of the log: 1 as recorded, 0 as fast as it goes")
    p.set_defaults(run=live)
    args = parser.parse_args(argv)
    return args.run(args)


if __name__ == "__main__":
    sys.exit(main())
