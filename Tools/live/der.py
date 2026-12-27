#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Values of the car on a laptop with a USB CAN adapter. It only reads: nothing on the car changes,
except with hold and bench, which only a bench build of the firmware takes.

  der live                          everything that is on the bus anyway
  der live torque pack              only names with "torque" or "pack" in them
  der live --log CAN042.BIN         play a log of the ECU or the Pi, --speed 10 for ten times as fast
  der live --csv run.csv            also save every value to a file
  der list                          the names of all values that the ECU and the AMS answer to
  der get ecu.apps1 ams.cell_min    these values once. Also "ecu.torque*", or ams for all of it
  der watch ams.bms_ok "cell_*"     the same again and again, --csv run.csv to save them
  der who                           which firmware is on the boards, and whether they fit together
  der events                        what happened on both boards, with start and length. --follow for new ones
  der crash AMS.elf ECU.elf         the last crash of each board, with the lines of the code
  der bus                           bus load, how often each message comes, and what is late or missing
  der hold ecu.coolant_in=60        bench build: hold a value for --seconds 10
  der bench test.toml               bench build: a written test, with a report
"""
import argparse
import csv
import os
import shutil
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ask  # noqa: E402
import boards  # noqa: E402
import bus  # noqa: E402
import busload  # noqa: E402
from values import MESSAGES, values_of  # noqa: E402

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

    def __init__(self, title, old_s=OLD_S):
        self.title, self.old_s, self.next, self.live = title, old_s, 0.0, sys.stdout.isatty()
        if self.live and os.name == "nt":
            os.system("")           # lets the Windows console move the cursor

    def draw(self, values, now, last=False):
        """values: name to (value, time)."""
        if not last and (not self.live or time.monotonic() < self.next):
            return
        self.next = time.monotonic() + DRAW_S
        size = shutil.get_terminal_size()
        rows = [f"{name:<52} {show(v):>14}{'  old' if now - at > self.old_s else ''}" for name, (v, at) in sorted(values.items())]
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


def text(value, number):
    if value.name == "ecu.faults":          # the bits of can/messages.toml have the same order
        return f"0x{number:X}" + "".join(f" {n}" for i, n in enumerate(MESSAGES["ecu_faults"]["fields"]) if i < 25 and number >> i & 1)
    return f"0x{number:X}" if value.unit == "hex" else f"{show(number)} {value.unit}".strip()


def progress(line):
    if sys.stderr.isatty():
        print(f"\r{line}", end="" if not line.endswith("100 %") else "\n", file=sys.stderr, flush=True)


def connect(args, want=None, optional=()):
    """(adapter, link, the values that were asked for). optional: names that older firmware does not have."""
    wanted_names = args.names if want is None else want
    adapter = bus.Adapter(args.interface, args.channel)
    adapter.only([b.back for b in ask.BOARDS])
    link = ask.Link(adapter)
    try:
        # Only the boards that are named, or both
        named = {n.lower().split(".")[0] for n in wanted_names}
        boards = [b for b in ask.BOARDS if b.name in named] if wanted_names and named <= {"ecu", "ams"} else list(ask.BOARDS)
        found, silent = ask.tables(link, boards, progress)
        for board in silent:
            print(f"the {board.name.upper()} does not answer", file=sys.stderr)
        if not found:
            sys.exit("check the wires, the 1 Mbit/s and that the board has a firmware with this table")
        values, wrong = ask.pick(found, wanted_names or [b.name for b in found])
        values += [v for name in optional for v in ask.pick(found, [name])[0]]
        if wrong:
            sys.exit(f"no value {', '.join(wrong)}: der list shows them all")
    except BaseException:
        adapter.close()
        raise
    return adapter, link, values


def per_board(values, question):
    work = {}
    for value in values:
        work.setdefault(value.board, []).append(question(value))
    return work


def names(args):
    adapter, _, values = connect(args)
    adapter.close()
    for value in values:
        print(f"{value.name:<24} {value.unit}".rstrip())
    return 0


def get(args):
    adapter, link, values = connect(args)
    log, found, failed = Csv(args.csv), {}, False
    try:
        for board, result in link.run(per_board(values, ask.read)):
            if isinstance(result, ask.Silent):
                print(f"the {board.name.upper()} stopped answering", file=sys.stderr)
                failed = True
            elif board:
                found[result[0].name] = result[1]
                log.add(time.monotonic() - adapter.begin, result[0].name, result[1])
    finally:
        log.close()
        adapter.close()
    for value in values:
        if value.name in found:
            print(f"{value.name:<24} {text(value, found[value.name])}")
    return int(failed)


def rounds(values, every):
    """Questions without end: all values, and once every 5 s whether the table is still the same."""
    checked = 0.0
    while True:
        begin = time.monotonic()
        if begin - checked > 5:
            checked = begin
            yield ask.ask(ask.TABLE)
        for value in values:
            yield ask.read(value)
        while time.monotonic() - begin < every:
            yield None


def watch(args):
    adapter, link, values = connect(args)
    log, latest, table = Csv(args.csv), {}, {}
    screen = Screen(adapter.name, OLD_S + 2 * args.every + len(values) / 10)    # a round takes longer with more values
    by_board = {}
    for value in values:
        by_board.setdefault(value.board, []).append(value)
    now = begin = time.monotonic() - adapter.begin
    try:
        for board, result in link.run({b: rounds(v, args.every) for b, v in by_board.items()}, forever=True):
            now = time.monotonic() - adapter.begin
            if board and not isinstance(result, ask.Silent):
                if result[0] == ask.TABLE:
                    if table.setdefault(board, result[1]) != result[1]:
                        sys.exit(f"the {board.name.upper()} has another firmware now: start der watch again")
                else:
                    value, number = result
                    latest[value.name] = text(value, number), now
                    log.add(now, value.name, number)
            screen.draw(latest, now)
            if args.seconds and now - begin > args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        adapter.close()
    screen.draw(latest, now, last=True)
    return 0 if latest else 1


def main(argv=None):
    parser = argparse.ArgumentParser(prog="der", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    adapter = argparse.ArgumentParser(add_help=False)
    adapter.add_argument("--interface", help="slcan, gs_usb, socketcan ... of python-can. Without it: the first CANable")
    adapter.add_argument("--channel", help="COM5, /dev/ttyACM0, can0 ...")
    saving = argparse.ArgumentParser(add_help=False)
    saving.add_argument("--csv", help="also save every value to this file")
    ending = argparse.ArgumentParser(add_help=False)
    ending.add_argument("--seconds", type=float, help="stop after this time")
    p = commands.add_parser("live", parents=[adapter, saving, ending], help="the messages that are on the bus anyway")
    p.add_argument("names", nargs="*", help="show only names with one of these in them")
    p.add_argument("--log", help="play this CAN###.BIN instead of an adapter")
    p.add_argument("--speed", type=float, default=1.0, help="of the log: 1 as recorded, 0 as fast as it goes")
    p.set_defaults(run=live)
    for name, run, more, parents, title in (
            ("list", names, "*", [], "the names of all values that the boards answer to"),
            ("get", get, "+", [saving], "values once"),
            ("watch", watch, "+", [saving, ending], "values again and again")):
        p = commands.add_parser(name, parents=[adapter, *parents], help=title)
        p.add_argument("names", nargs=more, help='ams.cell_min, cell_min, "ecu.torque*", or ecu or ams for all of it')
        p.set_defaults(run=run)
        if run is watch:
            p.add_argument("--every", type=float, default=0.0, help="seconds between two rounds, without it as fast as it goes")
    boards.add_commands(commands, adapter, connect, text)
    busload.add_command(commands, adapter, saving)
    args = parser.parse_args(argv)
    try:
        return args.run(args)
    except ValueError as error:
        sys.exit(str(error))


if __name__ == "__main__":
    sys.exit(main())
