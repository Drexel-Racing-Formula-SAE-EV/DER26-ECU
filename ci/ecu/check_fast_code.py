#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Check that the time-critical functions really run from fast memory (ITCM).

    check_fast_code.py <release ELF> [...]

The linker script lists them by name and says nothing when a name matches no function,
which then runs from slower flash. This fails when
  - a listed function ended up in flash,
  - a listed name no longer exists in the source (renamed or removed),
  - a function of the torque path below is in flash without being named here.
A listed function that the compiler built into its caller is fine.
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LINKER_SCRIPT = ROOT / "ECU/board/STM32F767ZITX_FLASH_BOOT.ld"

# Must exist as functions of their own.
ALWAYS_THERE = ("apps_task_fn", "torque_chain_run", "torque_chain_last_check")
# Every function of these files is fast, except the ones named: start-up, bookkeeping,
# the zero that replaces a result that came too late, and the CAN task's copy of the rounding
# (the CAN task itself runs from flash).
FAST_FILES = {
    "app/tasks/apps_task.c": {"apps_task_start", "note_chain_time", "note_torque"},
    "logic/torque/torque_chain.c": {"torque_chain_init", "torque_chain_too_late", "torque_nm_to_0p1nm",
                                    "torque_chain_explain"},
}


def listed_names() -> list[str]:
    text = LINKER_SCRIPT.read_text()
    block = text[text.index(".itcm :"):text.index("} >ITCM")]
    return re.findall(r"\*\(\.text\.(\w+) ", block)


def base_name(symbol: str) -> str:
    return symbol.split(".")[0]


def functions(elf: str) -> list[tuple[str, int, str]]:
    """(name, address, source file) of every function"""
    out = subprocess.run(["arm-none-eabi-nm", "-l", elf], check=True, text=True, capture_output=True).stdout
    found = re.findall(r"^([0-9a-f]+) [tT] (\S+)(?:\t(.*):\d+)?$", out, re.M)
    return [(name, int(address, 16), source) for address, name, source in found]


def missing_in_source(names: list[str]) -> list[str]:
    code = "\n".join(p.read_text(errors="replace") for p in (ROOT / "ECU").rglob("*.[ch]")
                     if "host_tests" not in p.parts)
    words = set(re.findall(r"\b(\w+)\s*\(", code)) | set(re.findall(r"#define\s+\w+\s+(\w+)", code))
    return [n for n in names if n not in words]


def check(elf: str, names: list[str]) -> list[str]:
    symbols = functions(elf)
    start, end = (next(a for n, a, _ in symbols if n == limit) for limit in ("_sitcm", "_eitcm"))
    errors = []
    in_fast = set()
    for name, address, source in symbols:
        base = base_name(name)
        if start <= address < end:
            in_fast.add(base)
            continue
        if name.endswith(".cold"):
            continue
        if base in names:
            errors.append(f"{name} is on the list but runs from flash")
        for path, slow in FAST_FILES.items():
            if source.endswith(path) and base not in slow and base not in names:
                errors.append(f"{name} ({path}) runs from flash: add it to the list in {LINKER_SCRIPT.name}")
    errors += [f"{n} is not in fast memory" for n in ALWAYS_THERE if n not in in_fast]
    if not errors:
        size = int(subprocess.run(["arm-none-eabi-size", "-A", elf], check=True, text=True,
                                  capture_output=True).stdout.split(".itcm")[1].split()[0])
        built_in = [n for n in names if n not in in_fast]
        print(f"PASS fast code: {len(names) - len(built_in)} listed functions in fast memory, "
              f"{len(built_in)} built into their caller or unused, {size} of 16128 bytes")
    return errors


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    names = listed_names()
    errors = [f"{n} is on the list but not in the source" for n in missing_in_source(names)]
    for elf in sys.argv[1:]:
        errors += [f"{elf}: {e}" for e in check(elf, names)]
    for error in errors:
        print(f"ERROR {error}", file=sys.stderr)
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
