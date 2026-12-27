#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""event_summary.py, read_crash.py and the crash and watchdog frames of decode_can_log.py."""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ROOT / "Tools/logs"))
sys.dont_write_bytecode = True
import decode_can_log as decode  # noqa: E402
import event_summary  # noqa: E402
import read_crash  # noqa: E402

f = decode.decode_fields(0x69D, bytes((0x24, 0, 0, 0, 12, 3, 7, 0x0A)))
assert f["last_panic"] == "stack overflow" and f["reset_flags"] == "0x24000000"
assert f["panic_count"] == 3 and f["bms_ok"] == 1 and f["bms_output_inhibit"] == 1 and f["panic_active"] == 0
f = decode.decode_fields(0x69E, bytes((7, 4, 0x01, 0x02, 0, 5, 0, 12)))
assert f["feeding"] == 1 and f["last_block_reason"] == "task stopped"
assert (f["feed_count"], f["block_count"], f["since_last_feed_0p1s"]) == (258, 5, 12)
f = decode.decode_fields(0x6C3, bytes((0xB3, 0x01, 0x01, 0x10, 0x81, 0x12, 14, 9)))
assert f["blockers"] == ["voltage", "temperature", "hard fault"] and f["place"] == "cell"
assert f["segment"] == 2 and f["index"] == 14 and f["bms_ok"] == 1 and f["limit_held"] == 1
f = decode.decode_fields(0x6C6, bytes((0x32, 1, 0x13, 0x88, 0xFF, 0xCE, 0x0C, 0x80)))
assert f == {"sequence": 3, "chip": "segment 3", "supply_mV": 5000, "temp_0p1C": -50, "digital_mV": 3200}, f
f = decode.decode_fields(0x6C6, bytes((0x34, 0x20, 0, 0, 0, 0, 0, 7)))
assert f["supply_mV"] is None and f["dips"] == 7 and f["reset_reason"] == "brown-out", f
f = decode.decode_fields(0x6C4, bytes((0x12, 5, 255, 0, 2, 4, 7, 0x8D)))
assert f == {"sequence": 1, "bus_off": 2, "bad_replies": [5, 255, 0, 2], "spi_errors": 4, "bad_current": 7,
             "changed_register": 13, "brownout_level": "level 3"}

f = decode.decode_fields(0x68C, bytes((0xFF, 0x9C, 3, 9, 0, 100, 0, 200)))
assert f == {"pack_current_a": -10.0, "valid": 1, "sequence": 9, "average_20ms_a": 10.0, "rms_20ms_a": 20.0}, f
assert "rms_20ms_a" not in decode.decode_fields(0x68C, bytes((0, 0, 1, 9, 0, 0, 0, 0)))
f = decode.decode_fields(0x6C7, bytes((0x51, 14210 >> 8, 14210 & 255, 0, 60, 0, 58, 0x12)))
assert (f["peak"], f["hz"], f["mv_50a"], f["verdict"], f["out_of_range_50a"]) == (2, 14210, 6.0, "pickup", 1), f
assert decode.noise_words(f, None, None) == "14.2 kHz, pickup, 6 mV"
assert decode.noise_words(f, 350.0, 14) == "14.2 kHz, pickup, 6 mV, the inverter's 14 kHz"
assert decode.noise_words(f | {"hz": 28100}, None, 14).endswith("twice the inverter's 14 kHz")
assert decode.noise_words(f | {"hz": 702, "verdict": "real"}, 350.0, 14) == "702 Hz, real, 6 mV, 2 x the motor's 350 Hz"
f = decode.decode_fields(0x6C7, bytes((0x53, 0, 81, 1, 0, 0, 161, 9)))
assert f["rms_mv_50a_1_to_10kHz"] == 1.0 and f["rms_mv_800a_10_to_50kHz"] == 100.0 and f["stream_starts"] == 9, f
f = decode.decode_fields(0x6C8, bytes((4, 5, 0x01, 0x0B, 0x00, 0xFA, 1, 0)))
assert f == {"task": "estimator", "math_errors": ["not a number", "too large"], "cpu_pct": 26.7,
             "longest_ms": 2.5, "stack_free_words": 256}, f
assert decode.decode_fields(0x6F2, bytes((9, 0, 0, 0, 0, 0, 0, 0)))["task"] == "logger"
f = decode.decode_fields(0x6F3, bytes((7, 1, 2, 3, 4, 5, 6, 7)))
assert (f["stuff"], f["form"], f["ack"], f["bit"], f["crc"], f["receive_errors"]) == (1, 2, 3, 4, 5, 7)
f = decode.decode_fields(0x6C5, bytes((7, 1, 0x02, 0x02, 0x04, 0x80, 0x01, 0x20)))
assert f["calls"] == ["0x08020204", "0x00000120"], f

with tempfile.TemporaryDirectory() as td:
    logs = Path(td)
    head = "ms,event,value,detail,duration_ms,would_shut_down\r\n"
    (logs / "EVT000.CSV").write_text(head +
        "1500,START,0,logger_active,,\r\n"
        "2000,CAN_FAULT,0,start,0,0\r\n2300,CAN_FAULT,0,end,200,0\r\n"
        "3000,CAN_FAULT,0,start,0,0\r\n6100,CAN_FAULT,0,end,3000,1\r\n"
        "7000,AMS_VOLTAGE,1,start;cell segment 3 number 15;reason 9,0,1\r\n"
        "9000,MARK,1,operator_marker,,\r\n", newline="")
    (logs / "EVT001.CSV").write_text(head +
        "15000,START,1,logger_active,,\r\n15020,LOG_GAP,6000,x,,\r\n"
        "15040,AMS_VOLTAGE,1,active,8040,1\r\n16140,AMS_VOLTAGE,1,end,9040,1\r\n"
        "17000,CAN_FAULT,0,sta", newline="")   # cut short
    table = {line[0]: line[1:] for line in event_summary.summarize(sorted(logs.glob("EVT*.CSV")))}
    assert table["CAN_FAULT"] == (3, 3200, 3000, 1), table
    assert table["AMS_VOLTAGE"] == (1, 3100, 9040, 1 + 1), table
    names = [line[0] for line in event_summary.summarize([logs / "EVT000.CSV"])]
    assert names[0] == "CAN_FAULT"

    # Two boards, one firmware file each.
    build = shutil.which("arm-none-eabi-gcc") is not None
    crc = {"ams": 0x11111111, "ecu": 0x22222222}
    address = {"ams": 0x08020204, "ecu": 0x08020204}
    if build:
        for name in crc:
            source = logs / f"{name}.c"
            source.write_text(f"int {name}_other(int a) {{ return a * {len(name) + ord(name[0])}; }}\n"
                              f"__attribute__((noinline)) int {name}_crashed(volatile int *p)\n"
                              "{\n    *p = 1;\n    return *p + 2;\n}\n")
            subprocess.run(["arm-none-eabi-gcc", "-mcpu=cortex-m7", "-mthumb", "-g", "-O1", "-nostdlib",
                            "-Wl,-Ttext=0x08020200,-e,0,--build-id=none", str(source), "-o",
                            str(logs / f"{name}.elf")], check=True)
            crc[name] = read_crash.firmware_crc(logs / f"{name}.elf")
            symbols = subprocess.run(["arm-none-eabi-nm", str(logs / f"{name}.elf")], check=True,
                                     capture_output=True, text=True).stdout
            address[name] = next(int(line.split()[0], 16) for line in symbols.splitlines()
                                 if line.endswith(f"{name}_crashed")) + 2
    line = (f"board=ECU number=7 kind=crash reason=3 boot=3 up_ms=61234 stuck=0x00000000 "
            f"pc=0x{address['ecu']:08X} lr=0x00000000 cfsr=0x00008200 fw=0x{crc['ecu']:08X} "
            f"detail=0x40000000 reset=0x14 task=CAN_task")
    (logs / "EVT002.CSV").write_text(head + f"1700,ECU_CRASH,7,{line},,\r\n", newline="")
    (logs / "META002.TXT").write_text(f"schema=4\r\nECU_CRASH {line}\r\nECU_CRASH board=ECU numb", newline="")

    # The AMS's watchdog record as CAN frames, sent three times, one frame lost.
    header = bytearray(decode.HEADER_SIZE)
    header[:7] = b"DERCAN1"; header[8] = 1; header[10] = decode.RECORD.size
    words = [(2 << 8 | 4, 9), (0x18, address["ams"]), (0x24, 0), (0x12, 0), (1, crc["ams"]), (4711, 4711), (0, 0)]
    words[5] = (0, 4711)
    raw = bytes(header)
    for copy in range(3):
        for part, (small, word) in enumerate(words):
            if (copy, part) != (0, 3):
                data = bytes((part | copy << 4, 0x34)) + small.to_bytes(2, "big") + word.to_bytes(4, "big")
                raw += decode.RECORD.pack(3000 + 3000 * copy + 50 * part, 1, 0x6C5, 8, 5, data, 0)
    (logs / "CAN002.BIN").write_bytes(raw)

    crashes = read_crash.read_folder(logs)
    assert len(crashes) == 2, crashes
    ams = next(c for c in crashes if c["board"] == "AMS")
    ecu = next(c for c in crashes if c["board"] == "ECU")
    assert (ams["number"], ams["boot"], ams["up_ms"], ams["stuck"]) == (0x1234, 9, 4711, 0x18), ams
    text = read_crash.report(ams, {})
    assert "watchdog reset, task stopped" in text and "stuck task: CAN, logger" in text, text
    assert f"no .elf given for firmware {crc['ams']:08X}" in text, text
    text = read_crash.report(ecu, {})
    assert "ECU crash 7: bus fault" in text and "61.2 s after start 3" in text, text
    assert "running task: CAN_task" in text and "precise data bus" in text, text
    if build:
        run = subprocess.run([sys.executable, "-B", str(ROOT / "Tools/logs/read_crash.py"), str(logs),
                              str(logs / "ecu.elf")], check=True, capture_output=True, text=True).stdout
        assert "ecu_crashed at" in run and "ecu.c:4" in run, run
        assert "ams_crashed" not in run and f"no .elf given for firmware {crc['ams']:08X}" in run, run
        run = subprocess.run([sys.executable, "-B", str(ROOT / "Tools/logs/read_crash.py"), str(logs),
                              str(logs / "ecu.elf"), str(logs / "ams.elf")], check=True,
                             capture_output=True, text=True).stdout
        assert "ecu_crashed at" in run and "ams_crashed at" in run and "2 crashes" in run, run
    else:
        print("SKIP lines from .elf files: no ARM toolchain")
print("PASS event summary, crash list and crash frames")
