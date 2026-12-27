#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Self-contained regression test for Tools/logs/decode_can_log.py."""
from __future__ import annotations

import csv
import json
import re
import runpy
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
DECODER = ROOT / "Tools/logs/decode_can_log.py"
RECORD = struct.Struct("<IIIBB8sH")


def rec(ts: int, seq: int, can_id: int, payload: bytes) -> bytes:
    payload = payload.ljust(8, b"\x00")[:8]
    flags = 1 | 4 | 16  # standard, known AMS, parsed
    return RECORD.pack(ts, seq, can_id, 8, flags, payload, 0)


header = bytearray(32)
header[:7] = b"DERCAN1"
header[8] = 1
header[10:12] = RECORD.size.to_bytes(2, "little")
header[12:15] = bytes((2, 8, 0))
raw = bytes(header)
raw += rec(100, 1, 0x6AD, bytes((1, 9, 0, 1)) + (1234).to_bytes(4, "big"))
raw += rec(101, 2, 0x6A0, bytes(((9 << 3) | 2, 0)) + (3500).to_bytes(2, "big") + (0).to_bytes(2, "big") + (0xFFFF).to_bytes(2, "big"))
raw += rec(102, 3, 0x6A1, bytes(((9 << 3) | 2, 0)) + (225).to_bytes(2, "big", signed=True) + (-50).to_bytes(2, "big", signed=True) + (-32768).to_bytes(2, "big", signed=True))
raw += rec(103, 4, 0x6AE, (125).to_bytes(2, "big", signed=True) + (-120).to_bytes(2, "big", signed=True) + (120).to_bytes(2, "big") + (121).to_bytes(2, "big"))
raw += rec(104, 5, 0x6AF, bytes((0x7F, 4, 0, 6)) + (55).to_bytes(2, "big") + (20).to_bytes(2, "big"))
raw += rec(105, 6, 0x6B0, (-123456).to_bytes(4, "big", signed=True) + (-321).to_bytes(2, "big", signed=True) + bytes((2, 1)))
raw += rec(106, 7, 0x6B2, bytes((0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08)))
raw += rec(107, 8, 0x6B3, (3).to_bytes(2, "big") + (9).to_bytes(2, "big") + (2).to_bytes(2, "big") + bytes((4, 0x0B)))
raw += rec(108, 9, 0x6B4, bytes((2, 0x17)) + (12).to_bytes(2, "big", signed=True) + (-25).to_bytes(2, "big", signed=True) + (0x5678).to_bytes(2, "big"))
raw += rec(109, 10, 0x6F0, bytes((4, 0x22, 0x33, 0x0F)) + (7).to_bytes(2, "big") + (99).to_bytes(2, "big"))
raw += rec(110, 11, 0x6B5, bytes((3, 17)) + (8123).to_bytes(2, "big") + (45).to_bytes(2, "big", signed=True) + (-12).to_bytes(2, "big", signed=True))
raw += rec(111, 12, 0x6B6, bytes((3, 17)) + (55400).to_bytes(2, "big") + (55380).to_bytes(2, "big") + (20).to_bytes(2, "big", signed=True))
raw += rec(112, 13, 0x6B7, bytes((3, 17)) + (100).to_bytes(2, "big") + (200).to_bytes(2, "big") + (300).to_bytes(2, "big"))
raw += rec(113, 14, 0x6B8, bytes((3, 17)) + (4200).to_bytes(2, "big") + (11500).to_bytes(2, "big") + bytes((87, 0x2B)))
raw += rec(114, 15, 0x6B9, bytes((3, 0x80 | 17)) + (222).to_bytes(2, "big") + (333).to_bytes(2, "big") + bytes((4, 2)))
raw += rec(115, 16, 0x6BA, bytes((2, 17)) + (760).to_bytes(2, "big", signed=True) + (700).to_bytes(2, "big", signed=True) + (650).to_bytes(2, "big", signed=True))
raw += rec(116, 17, 0x6BB, bytes((2, 17)) + (-400).to_bytes(2, "big", signed=True) + (-350).to_bytes(2, "big", signed=True) + (-300).to_bytes(2, "big", signed=True))
raw += rec(117, 18, 0x6BC, bytes((2, 17, 1, 3, 14, 2, 4, 0)))
raw += rec(118, 19, 0x6BD, bytes((0, 3)) + (4321).to_bytes(2, "big") + (650).to_bytes(2, "big", signed=True) + (9000).to_bytes(2, "big"))
raw += rec(119, 20, 0x6BE, bytes((2, 3)) + (720).to_bytes(2, "big") + (800).to_bytes(2, "big") + (0x1234).to_bytes(2, "big"))
raw += rec(120, 21, 0x6B7, bytes((3, 0x40 | 17)) + (400).to_bytes(2, "big") + (500).to_bytes(2, "big") + (6).to_bytes(2, "big"))
raw += rec(121, 22, 0x6B7, bytes((3, 0x80 | 17)) + (7).to_bytes(2, "big") + (8).to_bytes(2, "big") + (900).to_bytes(2, "big"))
raw += rec(122, 23, 0x6B8, bytes((3, 0x80 | 17)) + (4100).to_bytes(2, "big") + (12).to_bytes(2, "big") + (0x0200).to_bytes(2, "big"))
raw += rec(123, 24, 0x6C1, bytes((0x0F, 0x2A, 3, 2, 0x02, 0x3D, 0x27, 0x1E)))
raw += rec(124, 25, 0x6C1, bytes((0x00, 0x2B)) + b"\xff" * 6)
raw += rec(125, 26, 0x6C2, bytes((7, 4, 4, 1, 4, 6, 1, 0)))
raw += rec(126, 27, 0x6C2, bytes((8, 9, 3, 0xFF, 0xFF, 6, 2, 0)))

with tempfile.TemporaryDirectory() as td:
    directory = Path(td)
    binary = directory / "CAN000.BIN"
    output = directory / "decoded.csv"
    binary.write_bytes(raw)
    subprocess.run([sys.executable, str(DECODER), str(binary), "-o", str(output)], check=True, capture_output=True, text=True)

    with output.open(newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 27
    assert rows[1]["id_name"] == "AMS_LOG_CELL_DETAIL"
    assert '"cell0_mV":3500' in rows[1]["decoded_fields_json"]
    assert json.loads(rows[1]["decoded_fields_json"])["cell1_mV"] is None
    assert rows[6]["id_name"] == "AMS_ESTIMATOR_V4"
    assert rows[7]["id_name"] == "AMS_LOG_TX_SCHEDULER"
    assert '"protected_deadline_miss":3' in rows[7]["decoded_fields_json"]
    assert '"tx_latched_inhibit":1' in rows[7]["decoded_fields_json"]
    assert rows[8]["id_name"] == "AMS_ESTIMATOR_VOLTAGE_COMPARE"
    assert '"avg8_minus_raw_mV":12' in rows[8]["decoded_fields_json"]
    assert '"iir_minus_raw_mV":-25' in rows[8]["decoded_fields_json"]
    assert rows[9]["id_name"] == "ECU_AMS_DIAG_FEEDBACK"
    assert '"authority_valid":1' in rows[9]["decoded_fields_json"]
    assert '"uptime_counter":99' in rows[9]["decoded_fields_json"]
    assert rows[10]["id_name"] == "AMS_TUNING_EKF_STATE"
    assert '"soc_0p01pct":8123' in rows[10]["decoded_fields_json"]
    assert rows[19]["id_name"] == "AMS_TUNING_FUSE_LIMIT"
    assert '"sop_reason_flags_low16":4660' in rows[19]["decoded_fields_json"]
    assert '"measurement_r_1e9":500' in rows[20]["decoded_fields_json"]
    assert '"fault_flags_low16":8' in rows[21]["decoded_fields_json"]
    assert '"reference_r0_uohm":4100' in rows[22]["decoded_fields_json"]
    assert rows[23]["id_name"] == "AMS_CELL_INFO"
    assert json.loads(rows[23]["decoded_fields_json"]) == {
        "sequence": 42, "chip_resets": 3, "chain_restarts": 2, "weak_0p1pct": 573,
        "weak_seg": 2, "weak_cell": 7, "weak_held": 0, "parallel_warn": 1,
        "parallel_seg": 1, "parallel_cell": 14}
    unknown = json.loads(rows[24]["decoded_fields_json"])
    assert unknown.pop("sequence") == 43 and set(unknown.values()) == {None}
    assert rows[25]["id_name"] == "AMS_CHIP_RESET"
    assert json.loads(rows[25]["decoded_fields_json"]) == {
        "sequence": 7, "chip_mask": 4, "full_restart": 0, "bms_ok_dropped": 0,
        "duration_ms": 260, "quiet_recoveries": 6, "full_restarts": 1}
    running = json.loads(rows[26]["decoded_fields_json"])
    assert running["full_restart"] == 1 and running["bms_ok_dropped"] == 1
    assert running["duration_ms"] is None and running["full_restarts"] == 2

    with (directory / "decoded_ams_cells.csv").open(newline="") as f:
        cells = list(csv.DictReader(f))
    assert len(cells) == 3
    assert cells[0]["logger_sequence"] == "9"
    assert cells[0]["measurement_sequence"] == "1234"
    assert cells[0]["millivolts"] == "3500"
    assert cells[0]["segment"] == "2"
    assert cells[1]["millivolts"] == "" and cells[1]["valid"] == "0"
    assert cells[2]["valid"] == "0"

    with (directory / "decoded_ams_temps.csv").open(newline="") as f:
        temps = list(csv.DictReader(f))
    assert temps[0]["segment"] == "2"
    assert temps[0]["temp_0p1C"] == "225"
    assert temps[1]["temp_0p1C"] == "-50"
    assert temps[2]["valid"] == "0"

    with (directory / "decoded_ams_apm.csv").open(newline="") as f:
        apm = list(csv.DictReader(f))
    assert len(apm) == 3
    assert apm[0]["i1_0p01A"] == "125"
    assert apm[1]["device_id"] == "6"
    assert apm[2]["i1_raw"] == "-123456"

    with (directory / "decoded_ams_ekf.csv").open(newline="") as f:
        ekf = list(csv.DictReader(f))
    assert len(ekf) == 3
    assert ekf[0]["segment"] == "3" and ekf[0]["vp1_mV"] == "45"
    assert ekf[2]["measurement_sequence_low16"] == "222"

    with (directory / "decoded_ams_ekf_cov.csv").open(newline="") as f:
        cov = list(csv.DictReader(f))
    assert len(cov) == 3 and cov[0]["p_vp2_1e9"] == "300"
    assert cov[1]["measurement_r_1e9"] == "500"
    assert cov[2]["innovation_reject_count_low16"] == "7"

    with (directory / "decoded_ams_soh.csv").open(newline="") as f:
        soh = list(csv.DictReader(f))
    assert len(soh) == 2
    assert soh[0]["r0_uohm"] == "4200" and soh[0]["confidence_pct"] == "87"
    assert soh[1]["reference_r0_uohm"] == "4100"

    with (directory / "decoded_ams_sop.csv").open(newline="") as f:
        sop = list(csv.DictReader(f))
    assert len(sop) == 3
    assert sop[0]["final_discharge_0p1A"] == "650"
    assert sop[1]["final_charge_0p1A"] == "-300"

    with (directory / "decoded_ams_fuse.csv").open(newline="") as f:
        fuse = list(csv.DictReader(f))
    assert len(fuse) == 2
    assert fuse[0]["utilization_1e4"] == "4321"
    assert fuse[1]["hardware_cap_0p1A"] == "800"

    # The ECU###.CSV summary, with the column names the firmware writes.
    source = (ROOT / "ECU/app/logging/ecu_log_row.c").read_text()
    text = source.split("ecu_log_row_header[] =", 1)[1].split(";", 1)[0]
    names = "".join(re.findall(r'"([^"]*)"', text)).replace("\\r\\n", "").split(",")
    assert names[-6:] == ["acc_x_mg", "acc_y_mg", "acc_z_mg", "gyro_x_0p1dps", "gyro_y_0p1dps", "gyro_z_0p1dps"]
    names = names[:-6]
    torque = names[-8:]
    assert torque == ["torque_pedal_0p1Nm", "torque_inverter_0p1Nm", "torque_ceiling_0p1Nm",
                      "torque_ramp_0p1Nm", "torque_battery_0p1Nm", "torque_sent_0p1Nm",
                      "torque_set_by", "torque_lowered_by"]
    header = (ROOT / "ECU/logic/torque/torque_chain.h").read_text()
    steps = re.findall(r"^    TORQUE_BY_(\w+),", header, re.M)[:-1]
    assert [x.lower() for x in steps] == list(runpy.run_path(str(DECODER))["TORQUE_BY"])
    names = names[:-8]
    newest = names[-18:]
    assert newest[:6] == ["ecu_3v3_mV", "ecu_chip_0p1C", "ecu_supply_dips",
                          "ams_3v3_mV", "ams_chip_0p1C", "ams_supply_dips"]
    assert newest[6:] == [f"seg{n}_chip_{x}" for n in range(1, 5) for x in ("mV", "dig_mV", "0p1C")]
    names = names[:-18]
    assert names[-12:] == ["ams_blockers", "ams_limit_reason", "noise_frames", "noise_bus_off",
                           "noise_bad_seg1", "noise_bad_seg2", "noise_bad_seg3", "noise_bad_seg4",
                           "noise_spi", "noise_bad_current", "sd_retries", "sd_restarts"]
    assert names[-38:-12] == ["apps1_raw", "apps2_raw", "bse1_raw", "bse2_raw",
                           "can_soft_errors", "can_resends", "reset_cause", "hv_bms_warn",
                           "ams_chip_resets", "ams_chain_restarts", "ams_weak_0p1pct",
                           "ams_weak_seg", "ams_weak_cell", "ams_weak_held",
                           "ams_parallel_warn", "ams_parallel_seg", "ams_parallel_cell",
                           "commit_rejections", "last_rejection_reason",
                           "ams_reset_seq", "ams_reset_chips", "ams_reset_full",
                           "ams_reset_bms_dropped", "ams_reset_ms",
                           "ams_quiet_recoveries", "ams_full_restarts"]
    reasons = (ROOT / "ECU/logic/torque/ecu_torque_clamp.h").read_text().count("    ECU_CLAMP_REASON_")
    names_in_decoder = runpy.run_path(str(DECODER))["REJECTION_REASONS"]
    assert len(names_in_decoder) == reasons
    session = directory / "ECU007.CSV"
    lines = [names]
    for tail in (["3900", "3300", "421", "420", "2", "1", str(0x24000000), "0"] + ["-1"] * 9 + ["0", "0"] + ["-1"] * 7,
                 ["3200", "2200", "900", "800", "5", "3", str(0x24000000), "1",
                  "0", "1", "573", "2", "7", "0", "1", "1", "14", "6", "12",
                  "7", "4", "0", "0", "260", "6", "1"]):
        # The 0x6C3 and 0x6C4 columns and the SD card counters end the row.
        end = ["-1", "-1"] + (["0"] * 10 if len(lines) == 1 else [str(n) for n in range(1, 11)])
        lines.append(["0"] * (len(names) - 38) + tail + end)
    session.write_text("\r\n".join(",".join(line) for line in lines) + "\r\n12,3")
    (directory / "META007.TXT").write_text("ecu_image=crc=ED6803AD version=r24\r\n")
    shown = subprocess.run([sys.executable, str(DECODER), str(session)], check=True,
                           capture_output=True, text=True).stdout
    for wanted in ("crc=ED6803AD", "rows: 2", "reset cause: reset pin, watchdog (0x24000000)",
                   "can_resends: 1 at the start, 3 at the end", "apps1_raw: 3200 to 3900",
                   "HV while BMS_OK is low: 1", "ams_chip_resets: 0 to 0",
                   "ams_weak_0p1pct: 573 to 573", "parallel connection warning: 1",
                   "commit_rejections: 0 at the start, 6 at the end",
                   "AMS noise: bus-offs 2, bad replies 3 4 5 6, SPI errors 7, bad current samples 8",
                   "SD card: 9 blocks tried again, 10 new sessions after an error",
                   "last rejection: CM200 capability below the command (12)",
                   "ams_quiet_recoveries: 6 at the start, 6 at the end",
                   "chip 2 reset: quiet, 260 ms, BMS_OK stayed"):
        assert wanted in shown, (wanted, shown)

    # With the supply columns.
    supply = [newest, ["3301", "300", "0"] + ["-1000"] * 15, ["3275", "310", "2", "3290", "400", "1"] + ["5000", "3200", "250"] * 4]
    session.write_text("\r\n".join(",".join(a + b) for a, b in zip(lines, supply)) + "\r\n")
    more = subprocess.run([sys.executable, str(DECODER), str(session)], check=True,
                          capture_output=True, text=True).stdout
    assert "ECU 3.3 V supply: 3275 to 3301 mV, dips below 2.9 V: 2" in more, more
    assert "AMS 3.3 V supply: 3290 to 3290 mV, dips below 2.9 V: 1" in more, more

    # With the torque after each step: row 1 battery limit, row 2 battery limit and ramp.
    steps_table = [torque, ["900", "900", "900", "900", "420", "420", "7", str(1 << 7)],
                   ["900", "900", "900", "520", "420", "420", "7", str(1 << 7 | 1 << 6)]]
    session.write_text("\r\n".join(",".join(a + b + c) for a, b, c in zip(lines, supply, steps_table)) + "\r\n")
    more = subprocess.run([sys.executable, str(DECODER), str(session)], check=True,
                          capture_output=True, text=True).stdout
    assert "torque lowered by (rows of 2): battery_limit 2, ramp 1" in more, more

    # Logs from older ECUs lack the newest columns, and an older AMS leaves -1.
    session.write_text("\r\n".join(",".join(line[:-19]) for line in lines) + "\r\n")
    shown = subprocess.run([sys.executable, str(DECODER), str(session)], check=True,
                           capture_output=True, text=True).stdout
    assert "last rejection" in shown and "quiet_recoveries" not in shown
    session.write_text("\r\n".join(",".join(line[:-21]) for line in lines) + "\r\n")
    shown = subprocess.run([sys.executable, str(DECODER), str(session)], check=True,
                           capture_output=True, text=True).stdout
    assert "parallel connection warning: 1" in shown and "rejection" not in shown
    session.write_text("\r\n".join(",".join(line[:-30]) for line in lines) + "\r\n")
    shown = subprocess.run([sys.executable, str(DECODER), str(session)], check=True,
                           capture_output=True, text=True).stdout
    assert "HV while BMS_OK is low: 1" in shown and "ams_" not in shown.split("rows:")[1]
    session.write_text("\r\n".join(",".join(line) for line in lines[:2]) + "\r\n")
    shown = subprocess.run([sys.executable, str(DECODER), str(session)], check=True,
                           capture_output=True, text=True).stdout
    assert "ams_weak_0p1pct: not known" in shown
    assert "ams_full_restarts: not known" in shown

print("PASS raw CAN decoder and derived AMS tables")
