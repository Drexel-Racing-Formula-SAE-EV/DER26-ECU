# Author: Mahad Faisal* (2026)
"""Signals of a CAN log for PlotJuggler: decode_can_log.py --plot.

One row per millisecond with news, one numeric column per signal, real units. A cell is
empty when that signal has no new value. "/" in a name makes a folder in PlotJuggler.
"""
from __future__ import annotations

import csv
import re
from pathlib import Path
from typing import Any, Callable, Iterable

Decoder = Callable[[int, bytes], dict[str, Any]]

# Counters and addresses that say nothing on a plot.
SKIP = {"sequence", "tuning_sequence", "logger_sequence", "protocol_version", "copy", "number_low", "small",
        "word", "part", "calls", "page", "segment", "start_cell", "start_sensor", "horizon_index", "peak", "chip",
        "task", "measurement_sequence", "last_protected_sequence", "last_detail_snapshot_sequence", "flags"}
SCALE = re.compile(r"_0p(0*1)(pct|kW|Nm|V|A|C|s)$")

STATUS_BITS = ("bms_ok", "output_inhibit", "hard_fault", "soft_fault", "voltage_valid", "current_valid",
               "temp_valid", "can_fault")
FAULT_BITS = ("voltage_fault", "temp_fault", "current_fault", "", "charger_fault", "cell_chip_fault",
              "task_fault", "logger_fault")
BLOCKERS = ("mode", "transition", "can_recovery", "current_policy", "voltage", "voltage_old", "current",
            "current_old", "temperature", "cell_chips", "balance", "heartbeat", "fuse", "charger",
            "air_feedback", "imd", "hard_fault", "watchdog", "temp_stop", "voltage_stop", "charge_diag")
AMS_FOLDERS = {
    0x681: "electrical", 0x682: "thermal", 0x683: "places", 0x68B: "current_source", 0x68C: "current",
    0x69D: "faults", 0x69E: "watchdog", 0x6C1: "cell_info", 0x6C2: "chip_reset", 0x6C4: "noise_counters",
}


def _le(data: bytes, at: int, scale: float = 1.0) -> float:
    value = int.from_bytes(data[at:at + 2], "little", signed=True)
    return value if scale == 1.0 else round(value * scale, 4)


def _cm200(can_id: int, d: bytes) -> dict[str, float]:
    if can_id in (0x0A0, 0x0A1, 0x0A2):
        names = {0x0A0: ("module_a", "module_b", "module_c", "gate_driver"),
                 0x0A1: ("control_board", "rtd1", "rtd2", "motor_hotspot"),
                 0x0A2: ("coolant", "inverter_hotspot", "motor")}[can_id]
        out = {f"temp/{n}_C": _le(d, 2 * i, 0.1) for i, n in enumerate(names)}
        return out | ({"torque_shudder_Nm": _le(d, 6, 0.1)} if can_id == 0x0A2 else {})
    if can_id == 0x0A5:
        return {"motor_rpm": _le(d, 2), "electrical_Hz": _le(d, 4, 0.1), "motor_angle": _le(d, 0)}
    if can_id == 0x0A6:
        return {f"current/{n}_A": _le(d, 2 * i, 0.1) for i, n in enumerate(("phase_a", "phase_b", "phase_c", "dc_bus"))}
    if can_id == 0x0A7:
        return {f"voltage/{n}_V": _le(d, 2 * i, 0.1) for i, n in enumerate(("dc_bus", "output", "vd", "vq"))}
    if can_id == 0x0AA:
        return {"vsm_state": d[0], "switching_kHz": d[1], "inverter_state": d[2], "enabled": d[6] & 1,
                "enable_lockout": d[6] >> 7}
    if can_id == 0x0AB:
        words = {"post_faults": int.from_bytes(d[:4], "little"), "run_faults": int.from_bytes(d[4:], "little")}
        return {f"faults/{k}": v for k, v in words.items()}
    if can_id == 0x0AC:
        return {"torque/command_Nm": _le(d, 0, 0.1), "torque/feedback_Nm": _le(d, 2, 0.1)}
    if can_id == 0x0B1:
        return {"torque/available_Nm": _le(d, 0, 0.1), "torque/regen_available_Nm": _le(d, 2, 0.1)}
    return {}


def _plain(prefix: str, fields: dict[str, Any]) -> dict[str, float]:
    """The numbers of decode_fields() in real units, without counters."""
    out = {}
    for name, value in fields.items():
        if name in SKIP or isinstance(value, (str, list, dict)) or value is None:
            continue
        match = SCALE.search(name)
        if match:
            digits = len(match[1])
            value = round(value / 10 ** digits, digits)
            name = name[:match.start()] + "_" + match[2]
        out[f"{prefix}/{name}"] = int(value) if isinstance(value, bool) else value
    return out


def signals(can_id: int, d: bytes, decode: Decoder) -> dict[str, float]:
    """Every signal of one frame of 8 bytes: name to number."""
    if 0x0A0 <= can_id <= 0x0B1:
        extra = _plain("cm200/log_only", decode(can_id, d)) if can_id in (0x0A8, 0x0AD) else {}
        return {f"cm200/{k}": v for k, v in _cm200(can_id, d).items()} | extra
    if can_id == 0x680:
        out = {"ams/status/state": d[2], "ams/status/voltage_reason": d[5], "ams/status/temp_reason": d[6],
               "ams/status/current_reason": d[7]}
        out |= {f"ams/status/{n}": d[3] >> i & 1 for i, n in enumerate(STATUS_BITS)}
        return out | {f"ams/faults/{n}": d[4] >> i & 1 for i, n in enumerate(FAULT_BITS) if n}
    fields = decode(can_id, d)
    if not fields:
        return {}
    if can_id in (0x6A0, 0x6A1):
        kind, unit, key = ("cell", "mV", "cell{}_mV") if can_id == 0x6A0 else ("temp", "C", "temp{}_0p1C")
        start = fields["start_cell" if can_id == 0x6A0 else "start_sensor"]
        out = {}
        for i in range(3):
            value = fields[key.format(i)]
            if value is not None:
                out[f"ams/{kind}s/s{fields['segment'] + 1}_{kind}{start + i + 1:02}_{unit}"] = \
                    value if can_id == 0x6A0 else value / 10
        return out
    if can_id == 0x68C and not fields["valid"]:
        fields = {k: v for k, v in fields.items() if k != "pack_current_a"}
    if can_id == 0x6C3:
        bits = int.from_bytes(d[1:4], "big")
        out = {f"ams/blocks_bms_ok/{n}": bits >> i & 1 for i, n in enumerate(BLOCKERS)}
        return out | {"ams/limit/reason": d[4], "ams/limit/held": d[0] >> 1 & 1, "ams/limit/backup": d[0] >> 2 & 1}
    if can_id == 0x6C4:
        return _plain("ams/noise_counters", fields) | {
            f"ams/noise_counters/bad_replies_s{i + 1}": n for i, n in enumerate(fields["bad_replies"])}
    if can_id == 0x6C6:
        return _plain("ams/supply/" + fields["chip"].replace(" ", ""), fields)
    if can_id == 0x6C7:
        if "peak" not in fields:
            return _plain("ams/noise/band", fields)
        place = f"ams/noise/peak{fields['peak']}"
        if fields["hz"] == 0:
            return {}
        return _plain(place, fields) | {f"{place}/verdict": d[7] & 3}   # 0 unknown, 1 real, 2 pickup
    if can_id in (0x6C8, 0x6F2):
        place = ("ams" if can_id == 0x6C8 else "ecu") + "/tasks/" + fields["task"].replace(" ", "_")
        return _plain(place, fields) | {f"{place}/math_errors": d[1]}
    if can_id in (0x6CA, 0x6F4):
        if "about" not in fields:
            return {}
        place = f"{'ams' if can_id == 0x6CA else 'ecu'}/rtos/{fields['about']}"
        if "name" in fields:
            place += "/" + fields["name"].replace(" ", "_")
        return _plain(place, fields)
    if can_id in (0x6C9, 0x6F3):
        return _plain(("ams" if can_id == 0x6C9 else "ecu") + "/can_errors", fields)
    if can_id in (0x6C5, 0x6F1):
        return {}
    if can_id in (0x706, 0x707):
        return _plain("ecu/ecu_acceleration" if can_id == 0x706 else "ecu/ecu_rotation", fields)
    folder = AMS_FOLDERS.get(can_id, f"id_{can_id:03X}")
    if can_id == 0x6F0:
        folder = "ecu_feedback"
    if "segment" in fields and isinstance(fields["segment"], int):
        folder += f"/s{fields['segment'] + 1}"
    if "horizon_index" in fields:
        folder += f"/h{fields['horizon_index']}"
    return _plain(f"ams/{folder}", fields)


def write_plot(path: Path, records: Iterable[tuple], decode: Decoder) -> tuple[int, int]:
    """records: timestamp_ms, sequence, id, dlc, flags, data. Returns rows and signals."""
    rows: list[tuple[int, dict[str, float]]] = []
    columns: dict[str, None] = {}
    # The accelerometer samples come in groups, with the times they were measured at.
    for ts, _, can_id, dlc, flags, data in sorted(records, key=lambda r: r[0]):
        if dlc != 8 or flags & 2 or not flags & 1:     # remote or extended frame
            continue
        found = signals(can_id, data, decode)
        if not found:
            continue
        for name in found:
            columns.setdefault(name)
        if rows and rows[-1][0] == ts and not found.keys() & rows[-1][1].keys():
            rows[-1][1].update(found)
        else:
            rows.append((ts, dict(found)))
    names = sorted(columns)
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time", *names])
        for ts, found in rows:
            writer.writerow([f"{ts / 1000:.3f}", *[found.get(name, "") for name in names]])
    return len(rows), len(names)
