#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Decode DER26 ECU CAN###.BIN files into portable CSV files.

The primary CSV preserves every raw record.  Additional long-form AMS files are
created for cell voltages, temperatures, snapshot metadata, and ADBMS2950/APM
telemetry so the phased logger stream can be analyzed without custom parsing.

Given an ECU###.CSV file instead, it prints a short summary of the session.
"""
from __future__ import annotations

import argparse
import csv
import json
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable

HEADER_SIZE = 32
RECORD = struct.Struct("<IIIBB8sH")

ID_NAMES = {
    # Historical pre-V4 IDs are retained only so older logs remain decodable.
    0x069: "AMS_LEGACY_PAGED_PRE_V4",
    0x421: "AMS_ESTIMATOR_PRE_V4",
    0x680: "AMS_COMPACT_STATUS",
    0x681: "AMS_COMPACT_ELECTRICAL",
    0x682: "AMS_COMPACT_THERMAL",
    0x683: "AMS_COMPACT_HEALTH",
    0x684: "AMS_POWER_DCL",
    0x685: "AMS_POWER_CCL",
    0x686: "AMS_POWER_SOH",
    0x687: "AMS_POWER_ENVELOPE",
    0x689: "AMS_POWER_STRATEGY",
    0x68A: "AMS_POWER_BINDINGS",
    0x68B: "AMS_CURRENT_SOURCE_DIAG",
    0x68C: "AMS_FAST_CURRENT",
    0x690: "AMS_LOG_HEARTBEAT",
    0x691: "AMS_LOG_FAULT_REASONS",
    0x692: "AMS_LOG_PACK_ELECTRICAL",
    0x693: "AMS_LOG_TEMP_FAN",
    0x694: "AMS_LOG_VOLTAGE_HEALTH",
    0x695: "AMS_LOG_TEMP_HEALTH",
    0x696: "AMS_LOG_CHARGER",
    0x697: "AMS_LOG_CURRENT_DETAIL",
    0x698: "AMS_LOG_6830_LINK",
    0x699: "AMS_LOG_6830_COUNTERS",
    0x69A: "AMS_LOG_2950_LINK",
    0x69B: "AMS_LOG_TASK_HEALTH",
    0x69C: "AMS_LOG_CAN_DIAG",
    0x69D: "AMS_LOG_SAFETY_DIAG",
    0x69E: "AMS_LOG_WATCHDOG_DIAG",
    0x69F: "AMS_LOG_ADBMS_DIAG",
    0x6A0: "AMS_LOG_CELL_DETAIL",
    0x6A1: "AMS_LOG_TEMP_DETAIL",
    0x6A2: "AMS_LOG_VOLTAGE_MASKS",
    0x6A3: "AMS_LOG_TEMP_MASKS_A",
    0x6A4: "AMS_LOG_TEMP_MASKS_B",
    0x6A5: "AMS_LOG_VOLTAGE_PEC",
    0x6A6: "AMS_LOG_CURRENT_ADC",
    0x6A7: "AMS_LOG_CHARGER_DETAIL",
    0x6A8: "AMS_LOG_TEMP_DIAG",
    0x6A9: "AMS_LOG_TEMP_DIAG_A",
    0x6AA: "AMS_LOG_TEMP_DIAG_B",
    0x6AB: "AMS_LOG_VOLTAGE_DIAG",
    0x6AC: "AMS_LOG_RTOS_DIAG",
    0x6AD: "AMS_LOG_SNAPSHOT_META",
    0x6AE: "AMS_LOG_APM_SAMPLE",
    0x6AF: "AMS_LOG_APM_HEALTH",
    0x6B0: "AMS_LOG_APM_RAW",
    0x6B1: "AMS_LEGACY_PAGED_COMPAT_V4",
    0x6B2: "AMS_ESTIMATOR_V4",
    0x6B3: "AMS_LOG_TX_SCHEDULER",
    0x6B4: "AMS_ESTIMATOR_VOLTAGE_COMPARE",
    0x6B5: "AMS_TUNING_EKF_STATE",
    0x6B6: "AMS_TUNING_EKF_MODEL",
    0x6B7: "AMS_TUNING_EKF_COVARIANCE",
    0x6B8: "AMS_TUNING_EKF_SOH",
    0x6B9: "AMS_TUNING_EKF_CONTEXT",
    0x6BA: "AMS_TUNING_SOP_DISCHARGE",
    0x6BB: "AMS_TUNING_SOP_CHARGE",
    0x6BC: "AMS_TUNING_SOP_BINDING",
    0x6BD: "AMS_TUNING_FUSE_STATE",
    0x6BE: "AMS_TUNING_FUSE_LIMIT",
    0x6BF: "AMS_TUNING_META",
    0x6C0: "AMS_TUNING_SOP_META",
    0x6C1: "AMS_CELL_INFO",
    0x6C2: "AMS_CHIP_RESET",
    0x6C3: "AMS_BMS_OK_BLOCKERS",
    0x6C4: "AMS_NOISE",
    0x6C5: "AMS_CRASH",
    0x6C6: "AMS_SUPPLY",
    0x6C7: "AMS_NOISE_SPECTRUM",
    0x6C8: "AMS_TASK",
    0x6C9: "AMS_CAN_ERRORS",
    0x6CA: "AMS_RTOS",
    0x6CB: "AMS_FAULT_SNAPSHOT",
    0x6CC: "AMS_RACE_ENERGY",
    0x6CD: "AMS_RACE_CHARGE",
    0x6F0: "ECU_AMS_DIAG_FEEDBACK",
    0x6F1: "ECU_CRASH",
    # Written by the ECU into its own log. On the bus only from a build with ECU_PI_BROADCAST.
    0x6F2: "ECU_TASK",
    0x6F3: "ECU_CAN_ERRORS",
    0x6F4: "ECU_RTOS",
    0x706: "ECU_ACCELERATION",
    0x707: "ECU_ROTATION",
    # Only logged, the ECU does not use them.
    0x0A8: "CM200_FLUX_ID_IQ",
    0x0AD: "CM200_MODULATION",
}


def be_u16(data: bytes, offset: int = 0) -> int:
    return int.from_bytes(data[offset:offset + 2], "big", signed=False)


def be_i16(data: bytes, offset: int = 0) -> int:
    return int.from_bytes(data[offset:offset + 2], "big", signed=True)


def be_u24(data: bytes, offset: int = 0) -> int:
    return int.from_bytes(data[offset:offset + 3], "big", signed=False)


def be_u32(data: bytes, offset: int = 0) -> int:
    return int.from_bytes(data[offset:offset + 4], "big", signed=False)


def be_i32(data: bytes, offset: int = 0) -> int:
    return int.from_bytes(data[offset:offset + 4], "big", signed=True)


def valid_i16(value: int) -> int | None:
    return None if value == -32768 else value


def valid_cell_mv(value: int) -> int | None:
    return valid_u16(value) if value != 0 else None


def valid_u16(value: int) -> int | None:
    return None if value == 0xFFFF else value


@dataclass
class SnapshotContext:
    version: int | None = None
    logger_sequence: int | None = None
    phase: int | None = None
    phase_count: int | None = None
    measurement_sequence: int | None = None


# AMS ams_panic_reason_t and ams_watchdog_block_reason_t, in order.
AMS_PANIC_REASONS = (
    "none", "NMI", "hard fault", "memory fault", "bus fault", "usage fault", "Error_Handler",
    "assert", "unexpected interrupt", "scheduler returned", "task not created", "exit called",
    "stack overflow", "out of heap", "FreeRTOS assert", "hard fault test", "bus fault test",
    "mutex not created", "mutex not taken", "mutex not released", "crystal stopped")
AMS_WATCHDOG_REASONS = (
    "none", "not enabled", "panic", "start-up grace", "task stopped", "cell readings old",
    "current old", "temperatures old", "hard fault", "stop-feed test", "watchdog did not start",
    "RTOS damaged (stack, heap or queue)")
AMS_BLOCKERS = (
    "mode", "transition", "CAN recovery", "current policy", "voltage", "voltage old", "current",
    "current old", "temperature", "cell chips", "balance", "heartbeat", "fuse", "charger",
    "AIR feedback", "IMD", "hard fault", "watchdog", "temp stop", "voltage stop", "charge diag")
CRASH_PARTS = ("reason_boot", "stuck_pc", "reset_lr", "number_cfsr", "board_firmware", "uptime_ms",
               "detail")


AMS_RUN_TASKS = ("error", "current", "cell chips", "CAN", "estimator", "fan", "IMD", "AIR",
                 "command line", "idle", "interrupts")
ECU_RUN_TASKS = ("APPS", "BSE", "BPPC", "RTD", "CAN", "error", "cooling", "accelerometer", "dashboard",
                 "logger", "command line", "idle", "CAN receive")
# Mutexes and queues, 0x6CA and 0x6F4. The order of the boards' rtos pages.
ECU_LOCKS = ("adc3", "sd_card")
AMS_LOCKS = ("adbms_spi", "current_window")
ECU_QUEUES = ("torque_command", "raw_can_log", "event_rows", "ams_text", "can_receive")
AMS_QUEUES = ("can_receive", "can_send_log", "cli_lines", "cli_output")
FPU_ERRORS = ("not a number", "division by zero", "too large")
NOISE_VERDICTS = ("unknown", "real", "pickup")


def noise_level_mv(value: int) -> float:
    """Part 3 of 0x6C7: 1 is 0.01 mV, 40 more is ten times as much."""
    return round(0.01 * 10 ** ((value - 1) / 40), 3) if value else 0.0


def noise_words(fields: dict[str, Any], motor_hz: float | None, switching_khz: int | None) -> str:
    """One peak of 0x6C7, with what it can come from."""
    hz = fields["hz"]
    where = f"{hz / 1000:.1f} kHz" if hz >= 1000 else f"{hz} Hz"
    text = f"{where}, {fields['verdict']}, {max(fields['mv_50a'], fields['mv_800a']):.3g} mV"
    if switching_khz and hz >= 1000:
        times = round(hz / (switching_khz * 1000))
        if times in (1, 2) and abs(hz - times * switching_khz * 1000) <= 1000 * times:
            text += f", {'twice ' if times == 2 else ''}the inverter's {switching_khz} kHz"
    if motor_hz and motor_hz > 5:
        times = round(hz / motor_hz)
        if 1 <= times <= 12 and abs(hz - times * motor_hz) <= max(25.0, 0.03 * hz):
            text += f", {times} x the motor's {motor_hz:.0f} Hz"
    return text


def le_i16(data: bytes, offset: int) -> int:
    return int.from_bytes(data[offset:offset + 2], "little", signed=True)


def name_of(names: tuple[str, ...], number: int) -> str:
    return names[number] if number < len(names) else f"number {number}"


def decode_fields(can_id: int, data: bytes) -> dict[str, Any]:
    """Decode high-value AMS fields while preserving raw bytes for every ID."""
    if can_id == 0x681:
        return {
            "pack_voltage_0p1V": be_u16(data, 0),
            "pack_current_0p1A": be_i16(data, 2),
            "min_cell_mV": be_u16(data, 4),
            "max_cell_mV": be_u16(data, 6),
        }
    if can_id == 0x682:
        return {
            "max_temp_0p1C": be_i16(data, 0),
            "min_temp_0p1C": be_i16(data, 2),
            "avg_temp_0p1C": be_i16(data, 4),
            "max_fan_pct": data[6],
            "flags": data[7],
        }
    if can_id == 0x683:
        return {
            "max_cell_segment": data[0], "max_cell_index": data[1],
            "min_cell_segment": data[2], "min_cell_index": data[3],
            "max_temp_segment": data[4], "max_temp_index": data[5],
            "usable_cell_count": data[6], "usable_temp_count": data[7],
        }
    if can_id == 0x68B:
        return {
            "source": data[0], "quality": data[1],
            "physical_boundary_valid": data[2], "source_epoch": data[3],
            "sample_sequence": be_u16(data, 4), "sample_age_ms": be_u16(data, 6),
        }
    if can_id == 0x68C:
        return {
            "pack_current_a": int.from_bytes(data[0:2], "big", signed=True) / 10.0,
            "valid": data[2] & 1, "sequence": data[3],
        } | ({
            # Only with AMS_CURRENT_STREAM: the last 20 ms.
            "average_20ms_a": be_i16(data, 4) / 10.0, "rms_20ms_a": be_u16(data, 6) / 10.0,
        } if data[2] & 2 else {})
    if can_id == 0x6A0:
        return {
            "segment": data[0] & 0x07, "start_cell": data[1],
            "cell0_mV": valid_cell_mv(be_u16(data, 2)),
            "cell1_mV": valid_cell_mv(be_u16(data, 4)),
            "cell2_mV": valid_cell_mv(be_u16(data, 6)),
        }
    if can_id == 0x6A1:
        return {
            "segment": data[0] & 0x07, "start_sensor": data[1],
            "temp0_0p1C": valid_i16(be_i16(data, 2)),
            "temp1_0p1C": valid_i16(be_i16(data, 4)),
            "temp2_0p1C": valid_i16(be_i16(data, 6)),
        }
    if can_id == 0x6A2:
        return {
            "segment": data[0] & 0x07, "updated_mask": be_u16(data, 1),
            "usable_mask": be_u16(data, 3), "stale_mask": be_u16(data, 5),
        }
    if can_id == 0x6A3:
        return {
            "segment": data[0] & 0x07, "updated_mask": be_u24(data, 1),
            "usable_mask": be_u24(data, 4),
        }
    if can_id == 0x6A4:
        return {
            "segment": data[0] & 0x07, "stale_mask": be_u24(data, 1),
            "invalid_mask": be_u24(data, 4),
        }
    if can_id == 0x6A5:
        return {
            "segment": data[0] & 0x07, "pec_mask": be_u16(data, 1),
            "pec_count": data[3],
        }
    if can_id == 0x6A9:
        return {
            "segment": data[0] & 0x07, "open_mask": be_u24(data, 1),
            "short_mask": be_u24(data, 4), "counts_nibbles": data[7],
        }
    if can_id == 0x6AA:
        return {
            "segment": data[0] & 0x07, "jump_mask": be_u24(data, 1),
            "rate_mask": be_u24(data, 4), "counts_nibbles": data[7],
        }
    if can_id == 0x6AB:
        return {
            "segment": data[0] & 0x07, "voltage_jump_mask": be_u16(data, 1),
            "voltage_stuck_mask": be_u16(data, 3),
            "jump_count": data[5], "stuck_count": data[6], "flags": data[7],
        }
    if can_id == 0x6AD:
        return {
            "protocol_version": data[0], "logger_sequence": data[1],
            "phase": data[2], "phase_count": data[3],
            "measurement_sequence": be_u32(data, 4),
        }
    if can_id == 0x6AE:
        return {
            "i1_0p01A": valid_i16(be_i16(data, 0)),
            "i2_0p01A": valid_i16(be_i16(data, 2)),
            "v1_0p1V": valid_u16(be_u16(data, 4)),
            "v2_0p1V": valid_u16(be_u16(data, 6)),
        }
    if can_id == 0x6AF:
        return {
            "flags": data[0], "stage": data[1], "reason": data[2],
            "device_id": data[3], "conversion_count": be_u16(data, 4),
            "age_ms": be_u16(data, 6),
        }
    if can_id == 0x6B0:
        return {
            "i1_raw": be_i32(data, 0), "vb1_raw": be_i16(data, 4),
            "conversion_phase": data[6], "calibration_profile": data[7],
        }
    if can_id == 0x6B3:
        flags = data[7]
        return {
            "protected_deadline_miss": be_u16(data, 0),
            "detail_superseded": be_u16(data, 2),
            "detail_discarded_recovery": be_u16(data, 4),
            "protected_superseded": data[6],
            "tx_suspended": int(bool(flags & 0x01)),
            "tx_latched_inhibit": int(bool(flags & 0x02)),
            "busoff": int(bool(flags & 0x04)),
            "recover_pending": int(bool(flags & 0x08)),
            "flags": flags,
        }
    if can_id == 0x6B4:
        flags = data[1]
        return {
            "active_index": data[0],
            "raw_valid": int(bool(flags & 0x01)),
            "avg8_valid": int(bool(flags & 0x02)),
            "iir_valid": int(bool(flags & 0x04)),
            "selected_source": (flags >> 4) & 0x03,
            "avg8_minus_raw_mV": be_i16(data, 2),
            "iir_minus_raw_mV": be_i16(data, 4),
            "measurement_sequence_low16": be_u16(data, 6),
        }
    if can_id == 0x6B5:
        return {
            "segment": data[0], "tuning_sequence": data[1],
            "soc_0p01pct": valid_u16(be_u16(data, 2)),
            "vp1_mV": be_i16(data, 4), "vp2_mV": be_i16(data, 6),
        }
    if can_id == 0x6B6:
        return {
            "segment": data[0], "tuning_sequence": data[1],
            "measured_segment_mV": valid_u16(be_u16(data, 2)),
            "predicted_segment_mV": valid_u16(be_u16(data, 4)),
            "innovation_mV": be_i16(data, 6),
        }
    if can_id == 0x6B7:
        page = data[1] >> 6
        base = {"segment": data[0], "page": page,
                "tuning_sequence": data[1] & 0x3F}
        if page == 0:
            base.update({
                "p_soc_1e9": valid_u16(be_u16(data, 2)),
                "p_vp1_1e9": valid_u16(be_u16(data, 4)),
                "p_vp2_1e9": valid_u16(be_u16(data, 6)),
            })
        elif page == 1:
            base.update({
                "p_r0_1e12": valid_u16(be_u16(data, 2)),
                "measurement_r_1e9": valid_u16(be_u16(data, 4)),
                "dt_clamp_count_low16": be_u16(data, 6),
            })
        elif page == 2:
            base.update({
                "innovation_reject_count_low16": be_u16(data, 2),
                "fault_flags_low16": be_u16(data, 4),
                "innovation_sigma_mV": be_u16(data, 6),
            })
        else:
            base.update({
                "p_soc_vp1_1e7": be_i16(data, 2), "p_soc_vp2_1e7": be_i16(data, 4),
                "p_vp1_vp2_1e7": be_i16(data, 6),
            })
        return base
    if can_id == 0x6B8:
        page = data[1] >> 7
        base = {"segment": data[0], "page": page,
                "tuning_sequence": data[1] & 0x7F}
        if page == 0:
            flags = data[7]
            base.update({
                "r0_uohm": valid_u16(be_u16(data, 2)),
                "resistance_growth_1e4": valid_u16(be_u16(data, 4)),
                "confidence_pct": data[6], "ekf_valid": int(bool(flags & 0x01)),
                "soh_status_low4": (flags >> 1) & 0x0F,
                "r0_update_rejected": int(bool(flags & 0x20)), "flags": flags,
            })
        else:
            base.update({
                "reference_r0_uohm": valid_u16(be_u16(data, 2)),
                "r0_variance_1e12": valid_u16(be_u16(data, 4)),
                "r0_reject_flags_low16": be_u16(data, 6),
            })
        return base
    if can_id == 0x6B9:
        page = data[1] >> 6
        base: dict[str, Any] = {
            "segment": data[0], "page": page,
            "tuning_sequence": data[1] & 0x3F,
        }
        if page == 0:
            base.update({
                "raw_segment_mV": valid_u16(be_u16(data, 2)),
                "avg8_segment_mV": valid_u16(be_u16(data, 4)),
                "iir_segment_mV": valid_u16(be_u16(data, 6)),
            })
        elif page == 1:
            base.update({
                "pack_current_0p1A": be_i16(data, 2),
                "surface_temp_0p1C": be_i16(data, 4),
                "core_temp_0p1C": be_i16(data, 6),
            })
        elif page == 2:
            base.update({
                "measurement_sequence_low16": be_u16(data, 2),
                "current_sequence_low16": be_u16(data, 4),
                "measurement_age_10ms": data[6], "current_age_10ms": data[7],
            })
        else:
            base.update({
                "fresh_temp_count": data[2], "model_domain_flags": data[3],
                "covariance_repair_count_low16": be_u16(data, 4),
                "soh_accepted_sat8": data[6], "soh_rejected_sat8": data[7],
            })
        return base
    if can_id in (0x6BA, 0x6BB):
        prefix = "discharge" if can_id == 0x6BA else "charge"
        return {
            "horizon_index": data[0], "tuning_sequence": data[1],
            f"raw_model_{prefix}_0p1A": be_i16(data, 2),
            f"strategy_{prefix}_0p1A": be_i16(data, 4),
            f"final_{prefix}_0p1A": be_i16(data, 6),
        }
    if can_id == 0x6BC:
        page = data[0] >> 4
        base = {
            "page": page, "horizon_index": data[0] & 0x0F,
            "tuning_sequence": data[1],
        }
        if page == 0:
            base.update({
                "discharge_binding": data[2], "discharge_segment": data[3],
                "discharge_cell": data[4], "charge_binding": data[5],
                "charge_segment": data[6], "charge_cell": data[7],
            })
        else:
            base.update({
                "discharge_min_cell_mV": valid_u16(be_u16(data, 2)),
                "charge_max_cell_mV": valid_u16(be_u16(data, 4)),
                "discharge_power_0p1kW": be_i16(data, 6),
            })
        return base
    if can_id == 0x6BD:
        page = data[0]
        if page == 0:
            flags = data[1]
            return {
                "page": page, "fuse_valid": int(bool(flags & 0x01)),
                "fuse_authority_valid": int(bool(flags & 0x02)),
                "budget_exhausted": int(bool(flags & 0x04)),
                "utilization_1e4": valid_u16(be_u16(data, 2)),
                "estimated_temp_0p1C": be_i16(data, 4),
                "temperature_derating_1e4": valid_u16(be_u16(data, 6)),
            }
        if page == 1:
            return {
                "page": page, "reason_flags_low8": data[1],
                "effective_current_0p1A": be_i16(data, 2),
                "equivalent_25C_current_0p1A": be_i16(data, 4),
                "usable_melt_time_0p1s": valid_u16(be_u16(data, 6)),
            }
        return {
            "page": page, "tuning_sequence": data[1],
            "fuse_reason_flags_full16": be_u16(data, 2),
            "typical_melt_time_0p1s": valid_u16(be_u16(data, 4)),
            "usable_melt_time_0p1s": valid_u16(be_u16(data, 6)),
        }
    if can_id == 0x6BE:
        flags = data[1]
        return {
            "horizon_index": data[0], "fuse_valid": int(bool(flags & 0x01)),
            "fuse_authority_valid": int(bool(flags & 0x02)),
            "budget_exhausted": int(bool(flags & 0x04)),
            "fuse_cap_0p1A": valid_u16(be_u16(data, 2)),
            "hardware_cap_0p1A": valid_u16(be_u16(data, 4)),
            "sop_reason_flags_low16": be_u16(data, 6),
        }
    if can_id == 0x6BF:
        page = data[0]
        if page == 0:
            flags = data[3]
            return {
                "page": page, "tuning_sequence": data[1],
                "instance_count": data[2],
                "power_valid": int(bool(flags & 0x01)),
                "power_authority_valid": int(bool(flags & 0x02)),
                "estimator_step": be_u32(data, 4),
            }
        if page >= 0x80:        # first charge estimate of a segment
            return {
                "page": page, "tuning_sequence": data[1], "segment": page - 0x80,
                "start_state": data[2], "start_reason": data[3],
                "start_samples": data[4], "start_rejects": data[5],
                "start_charge_0p01pct": valid_u16(be_u16(data, 6)),
            }
        return {
            "page": page, "tuning_sequence": data[1],
            "source_tick_ms": be_u32(data, 2),
            "measurement_sequence_low16": be_u16(data, 6),
        }
    if can_id == 0x6C0:
        return {
            "horizon_index": data[0], "tuning_sequence": data[1],
            "charge_power_0p1kW": be_i16(data, 2),
            "sop_reason_flags_full32": be_u32(data, 4),
        }
    if can_id == 0x69D:
        flags = data[7]
        return {
            "reset_flags": f"0x{be_u32(data):08X}",
            "last_panic": name_of(AMS_PANIC_REASONS, data[4]), "panic_count": data[5],
            "bms_output_block_count": data[6],
            "panic_active": flags & 1, "bms_output_inhibit": flags >> 1 & 1,
            "balance_inhibit": flags >> 2 & 1, "bms_ok": flags >> 3 & 1,
            "hard_fault": flags >> 4 & 1, "task_heartbeat_fault": flags >> 5 & 1,
            "logger_heartbeat_fault": flags >> 6 & 1,
        }
    if can_id == 0x69E:
        return {
            "runtime_enabled": data[0] & 1, "hardware_started": data[0] >> 1 & 1,
            "feeding": data[0] >> 2 & 1,
            "last_block_reason": name_of(AMS_WATCHDOG_REASONS, data[1]),
            "feed_count": be_u16(data, 2), "block_count": be_u16(data, 4),
            "since_last_feed_0p1s": be_u16(data, 6),
        }
    if can_id == 0x6C3:
        bits = be_u24(data, 1)
        return {
            "sequence": data[0] >> 4, "bms_ok": data[0] & 1, "limit_held": data[0] >> 1 & 1,
            "backup_limit": data[0] >> 2 & 1, "test_relaxed": data[0] >> 3 & 1,
            "blockers": [name for bit, name in enumerate(AMS_BLOCKERS) if bits >> bit & 1],
            "limit_reason": data[4],
            "place": name_of(("none", "cell", "thermistor", "chip"), data[5] >> 4),
            "segment": data[5] & 0x0F, "index": data[6], "detail_reason": data[7],
        }
    if can_id == 0x6C4:
        return {
            "sequence": data[0] >> 4, "bus_off": data[0] & 0x0F,
            "bad_replies": list(data[1:5]), "spi_errors": data[5], "bad_current": data[6],
            # Place in the AMS's ams_reg_table.c, 0: none. EVT###.CSV has the name.
            "changed_register": data[7] & 0x1F,
            "brownout_level": name_of(("not known", "off", "level 1", "level 2", "level 3"),
                                      data[7] >> 5),
        }
    if can_id == 0x6C6:
        page, valid = data[0] & 0x0F, data[1] & 1
        signed = lambda i: int.from_bytes(data[i:i + 2], "big", signed=True) if valid else None
        fields = {"sequence": data[0] >> 4, "chip": "processor" if page == 4 else f"segment {page + 1}",
                  "supply_mV": signed(2), "temp_0p1C": signed(4)}
        if page == 4:
            return fields | {"dips": be_u16(data, 6),
                             "reset_reason": name_of(CHIP_RESETS, data[1] >> 4 & 7)}
        return fields | {"digital_mV": signed(6)}
    if can_id == 0x6C7:
        part, fields = data[0] & 3, {"sequence": data[0] >> 4}
        if part == 3:
            bands = ("to_1kHz", "1_to_10kHz", "10_to_50kHz")
            return (fields | {f"rms_mv_50a_{b}": noise_level_mv(data[1 + i]) for i, b in enumerate(bands)}
                    | {f"rms_mv_800a_{b}": noise_level_mv(data[4 + i]) for i, b in enumerate(bands)}
                    | {"stream_starts": data[7]})
        return fields | {
            "peak": part + 1, "hz": be_u16(data, 1), "mv_50a": be_u16(data, 3) / 10.0,
            "mv_800a": be_u16(data, 5) / 10.0, "verdict": name_of(NOISE_VERDICTS, data[7] & 3),
            "out_of_range_50a": data[7] >> 4 & 1, "out_of_range_800a": data[7] >> 5 & 1,
        }
    if can_id in (0x6C8, 0x6F2):
        return {
            "task": name_of(AMS_RUN_TASKS if can_id == 0x6C8 else ECU_RUN_TASKS, data[0]),
            "math_errors": [n for bit, n in enumerate(FPU_ERRORS) if data[1] >> bit & 1],
            "cpu_pct": be_u16(data, 2) / 10.0, "longest_ms": be_u16(data, 4) / 100.0,
            "stack_free_words": be_u16(data, 6),
        }
    if can_id in (0x6CA, 0x6F4):
        ams = can_id == 0x6CA
        tasks = AMS_RUN_TASKS if ams else ECU_RUN_TASKS
        a, b, c = (be_u16(data, i) for i in (2, 4, 6))
        if data[0] == 0:
            return {"about": "task", "name": name_of(tasks, data[1]), "late": a, "skipped": b,
                    "longest_cycle_ms": c / 100.0}
        if data[0] == 1:
            return {"about": "interrupts", "cpu_pct": a / 10.0, "longest_ms": b / 100.0, "per_second": c}
        if data[0] == 2:
            who = lambda n: "-" if n == 0xFF else name_of(tasks, n)
            return {"about": "lock", "name": name_of(AMS_LOCKS if ams else ECU_LOCKS, data[1]),
                    "longest_wait_ms": a / 100.0, "waited": who(b >> 8), "held": who(b & 0xFF),
                    "waits": c >> 8, "timeouts": c & 0xFF}
        if data[0] == 3:
            return {"about": "queue", "name": name_of(AMS_QUEUES if ams else ECU_QUEUES, data[1]),
                    "most_used": a, "size": b, "lost": c}
        if data[0] == 4:
            return {"about": "interrupts_off", "longest_us": a, "code": f"0x{be_u32(data, 4):08X}"}
        return {}
    if can_id in (0x6C9, 0x6F3):
        return {
            "sequence": data[0], "stuff": data[1], "form": data[2], "ack": data[3], "bit": data[4],
            "crc": data[5], "transmit_errors": data[6], "receive_errors": data[7],
        }
    if can_id in (0x706, 0x707):
        # The names of can/messages.toml. -32768: not known.
        x, y, z = (None if v == -0x8000 else v for v in (be_i16(data, i) for i in (0, 2, 4)))
        scale, unit = (1000, "g") if can_id == 0x706 else (10, "degs")
        fields = {f"{n}_{unit}": None if v is None else v / scale for n, v in (("x", x), ("y", y), ("z", z))}
        last = be_i16(data, 6)
        return fields | ({"temperature_C": None if last == -0x8000 else last / 10} if can_id == 0x706
                         else {"bus_freed": be_u16(data, 6)})
    if can_id == 0x0A8:
        return {
            "flux_command_wb": le_i16(data, 0) / 1000, "flux_wb": le_i16(data, 2) / 1000,
            "id_a": le_i16(data, 4) / 10, "iq_a": le_i16(data, 6) / 10,
        }
    if can_id == 0x0AD:
        return {
            "modulation_index": le_i16(data, 0) / 10000, "flux_weakening_a": le_i16(data, 2) / 10,
            "id_command_a": le_i16(data, 4) / 10, "iq_command_a": le_i16(data, 6) / 10,
        }
    if can_id in (0x6C5, 0x6F1) and data[0] & 0x0F > 6:
        places = [int.from_bytes(data[i:i + 3], "big") for i in (2, 5)]
        return {"part": "calls", "copy": data[0] >> 4, "number_low": data[1], "calls": [
            f"0x{(p & 0x7FFFFF) | (0 if p & 0x800000 else 0x08000000):08X}" for p in places if p]}
    if can_id in (0x6C5, 0x6F1):
        return {
            "part": name_of(CRASH_PARTS, data[0] & 0x0F), "copy": data[0] >> 4,
            "number_low": data[1], "small": be_u16(data, 2), "word": f"0x{be_u32(data, 4):08X}",
        }
    if can_id == 0x6C2:
        event = data[1] != 0
        return {
            "sequence": data[0], "chip_mask": data[1],
            "full_restart": data[2] & 1 if event else None,
            "bms_ok_dropped": data[2] >> 1 & 1 if event else None,
            # None: no event yet, or a full restart that still runs.
            "duration_ms": be_u16(data, 3) if data[2] & 4 else None,
            "quiet_recoveries": data[5], "full_restarts": data[6],
        }
    if can_id == 0x6C1:
        # None: the AMS marked the value not valid.
        flags = data[0]
        chips, parallel = bool(flags & 0x01), bool(flags & 0x02)
        weak, warning = bool(flags & 0x08), bool(flags & 0x04)
        return {
            "sequence": data[1],
            "chip_resets": data[2] if chips else None,
            "chain_restarts": data[3] if chips else None,
            "weak_0p1pct": be_u16(data, 4) if weak else None,
            "weak_seg": data[6] >> 4 if weak else None,
            "weak_cell": data[6] & 0x0F if weak else None,
            "weak_held": int(bool(flags & 0x10)) if weak else None,
            "parallel_warn": int(warning) if parallel else None,
            "parallel_seg": data[7] >> 4 if parallel and warning else None,
            "parallel_cell": data[7] & 0x0F if parallel and warning else None,
        }
    if can_id == 0x6F0:
        flags = data[3]
        return {
            "protocol_version": data[0],
            "last_protected_sequence": data[1],
            "last_detail_snapshot_sequence": data[2],
            "ams_fresh": int(bool(flags & 0x01)),
            "authority_valid": int(bool(flags & 0x02)),
            "detail_snapshot_complete": int(bool(flags & 0x04)),
            "ecu_raw_logger_overflow": int(bool(flags & 0x08)),
            "ecu_logger_crashed": int(bool(flags & 0x10)),
            "ecu_side_task_stopped": int(bool(flags & 0x20)),
            "flags": flags,
            "rx_drop_diag": be_u16(data, 4),
            "uptime_counter": be_u16(data, 6),
        }
    return {}


# chip_reset_t of shared/diag/chip_supply.h.
CHIP_RESETS = ("unknown", "power-up", "brown-out", "watchdog", "software", "reset pin")

# RCC_CSR reset flags, as stored in the reset_cause column.
RESET_FLAGS = {
    25: "brown-out", 26: "reset pin", 27: "power-on", 28: "software",
    29: "watchdog", 30: "window watchdog", 31: "low power",
}


# ecu_torque_clamp_reason_t, in order.
REJECTION_REASONS = (
    "none", "zero request", "input invalid", "calibration invalid", "AMS limit invalid",
    "direction inhibit", "current limit", "reversal wait", "search exhausted",
    "limit tightened late", "transition limit", "operating point changed",
    "CM200 capability below the command", "current trip", "execution bound", "command too old")


# torque_by_t of ECU/logic/torque/torque_chain.h, in order: torque_set_by, and the bits of
# torque_lowered_by.
TORQUE_BY = ("pedal", "fault", "not_ready", "lift_pedal", "inverter_limit", "ceiling", "ramp",
             "battery_limit", "too_late", "changed_before_send")


def summarize_torque(rows: list[dict[str, str]]) -> None:
    """What lowered the torque, in how many rows."""
    if "torque_lowered_by" not in rows[0]:
        return
    masks = [int(row["torque_lowered_by"]) for row in rows]
    count = {name: sum(mask >> bit & 1 for mask in masks) for bit, name in enumerate(TORQUE_BY)}
    found = [f"{name} {n}" for name, n in sorted(count.items(), key=lambda c: -c[1]) if n]
    print(f"torque lowered by (rows of {len(rows)}): {', '.join(found) or 'nothing'}")


def write_noise(path: Path, records) -> int:
    """One row per noise spectrum, with the motor's and the inverter's frequency at that time."""
    motor_hz = switching = None
    peaks: list[dict[str, Any]] = []
    rows = 0
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_ms", "inverter_switching_kHz", "motor_electrical_Hz", "peak_1", "peak_2",
                         "peak_3", *[f"rms_mv_{c}_{b}" for c in ("50a", "800a")
                                     for b in ("to_1kHz", "1_to_10kHz", "10_to_50kHz")], "stream_starts"])
        for ts, _, can_id, dlc, _, data in records:
            if dlc != 8:
                continue
            if can_id == 0x0A5:
                motor_hz = abs(le_i16(data, 2)) * 10 / 60    # 10 pole pairs
            elif can_id == 0x0AA:
                switching = data[1]
            elif can_id == 0x6C7:
                fields = decode_fields(can_id, data)
                if "peak" in fields:
                    peaks = (peaks if fields["peak"] > 1 else []) + [fields]
                    continue
                words = [noise_words(p, motor_hz, switching) if p["hz"] else "" for p in peaks]
                writer.writerow([ts, "" if switching is None else switching,
                                 "" if motor_hz is None else round(motor_hz, 1), *(words + [""] * 3)[:3],
                                 *[v for k, v in fields.items() if k.startswith("rms_mv")],
                                 fields["stream_starts"]])
                rows += 1
    return rows


def summarize_session(path: Path) -> None:
    """Print firmware, reset cause, CAN errors and raw sensor ranges."""
    number = path.stem[3:]
    for name, wanted in ((f"META{number}.TXT", ("ecu_image=", "ams_image=")),
                         (f"EVT{number}.CSV", (",AMS_FW,",))):
        side = path.with_name(name)
        if side.exists():
            for line in side.read_text(errors="replace").splitlines():
                if any(key in line for key in wanted):
                    print(line)
    with path.open(newline="", errors="replace") as stream:
        # A row cut short by a power loss is left out.
        rows = [row for row in csv.DictReader(stream) if None not in row.values()]
    print(f"rows: {len(rows)}")
    if not rows or "reset_cause" not in rows[0]:
        return
    summarize_torque(rows)
    cause = int(rows[0]["reset_cause"])
    names = [text for bit, text in RESET_FLAGS.items() if cause >> bit & 1]
    print(f"reset cause: {', '.join(names) or 'none'} (0x{cause:08X})")
    for key in ("can_soft_errors", "can_resends"):
        print(f"{key}: {rows[0][key]} at the start, {rows[-1][key]} at the end")
    for key in ("apps1_raw", "apps2_raw", "bse1_raw", "bse2_raw"):
        values = [int(row[key]) for row in rows]
        print(f"{key}: {min(values)} to {max(values)}")
    print(f"rows with HV while BMS_OK is low: {sum(row['hv_bms_warn'] == '1' for row in rows)}")
    if "noise_frames" in rows[0]:
        end = rows[-1]
        print(f"AMS noise: bus-offs {end['noise_bus_off']}, bad replies "
              + " ".join(end[f"noise_bad_seg{n}"] for n in range(1, 5))
              + f", SPI errors {end['noise_spi']}, bad current samples {end['noise_bad_current']}")
        print(f"SD card: {end['sd_retries']} blocks tried again, "
              f"{end['sd_restarts']} new sessions after an error")
    for board in ("ecu", "ams"):
        volts = [int(row[f"{board}_3v3_mV"]) for row in rows if row.get(f"{board}_3v3_mV", "-1000") != "-1000"]
        if volts:
            print(f"{board.upper()} 3.3 V supply: {min(volts)} to {max(volts)} mV, "
                  f"dips below 2.9 V: {rows[-1][f'{board}_supply_dips']}")
    if "ams_chip_resets" not in rows[0]:
        return
    # -1: not known, or the AMS does not send it.
    for key in ("ams_chip_resets", "ams_chain_restarts", "ams_weak_0p1pct"):
        values = [int(row[key]) for row in rows if row[key] != "-1"]
        print(f"{key}: {f'{min(values)} to {max(values)}' if values else 'not known'}")
    known = [row["ams_parallel_warn"] for row in rows if row["ams_parallel_warn"] != "-1"]
    print(f"rows with a parallel connection warning: {known.count('1') if known else 'not known'}")
    if "commit_rejections" not in rows[0]:
        return
    print(f"commit_rejections: {rows[0]['commit_rejections']} at the start, "
          f"{rows[-1]['commit_rejections']} at the end")
    reason = int(rows[-1]["last_rejection_reason"])
    name = REJECTION_REASONS[reason] if reason < len(REJECTION_REASONS) else "unknown"
    print(f"last rejection: {name} ({reason})")
    if "ams_reset_seq" not in rows[0]:
        return
    for key in ("ams_quiet_recoveries", "ams_full_restarts"):
        values = [int(row[key]) for row in rows if row[key] != "-1"]
        print(f"{key}: {f'{values[0]} at the start, {values[-1]} at the end' if values else 'not known'}")
    seen = None
    for row in rows:
        now = [row[key] for key in ("ams_reset_seq", "ams_reset_chips", "ams_reset_full",
                                    "ams_reset_bms_dropped", "ams_reset_ms")]
        if now[1] not in ("-1", "0") and now != seen:
            seen = now
            chips = [str(bit) for bit in range(8) if int(now[1]) >> bit & 1]
            print(f"  chip {', '.join(chips)} reset: {'full restart' if now[2] == '1' else 'quiet'}, "
                  f"{now[4] if now[4] != '-1' else 'still running, ?'} ms, "
                  f"BMS_OK {'dropped' if now[3] == '1' else 'stayed'}")


def iter_records(raw: bytes) -> Iterable[tuple[int, int, int, int, int, bytes]]:
    payload_bytes = len(raw) - HEADER_SIZE
    complete_records = payload_bytes // RECORD.size
    for index in range(complete_records):
        off = HEADER_SIZE + index * RECORD.size
        ts, seq, can_id, dlc, flags, data, _ = RECORD.unpack_from(raw, off)
        yield ts, seq, can_id, dlc, flags, data


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("-o", "--output", type=Path)
    parser.add_argument(
        "--no-derived", action="store_true",
        help="only write the one-row-per-CAN-frame CSV"
    )
    parser.add_argument(
        "--plot", action="store_true",
        help="also write *_plot.csv for PlotJuggler: time in s and one column per signal"
    )
    args = parser.parse_args()

    if args.input.suffix.lower() == ".csv":
        summarize_session(args.input)
        return 0

    output = args.output or args.input.with_suffix(".csv")
    raw = args.input.read_bytes()
    if len(raw) < HEADER_SIZE or raw[:7] != b"DERCAN1":
        raise SystemExit("not a DER26 raw CAN log")

    schema = raw[8]
    record_size = int.from_bytes(raw[10:12], "little")
    if record_size != RECORD.size:
        raise SystemExit(f"unsupported record size {record_size}")

    payload_bytes = len(raw) - HEADER_SIZE
    complete_records, trailing = divmod(payload_bytes, RECORD.size)
    records = list(iter_records(raw))

    with output.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "timestamp_ms", "sequence", "id_hex", "id_name", "dlc",
            "standard", "remote", "known_ams", "known_cm200", "parsed",
            "payload_hex", "decoded_fields_json", *[f"data{i}" for i in range(8)]
        ])
        for ts, seq, can_id, dlc, flags, data in records:
            valid_dlc = min(dlc, 8)
            fields = decode_fields(can_id, data)
            writer.writerow([
                ts, seq, f"0x{can_id:X}", ID_NAMES.get(can_id, ""), dlc,
                int(bool(flags & 1)), int(bool(flags & 2)),
                int(bool(flags & 4)), int(bool(flags & 8)),
                int(bool(flags & 16)), data[:valid_dlc].hex().upper(),
                json.dumps(fields, sort_keys=True, separators=(",", ":")) if fields else "",
                *data,
            ])

    derived_paths: list[Path] = []
    if not args.no_derived:
        stem = output.with_suffix("")
        cell_path = stem.parent / f"{stem.name}_ams_cells.csv"
        temp_path = stem.parent / f"{stem.name}_ams_temps.csv"
        snapshot_path = stem.parent / f"{stem.name}_ams_snapshots.csv"
        apm_path = stem.parent / f"{stem.name}_ams_apm.csv"
        ekf_path = stem.parent / f"{stem.name}_ams_ekf.csv"
        cov_path = stem.parent / f"{stem.name}_ams_ekf_cov.csv"
        soh_path = stem.parent / f"{stem.name}_ams_soh.csv"
        sop_path = stem.parent / f"{stem.name}_ams_sop.csv"
        fuse_path = stem.parent / f"{stem.name}_ams_fuse.csv"
        context = SnapshotContext()

        with (
            cell_path.open("w", newline="") as cell_stream,
            temp_path.open("w", newline="") as temp_stream,
            snapshot_path.open("w", newline="") as snapshot_stream,
            apm_path.open("w", newline="") as apm_stream,
            ekf_path.open("w", newline="") as ekf_stream,
            cov_path.open("w", newline="") as cov_stream,
            soh_path.open("w", newline="") as soh_stream,
            sop_path.open("w", newline="") as sop_stream,
            fuse_path.open("w", newline="") as fuse_stream,
        ):
            cell_writer = csv.writer(cell_stream)
            temp_writer = csv.writer(temp_stream)
            snap_writer = csv.writer(snapshot_stream)
            apm_writer = csv.writer(apm_stream)
            common_tuning = [
                "timestamp_ms", "can_sequence", "frame", "segment", "page",
                "horizon_index", "tuning_sequence",
            ]
            ekf_fields = common_tuning + [
                "soc_0p01pct", "vp1_mV", "vp2_mV",
                "measured_segment_mV", "predicted_segment_mV", "innovation_mV",
                "raw_segment_mV", "avg8_segment_mV", "iir_segment_mV",
                "pack_current_0p1A", "surface_temp_0p1C", "core_temp_0p1C",
                "measurement_sequence_low16", "current_sequence_low16",
                "measurement_age_10ms", "current_age_10ms", "fresh_temp_count",
                "model_domain_flags", "covariance_repair_count_low16", "soh_accepted_sat8",
                "soh_rejected_sat8", "instance_count", "power_valid",
                "power_authority_valid", "estimator_step", "source_tick_ms",
            ]
            cov_fields = common_tuning + [
                "p_soc_1e9", "p_vp1_1e9", "p_vp2_1e9", "p_r0_1e12",
                "measurement_r_1e9", "dt_clamp_count_low16",
                "innovation_reject_count_low16", "fault_flags_low16",
                "innovation_sigma_mV", "p_soc_vp1_1e7", "p_soc_vp2_1e7",
                "p_vp1_vp2_1e7",
            ]
            soh_fields = common_tuning + [
                "r0_uohm", "resistance_growth_1e4", "confidence_pct",
                "ekf_valid", "soh_status_low4", "r0_update_rejected", "flags",
                "reference_r0_uohm", "r0_variance_1e12",
                "r0_reject_flags_low16",
            ]
            sop_fields = common_tuning + [
                "raw_model_discharge_0p1A", "strategy_discharge_0p1A",
                "final_discharge_0p1A", "raw_model_charge_0p1A",
                "strategy_charge_0p1A", "final_charge_0p1A",
                "discharge_binding", "discharge_segment", "discharge_cell",
                "charge_binding", "charge_segment", "charge_cell",
                "discharge_min_cell_mV", "charge_max_cell_mV",
                "discharge_power_0p1kW", "charge_power_0p1kW",
                "sop_reason_flags_full32",
            ]
            fuse_fields = common_tuning + [
                "fuse_valid", "fuse_authority_valid", "budget_exhausted",
                "utilization_1e4", "estimated_temp_0p1C",
                "temperature_derating_1e4", "reason_flags_low8",
                "effective_current_0p1A", "equivalent_25C_current_0p1A",
                "usable_melt_time_0p1s", "fuse_cap_0p1A",
                "hardware_cap_0p1A", "sop_reason_flags_low16",
                "fuse_reason_flags_full16", "typical_melt_time_0p1s",
            ]
            ekf_writer = csv.DictWriter(ekf_stream, fieldnames=ekf_fields,
                                        extrasaction="ignore")
            cov_writer = csv.DictWriter(cov_stream, fieldnames=cov_fields,
                                        extrasaction="ignore")
            soh_writer = csv.DictWriter(soh_stream, fieldnames=soh_fields,
                                        extrasaction="ignore")
            sop_writer = csv.DictWriter(sop_stream, fieldnames=sop_fields,
                                        extrasaction="ignore")
            fuse_writer = csv.DictWriter(fuse_stream, fieldnames=fuse_fields,
                                         extrasaction="ignore")
            for writer in (ekf_writer, cov_writer, soh_writer, sop_writer, fuse_writer):
                writer.writeheader()
            context_header = [
                "logger_protocol", "logger_sequence", "phase", "phase_count",
                "measurement_sequence",
            ]
            cell_writer.writerow([
                "timestamp_ms", "can_sequence", *context_header,
                "segment", "cell_index_zero_based", "cell_number", "millivolts", "valid",
            ])
            temp_writer.writerow([
                "timestamp_ms", "can_sequence", *context_header,
                "segment", "sensor_index_zero_based", "temp_0p1C", "valid",
            ])
            snap_writer.writerow([
                "timestamp_ms", "can_sequence", *context_header,
            ])
            apm_writer.writerow([
                "timestamp_ms", "can_sequence", *context_header,
                "frame", "i1_0p01A", "i2_0p01A", "v1_0p1V", "v2_0p1V",
                "flags", "stage", "reason", "device_id", "conversion_count",
                "age_ms", "i1_raw", "vb1_raw", "conversion_phase",
                "calibration_profile",
            ])

            def ctx() -> list[int | None]:
                return [
                    context.version, context.logger_sequence, context.phase,
                    context.phase_count, context.measurement_sequence,
                ]

            for ts, seq, can_id, _dlc, _flags, data in records:
                if can_id == 0x6AD:
                    context = SnapshotContext(
                        version=data[0], logger_sequence=data[1], phase=data[2],
                        phase_count=data[3], measurement_sequence=be_u32(data, 4),
                    )
                    snap_writer.writerow([ts, seq, *ctx()])
                elif can_id == 0x6A0:
                    segment, start = data[0] & 0x07, data[1]
                    values = [be_u16(data, 2), be_u16(data, 4), be_u16(data, 6)]
                    for offset, raw_value in enumerate(values):
                        value = valid_cell_mv(raw_value)
                        index = start + offset
                        cell_writer.writerow([
                            ts, seq, *ctx(), segment, index, index + 1,
                            "" if value is None else value, int(value is not None),
                        ])
                elif can_id == 0x6A1:
                    segment, start = data[0] & 0x07, data[1]
                    values = [be_i16(data, 2), be_i16(data, 4), be_i16(data, 6)]
                    for offset, raw_value in enumerate(values):
                        value = valid_i16(raw_value)
                        temp_writer.writerow([
                            ts, seq, *ctx(), segment, start + offset,
                            "" if value is None else value, int(value is not None),
                        ])
                elif can_id in (0x6AE, 0x6AF, 0x6B0):
                    values: dict[str, Any] = decode_fields(can_id, data)
                    apm_writer.writerow([
                        ts, seq, *ctx(), ID_NAMES[can_id],
                        values.get("i1_0p01A", ""), values.get("i2_0p01A", ""),
                        values.get("v1_0p1V", ""), values.get("v2_0p1V", ""),
                        values.get("flags", ""), values.get("stage", ""),
                        values.get("reason", ""), values.get("device_id", ""),
                        values.get("conversion_count", ""), values.get("age_ms", ""),
                        values.get("i1_raw", ""), values.get("vb1_raw", ""),
                        values.get("conversion_phase", ""),
                        values.get("calibration_profile", ""),
                    ])
                elif 0x6B5 <= can_id <= 0x6C0:
                    values = decode_fields(can_id, data)
                    row = {
                        "timestamp_ms": ts, "can_sequence": seq,
                        "frame": ID_NAMES[can_id], **values,
                    }
                    if can_id in (0x6B5, 0x6B6, 0x6B9, 0x6BF):
                        ekf_writer.writerow(row)
                    elif can_id == 0x6B7:
                        cov_writer.writerow(row)
                    elif can_id == 0x6B8:
                        soh_writer.writerow(row)
                    elif can_id in (0x6BA, 0x6BB, 0x6BC, 0x6C0):
                        sop_writer.writerow(row)
                    else:
                        fuse_writer.writerow(row)

        derived_paths.extend([
            cell_path, temp_path, ekf_path, cov_path, soh_path, sop_path,
            fuse_path, snapshot_path, apm_path,
        ])

    if not args.no_derived and any(record[2] == 0x6C7 for record in records):
        noise_path = output.with_suffix("").parent / f"{output.with_suffix('').name}_ams_noise.csv"
        write_noise(noise_path, records)
        derived_paths.append(noise_path)

    if not args.no_derived and any(record[2] == 0x6CB for record in records):
        import fault_snapshot
        derived_paths.extend(fault_snapshot.write(output, records))

    if args.plot:
        from plot_signals import write_plot
        plot_path = output.with_suffix("").parent / f"{output.with_suffix('').name}_plot.csv"
        rows, signals = write_plot(plot_path, records, decode_fields)
        derived_paths.append(plot_path)
        print(f"plot rows={rows} signals={signals}")

    print(f"decoded schema={schema} records={complete_records} trailing_bytes={trailing}")
    print(output)
    for path in derived_paths:
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
