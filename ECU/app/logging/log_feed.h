/*
 * log_feed.h - what the logger takes from the rest of the ECU.
 * Author: Mahad Faisal* (2026)
 *
 * Everything that needs a critical section, a register or another task's memory is done
 * here. Normally the logger calls it itself. With ECU_LOGGER_CONTAINED the logger may only
 * read memory, and the "Log feed" task of logger_guard.c does it.
 */
#ifndef LOG_FEED_H
#define LOG_FEED_H
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "app/app.h"
#include "app/logging/ecu_event_log.h"
#include "shared/diag/chip_supply.h"
#include "shared/log/crash_log.h"

typedef struct
{
    uint32_t now;
    int throttle, brake;
    uint8_t rtd;
    bool hard_fault, soft_fault, startup_fault;
    bool fw_ok, mtr_en, mtr_on, brakelight, brake_warn;
    int8_t bse1_pct, bse2_pct, apps1_pct, apps2_pct;
    bool apps_warn;
    uint8_t cm200_warn;
    uint16_t echo_mismatches;
    float cool_pressure, cool_flow, cool_tin, cool_tout;
    bool cool_valid;
    uint16_t cool_fault_flags;
    float cool_pump_cmd, cool_pump_s, cool_pump_gate;
    uint8_t cool_pump_flags;
    uint32_t can_rx_ok, can_ignored, can_malformed, can_remote;
    uint32_t can_overrun, can_error;
    int16_t target_torque, command_torque;
    uint8_t clamp_reason, battery_authority;
    bool clamp_valid, residual_fault;
    uint32_t residual_violations;

    /* Only fields serialized to ECU###.CSV are copied from the AMS/CM200
     * objects.  Do not memcpy the complete protocol state while interrupts are
     * masked: those objects contain large cell/temp and protocol histories and
     * are not needed by the logger. */
    bool ams_allow, ams_stale, ams_bms_ok, ams_bms_inhibited;
    bool ams_status_valid, ams_electrical_valid, ams_thermal_valid;
    bool ams_health_valid;
    uint8_t ams_sequence, ams_status_flags, ams_fault_flags;
    uint16_t ams_pack_0p1v;
    int16_t ams_current_0p1a;
    uint16_t ams_min_cell_mv, ams_max_cell_mv;
    int16_t ams_min_temp_0p1c, ams_max_temp_0p1c, ams_avg_temp_0p1c;
    uint8_t ams_current_source, ams_current_quality;
    uint16_t ams_current_age_ms;
    uint8_t ams_logger_proto, ams_logger_seq, ams_logger_snapshot_seq;
    uint8_t ams_logger_phase, ams_logger_phase_count;
    uint32_t ams_logger_meas_seq, ams_logger_rx, ams_logger_last_rx_tick;
    bool ams_detail_complete;
    uint32_t ams_snapshot_gaps, ams_incomplete_snapshots, ams_phase_gaps;
    uint32_t ams_cell_fragment_gaps, ams_temp_fragment_gaps;
    uint32_t ams_duplicate_fragments, ams_out_of_order;
    uint16_t ams_source_protected_deadline, ams_source_detail_superseded;
    uint16_t ams_source_detail_recovery_drop;
    uint8_t ams_source_protected_superseded, ams_source_tx_flags;
    int16_t apm_i1_0p01a, apm_i2_0p01a;
    uint16_t apm_v1_0p1v, apm_v2_0p1v;
    uint8_t apm_flags, apm_stage, apm_reason;
    bool power_valid, power_stale;
    int32_t dcl_0p1a, ccl_0p1a, dpl_w, cpl_w;

    bool cm200_ready, cm200_fault;
    int16_t cm200_speed_rpm, cm200_dc_0p1v, cm200_dc_0p1a;
    int16_t cm200_cmd_0p1nm, cm200_feedback_0p1nm;
    int16_t cm200_module_a_0p1c, cm200_module_b_0p1c;
    int16_t cm200_module_c_0p1c, cm200_gate_0p1c, cm200_motor_0p1c;
    uint8_t cm200_state;
    uint32_t cm200_post_faults, cm200_run_faults;
} decoded_snapshot_t;

/* Keep the interrupt-masked logger snapshot small enough that future protocol
 * growth cannot silently reintroduce the old whole-object critical copy. */
_Static_assert(sizeof(decoded_snapshot_t) <= 256u,
               "decoded logger snapshot critical copy exceeded 256 bytes");

/* Everything of one row, and the texts and records that arrive over CAN. */
typedef struct
{
    decoded_snapshot_t row;
    torque_log_t torque;
    ams_cell_info_t cells;
    ams_chip_reset_t reset;
    ecu_ams_noise_t noise;
    int32_t blockers, limit_reason;
    chip_supply_t own_supply;
    ecu_ams_supply_t ams_supply[ECU_AMS_CELL_CHIPS + 1u];
    char ams_fw[80];
    bool ams_fw_known;
    uint32_t ams_fw_crc;
    uint32_t ams_crash_count;   /* a new count is a new crash record */
    crash_record_t ams_crash;
    crash_calls_t ams_calls;
    uint8_t brownout_code;
} log_feed_t;

static inline int32_t float_to_deci(float value)
{
    if(!isfinite(value)) return INT32_MIN;
    if(value >= 214748364.0f) return INT32_MAX;
    if(value <= -214748364.0f) return INT32_MIN;
    return (int32_t)(value * 10.0f);
}

/* A register of the chip that changed. */
typedef struct
{
    uint8_t number;
    const char *name;
    uint32_t was, is;
} log_register_t;

/* The logger: the newest values. */
void log_feed_read(const app_data_t *app, log_feed_t *out);
/* *seen counts the ones the logger has taken. */
bool log_feed_register(uint32_t *seen, log_register_t *out);
/* Timelines given back so far, see ecu_data_logger_timelines_saved(). */
uint32_t log_feed_timelines_released(void);

/* Once per pass of the logger, before it. */
void log_feed_step(const app_data_t *app, uint32_t now_ms);

/* ECU_LOGGER_CONTAINED only: the "Log feed" task, and the time for a file of the card. */
void log_feed_publish(const app_data_t *app);
#endif
