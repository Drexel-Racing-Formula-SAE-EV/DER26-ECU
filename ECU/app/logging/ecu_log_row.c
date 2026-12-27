/*
 * ecu_log_row.c
 * Author: Mahad Faisal* (2026)
 *
 * One row of ECU###.CSV. The names in the header and the values in ecu_log_row() have
 * the same order: a new column goes to the same place in both.
 */
#include "app/logging/ecu_log_row.h"

#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>

#include "user_diskio_spi.h"

#define NOT_KNOWN (-1000)

const char ecu_log_row_header[] =
    "ms,row,throttle_pct,brake_pct,rtd,hard_fault,soft_fault,startup_fault,"
    "fw_ok,mtr_en,mtr_on,brakelight,cool_press_milli,cool_flow_milli,"
    "cool_tin_mC,cool_tout_mC,cool_valid,cool_fault_flags,"
    "cool_pump_cmd_0p1pct,cool_pump_S_0p1pct,cool_pump_gate_0p1pct,"
    "cool_pump_flags,can_rx_ok,can_rx_ignored,"
    "can_rx_malformed,can_rx_remote,can_overrun,can_error,torque_target_0p1Nm,"
    "torque_command_0p1Nm,clamp_reason,clamp_valid,battery_authority,"
    "residual_fault,residual_violations,ams_allow,ams_stale,ams_bms_ok,"
    "ams_inhibit,ams_S,ams_E,ams_T,ams_H,ams_seq,ams_status_flags,"
    "ams_fault_flags,ams_pack_0p1V,ams_current_0p1A,ams_min_cell_mV,"
    "ams_max_cell_mV,ams_min_temp_0p1C,ams_max_temp_0p1C,ams_avg_temp_0p1C,"
    "ams_current_source,ams_current_quality,ams_current_age_ms,"
    "ams_logger_proto,ams_logger_seq,ams_logger_snapshot_seq,"
    "ams_logger_phase,ams_logger_phase_count,ams_logger_meas_seq,"
    "ams_logger_rx,ams_logger_age_ms,ams_detail_complete,ams_snapshot_gaps,"
    "ams_incomplete_snapshots,ams_phase_gaps,ams_cell_fragment_gaps,"
    "ams_temp_fragment_gaps,ams_duplicate_fragments,ams_out_of_order,"
    "ams_source_protected_deadline,ams_source_detail_superseded,"
    "ams_source_detail_recovery_drop,ams_source_protected_superseded,"
    "ams_source_tx_flags,apm_i1_0p01A,apm_i2_0p01A,"
    "apm_v1_0p1V,apm_v2_0p1V,apm_flags,apm_stage,apm_reason,"
    "power_valid,power_stale,dcl_0p1A,ccl_0p1A,dpl_W,cpl_W,cm200_ready,"
    "cm200_fault,cm200_speed_rpm,cm200_dc_0p1V,cm200_dc_0p1A,"
    "cm200_cmd_0p1Nm,cm200_feedback_0p1Nm,cm200_moduleA_0p1C,"
    "cm200_moduleB_0p1C,cm200_moduleC_0p1C,cm200_gate_0p1C,"
    "cm200_motor_0p1C,cm200_state,cm200_post_faults,cm200_run_faults,"
    "brake_warn,bse1_pct,bse2_pct,apps_warn,apps1_pct,apps2_pct,"
    "cm200_warn,echo_mismatches,"
    "apps1_raw,apps2_raw,bse1_raw,bse2_raw,can_soft_errors,can_resends,"
    "reset_cause,hv_bms_warn,"
    /* -1: not known, or the AMS is older than 0x6C1. */
    "ams_chip_resets,ams_chain_restarts,ams_weak_0p1pct,ams_weak_seg,"
    "ams_weak_cell,ams_weak_held,ams_parallel_warn,ams_parallel_seg,"
    "ams_parallel_cell,commit_rejections,last_rejection_reason,"
    /* -1: not known, or the AMS is older than 0x6C2. */
    "ams_reset_seq,ams_reset_chips,ams_reset_full,ams_reset_bms_dropped,"
    "ams_reset_ms,ams_quiet_recoveries,ams_full_restarts,"
    /* -1: not known, or the AMS is older than 0x6C3. Counts since the ECU started. */
    "ams_blockers,ams_limit_reason,noise_frames,noise_bus_off,noise_bad_seg1,"
    "noise_bad_seg2,noise_bad_seg3,noise_bad_seg4,noise_spi,noise_bad_current,"
    "sd_retries,sd_restarts,"
    /* -1000: not known, or the AMS is older than 0x6C6. */
    "ecu_3v3_mV,ecu_chip_0p1C,ecu_supply_dips,ams_3v3_mV,ams_chip_0p1C,ams_supply_dips,"
    "seg1_chip_mV,seg1_chip_dig_mV,seg1_chip_0p1C,seg2_chip_mV,seg2_chip_dig_mV,seg2_chip_0p1C,"
    "seg3_chip_mV,seg3_chip_dig_mV,seg3_chip_0p1C,seg4_chip_mV,seg4_chip_dig_mV,seg4_chip_0p1C,"
    /* After each step of logic/torque/torque_chain.h, all of the same pedal cycle. */
    "torque_pedal_0p1Nm,torque_inverter_0p1Nm,torque_ceiling_0p1Nm,torque_ramp_0p1Nm,"
    "torque_battery_0p1Nm,torque_sent_0p1Nm,torque_set_by,torque_lowered_by,"
    /* The last sample. -32768: the sensor does not work. CAN###.BIN has all of them. */
    "acc_x_mg,acc_y_mg,acc_z_mg,gyro_x_0p1dps,gyro_y_0p1dps,gyro_z_0p1dps\r\n";

static int32_t float_to_milli(float value)
{
    if(!isfinite(value)) return INT32_MIN;
    if(value >= 2147483.0f) return INT32_MAX;
    if(value <= -2147483.0f) return INT32_MIN;
    return (int32_t)(value * 1000.0f);
}

static bool append_field(char *line, size_t size, size_t *used,
                         const char *fmt, ...)
{
    if((line == NULL) || (used == NULL) || (*used >= size)) return false;
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(&line[*used], size - *used, fmt, args);
    va_end(args);
    if((n < 0) || ((size_t)n >= (size - *used))) return false;
    *used += (size_t)n;
    return true;
}

/* Bit n: torque_by_t n lowered the torque since the last row. */
static uint32_t lowered_since_last_row(const torque_log_t *torque, uint16_t seen[TORQUE_BY_COUNT])
{
    uint32_t mask = 0u;
    for(uint32_t i = 0u; i < TORQUE_BY_COUNT; i++)
    {
        if(torque->lowered[i] != seen[i]) mask |= 1u << i;
        seen[i] = torque->lowered[i];
    }
    return mask;
}

size_t ecu_log_row(char *line, size_t size, const app_data_t *app, const log_feed_t *f,
                   uint32_t rows, uint32_t card_restarts, uint16_t lowered_seen[TORQUE_BY_COUNT])
{
    size_t n = 0u;
    uint32_t logger_age;

    const decoded_snapshot_t s = f->row;
    logger_age = (s.ams_logger_last_rx_tick != 0u) ?
                 (uint32_t)(s.now - s.ams_logger_last_rx_tick) : UINT32_MAX;

#define FMT(...) do { if(!append_field(line, size, &n, __VA_ARGS__)) return 0u; } while(0)
    FMT("%lu,%lu", (unsigned long)s.now,
        (unsigned long)rows);
#define U(v) FMT(",%lu", (unsigned long)(v))
#define I(v) FMT(",%ld", (long)(v))
    I(s.throttle); I(s.brake); U(s.rtd); U(s.hard_fault); U(s.soft_fault);
    U(s.startup_fault); U(s.fw_ok); U(s.mtr_en); U(s.mtr_on); U(s.brakelight);
    I(float_to_milli(s.cool_pressure)); I(float_to_milli(s.cool_flow));
    I(float_to_milli(s.cool_tin)); I(float_to_milli(s.cool_tout)); U(s.cool_valid);
    U(s.cool_fault_flags); I(float_to_deci(s.cool_pump_cmd));
    I(float_to_deci(s.cool_pump_s)); I(float_to_deci(s.cool_pump_gate));
    U(s.cool_pump_flags);
    U(s.can_rx_ok); U(s.can_ignored); U(s.can_malformed); U(s.can_remote);
    U(s.can_overrun); U(s.can_error); I(s.target_torque); I(s.command_torque);
    U(s.clamp_reason); U(s.clamp_valid); U(s.battery_authority);
    U(s.residual_fault); U(s.residual_violations);
    U(s.ams_allow); U(s.ams_stale); U(s.ams_bms_ok);
    U(s.ams_bms_inhibited); U(s.ams_status_valid);
    U(s.ams_electrical_valid); U(s.ams_thermal_valid);
    U(s.ams_health_valid); U(s.ams_sequence);
    U(s.ams_status_flags); U(s.ams_fault_flags);
    U(s.ams_pack_0p1v); I(s.ams_current_0p1a);
    U(s.ams_min_cell_mv); U(s.ams_max_cell_mv); I(s.ams_min_temp_0p1c);
    I(s.ams_max_temp_0p1c); I(s.ams_avg_temp_0p1c);
    U(s.ams_current_source); U(s.ams_current_quality); U(s.ams_current_age_ms);
    U(s.ams_logger_proto); U(s.ams_logger_seq);
    U(s.ams_logger_snapshot_seq); U(s.ams_logger_phase);
    U(s.ams_logger_phase_count); U(s.ams_logger_meas_seq);
    U(s.ams_logger_rx); U(logger_age);
    U(s.ams_detail_complete); U(s.ams_snapshot_gaps);
    U(s.ams_incomplete_snapshots); U(s.ams_phase_gaps);
    U(s.ams_cell_fragment_gaps); U(s.ams_temp_fragment_gaps);
    U(s.ams_duplicate_fragments); U(s.ams_out_of_order);
    U(s.ams_source_protected_deadline); U(s.ams_source_detail_superseded);
    U(s.ams_source_detail_recovery_drop); U(s.ams_source_protected_superseded);
    U(s.ams_source_tx_flags);
    I(s.apm_i1_0p01a); I(s.apm_i2_0p01a);
    U(s.apm_v1_0p1v); U(s.apm_v2_0p1v);
    U(s.apm_flags); U(s.apm_stage); U(s.apm_reason);
    U(s.power_valid); U(s.power_stale);
    I(s.dcl_0p1a); I(s.ccl_0p1a); I(s.dpl_w); I(s.cpl_w);
    U(s.cm200_ready); U(s.cm200_fault);
    I(s.cm200_speed_rpm); I(s.cm200_dc_0p1v);
    I(s.cm200_dc_0p1a); I(s.cm200_cmd_0p1nm);
    I(s.cm200_feedback_0p1nm); I(s.cm200_module_a_0p1c);
    I(s.cm200_module_b_0p1c); I(s.cm200_module_c_0p1c);
    I(s.cm200_gate_0p1c); I(s.cm200_motor_0p1c);
    U(s.cm200_state); U(s.cm200_post_faults); U(s.cm200_run_faults);
    U(s.brake_warn); I(s.bse1_pct); I(s.bse2_pct);
    U(s.apps_warn); I(s.apps1_pct); I(s.apps2_pct);
    U(s.cm200_warn); U(s.echo_mismatches);
    /* Single words, each read in one access: no need for the snapshot, which
     * is at its size limit. */
    U(app->board.apps1.count); U(app->board.apps2.count);
    U(app->board.bse1.count); U(app->board.bse2.count);
    U(app->can_soft_error_count); U(app->board.canbus.tx_resend_count);
    U(app->reset_cause); U(app->hv_bms_warning);
    const ams_cell_info_t cells = f->cells;
    const ams_chip_reset_t reset = f->reset;
    I(cells.chip_resets); I(cells.chain_restarts); I(cells.weak_charge_0p1pct);
    I(cells.weak_segment); I(cells.weak_cell); I(cells.weak_held);
    I(cells.parallel_warning); I(cells.parallel_segment); I(cells.parallel_cell);
    U(app->board.canbus.commit_rejections); U(app->board.canbus.last_rejection_reason);
    I(reset.sequence); I(reset.chip_mask); I(reset.full); I(reset.bms_dropped);
    I(reset.duration_ms); I(reset.quiet_count); I(reset.full_count);
    const ecu_ams_noise_t noise = f->noise;
    user_spi_sd_diag_t card;
    USER_SPI_get_diag(&card);
    I(f->blockers); I(f->limit_reason);
    U(noise.frames); U(noise.bus_off);
    for(size_t i = 0u; i < 4u; i++) U(noise.bad_reply[i]);
    U(noise.spi_error); U(noise.bad_current);
    U(card.retries); U(card_restarts);
    const chip_supply_t own = f->own_supply;
    I(own.valid ? (int32_t)own.supply_mv : NOT_KNOWN);
    I(own.valid ? (int32_t)own.temp_deci_c : NOT_KNOWN);
    U(own.dips);
    const ecu_ams_supply_t ams_chip = f->ams_supply[ECU_AMS_CELL_CHIPS];
    I(ams_chip.valid ? ams_chip.supply_mv : NOT_KNOWN);
    I(ams_chip.valid ? ams_chip.temp_deci_c : NOT_KNOWN);
    I(ams_chip.valid ? ams_chip.last : NOT_KNOWN);
    for(uint8_t i = 0u; i < ECU_AMS_CELL_CHIPS; i++)
    {
        const ecu_ams_supply_t chip = f->ams_supply[i];
        I(chip.valid ? chip.supply_mv : NOT_KNOWN);
        I(chip.valid ? chip.last : NOT_KNOWN);
        I(chip.valid ? chip.temp_deci_c : NOT_KNOWN);
    }
    const torque_log_t *torque = &f->torque;
    I(torque->pedal_0p1nm); I(torque->inverter_0p1nm); I(torque->ceiling_0p1nm);
    I(torque->ramp_0p1nm); I(torque->battery_0p1nm); I(torque->sent_0p1nm);
    U(torque->changed_before_send ? (uint8_t)TORQUE_BY_CHANGED_BEFORE_SEND : torque->by);
    U(lowered_since_last_row(torque, lowered_seen));
    const mpu6050_t *const acc = &app->board.mpu6050;
    const bool acc_ok = !app->acc_fault;
    I(acc_ok ? float_to_milli(acc->x_acc) : INT16_MIN); I(acc_ok ? float_to_milli(acc->y_acc) : INT16_MIN);
    I(acc_ok ? float_to_milli(acc->z_acc) : INT16_MIN);
    I(acc_ok ? float_to_deci(acc->x_gyro) : INT16_MIN); I(acc_ok ? float_to_deci(acc->y_gyro) : INT16_MIN);
    I(acc_ok ? float_to_deci(acc->z_gyro) : INT16_MIN);
    FMT("\r\n");
#undef I
#undef U
#undef FMT
    return n;
}
