/* log_feed.c - see log_feed.h. Author: Mahad Faisal* (2026) */
#include "app/logging/log_feed.h"

#include <string.h>

#include "app/can/ecu_broadcast.h"
#include "app/logging/ecu_data_logger.h"
#include "app/logging/ecu_reg_table.h"
#include "app/logging/ecu_rtos_log.h"
#include "app/update/ecu_ams_link.h"
#include "shared/diag/fpu_flags.h"
#include "drivers/task_time.h"
#include "shared/diag/timeline.h"
#include "fatfs.h"
#include "main.h"

#define REGISTERS 4u

static log_register_t changed[REGISTERS];
static volatile uint32_t changed_count;
static volatile uint32_t timelines_released;

static void capture_snapshot(const app_data_t *app, decoded_snapshot_t *s)
{
    /* The snapshot is logger-task-owned. Clear it before masking interrupts so
     * the critical section contains only the bounded coherent field copy. */
    memset(s, 0, sizeof(*s));
    taskENTER_CRITICAL();
    s->now = HAL_GetTick();
    s->throttle = app->throttle;
    s->brake = app->brake;
    s->rtd = (uint8_t)app->rtd_mode;
    s->hard_fault = app->hard_fault;
    s->soft_fault = app->soft_fault;
    s->startup_fault = app->startup_fault;
    s->fw_ok = app->fw_state;
    s->mtr_en = app->cascadia_en;
    s->mtr_on = app->cascadia_on;
    s->brakelight = app->brakelight;
    s->brake_warn = app->bse_warning;
    s->bse1_pct = (int8_t)app->board.bse1.percent;
    s->bse2_pct = (int8_t)app->board.bse2.percent;
    s->apps_warn = app->apps_warning;
    s->apps1_pct = (int8_t)(100.0f - app->board.apps1.percent);
    s->apps2_pct = (int8_t)(100.0f - app->board.apps2.percent);
    s->cool_pressure = app->coolant_pressure;
    s->cool_flow = app->coolant_flow;
    s->cool_tin = app->coolant_temp_in;
    s->cool_tout = app->coolant_temp_out;
    s->cool_valid = app->coolant_telemetry_valid;
    s->cool_fault_flags = app->coolant_fault_flags;
    s->cool_pump_cmd = app->coolant_pump_command_percent;
    s->cool_pump_s = app->coolant_pump_s_duty_percent;
    s->cool_pump_gate = app->coolant_pump_gate_duty_percent;
    s->cool_pump_flags = app->coolant_pump_flags;
    s->can_rx_ok = app->board.canbus.rx_accepted_count;
    s->can_ignored = app->board.canbus.rx_ignored_count;
    s->can_malformed = app->board.canbus.rx_malformed_count;
    s->can_remote = app->board.canbus.rx_remote_count;
    s->can_overrun = app->can_rx_overrun_count;
    s->can_error = app->can_error_code;
    s->target_torque = app->cm200_target_torque_0p1nm;
    s->command_torque = app->cm200_command_torque_0p1nm;
    s->clamp_reason = app->torque_clamp_reason;
    s->clamp_valid = app->torque_clamp_output_valid;
    s->battery_authority = app->battery_authority_state;
    s->residual_fault = app->current_model_residual_fault;
    s->residual_violations = app->current_residual_violation_count;

    const ams_t *ams = &app->board.ams;
    s->ams_allow = ams_allows_torque(ams);
    s->ams_stale = ams->stale;
    s->ams_bms_ok = ams->bms_ok;
    s->ams_bms_inhibited = ams->bms_inhibited;
    s->ams_status_valid = ams->compact_status_valid;
    s->ams_electrical_valid = ams->compact_electrical_valid;
    s->ams_thermal_valid = ams->compact_thermal_valid;
    s->ams_health_valid = ams->compact_health_valid;
    s->ams_sequence = ams->compact_sequence;
    s->ams_status_flags = ams->compact_status_flags;
    s->ams_fault_flags = ams->compact_fault_flags;
    s->ams_pack_0p1v = ams->pack_voltage_0p1v;
    s->ams_current_0p1a = ams->pack_current_0p1a;
    s->ams_min_cell_mv = ams->min_cell_mv;
    s->ams_max_cell_mv = ams->max_cell_mv;
    s->ams_min_temp_0p1c = ams->min_temp_0p1c;
    s->ams_max_temp_0p1c = ams->max_temp_0p1c;
    s->ams_avg_temp_0p1c = ams->avg_temp_0p1c;
    s->ams_current_source = ams->current_source;
    s->ams_current_quality = ams->current_quality;
    s->ams_current_age_ms = ams->current_sample_age_ms;
    s->ams_logger_proto = ams->logger_protocol_version;
    s->ams_logger_seq = ams->logger_sequence;
    s->ams_logger_snapshot_seq = ams->logger_snapshot_sequence;
    s->ams_logger_phase = ams->logger_phase;
    s->ams_logger_phase_count = ams->logger_phase_count;
    s->ams_logger_meas_seq = ams->logger_measurement_sequence;
    s->ams_logger_rx = ams->logger_rx_count;
    s->ams_logger_last_rx_tick = ams->logger_last_rx_tick;
    s->ams_detail_complete = ams->logger_snapshot_complete;
    s->ams_snapshot_gaps = ams->logger_snapshot_gap_count;
    s->ams_incomplete_snapshots = ams->logger_incomplete_snapshot_count;
    s->ams_phase_gaps = ams->logger_phase_gap_count;
    s->ams_cell_fragment_gaps = ams->logger_cell_fragment_gap_count;
    s->ams_temp_fragment_gaps = ams->logger_temp_fragment_gap_count;
    s->ams_duplicate_fragments = ams->logger_duplicate_fragment_count;
    s->ams_out_of_order = ams->logger_out_of_order_count;
    s->ams_source_protected_deadline = ams->tx_sched_protected_deadline_miss;
    s->ams_source_detail_superseded = ams->tx_sched_detail_superseded;
    s->ams_source_detail_recovery_drop = ams->tx_sched_detail_recovery_discard;
    s->ams_source_protected_superseded = ams->tx_sched_protected_superseded;
    s->ams_source_tx_flags = ams->tx_sched_flags;
    s->apm_i1_0p01a = ams->apm_current1_0p01a;
    s->apm_i2_0p01a = ams->apm_current2_0p01a;
    s->apm_v1_0p1v = ams->apm_voltage1_0p1v;
    s->apm_v2_0p1v = ams->apm_voltage2_0p1v;
    s->apm_flags = ams->apm_flags;
    s->apm_stage = ams->apm_stage;
    s->apm_reason = ams->apm_reason;
    s->power_valid = ams->power_authority_valid;
    s->power_stale = ams->power_authority_stale;
    if(ams->power_authority_valid)
    {
        s->dcl_0p1a = float_to_deci(
            ams->power_authority.discharge.current_limit_a);
        s->ccl_0p1a = float_to_deci(
            ams->power_authority.charge_regen.current_limit_a);
        s->dpl_w = (int32_t)ams->power_authority.discharge.power_limit_w;
        s->cpl_w = (int32_t)ams->power_authority.charge_regen.power_limit_w;
    }

    const cm200_t *cm200 = &app->board.cm200;
    s->cm200_ready = app->cm200_ready;
    s->cm200_fault = app->cm200_fault;
    s->cm200_speed_rpm = cm200->motor_speed_rpm;
    s->cm200_dc_0p1v = cm200->dc_bus_voltage_0p1v;
    s->cm200_dc_0p1a = cm200->dc_bus_current_0p1a;
    s->cm200_cmd_0p1nm = cm200->commanded_torque_0p1nm;
    s->cm200_feedback_0p1nm = cm200->torque_feedback_0p1nm;
    s->cm200_module_a_0p1c = cm200->module_a_temp_0p1c;
    s->cm200_module_b_0p1c = cm200->module_b_temp_0p1c;
    s->cm200_module_c_0p1c = cm200->module_c_temp_0p1c;
    s->cm200_gate_0p1c = cm200->gate_driver_temp_0p1c;
    s->cm200_motor_0p1c = cm200->motor_temp_0p1c;
    s->cm200_state = cm200->inverter_state;
    s->cm200_post_faults = cm200->post_faults;
    s->cm200_run_faults = cm200->run_faults;
    s->cm200_warn = (uint8_t)((cm200->torque_echo_warning ? 1u : 0u) |
                              (cm200->counter_warning ? 2u : 0u) |
                              (cm200->timer_warning ? 4u : 0u));
    s->echo_mismatches = (cm200->torque_echo_mismatch_total > UINT16_MAX) ?
        UINT16_MAX : (uint16_t)cm200->torque_echo_mismatch_total;
    taskEXIT_CRITICAL();
}

static void capture(const app_data_t *app, log_feed_t *f)
{
    capture_snapshot(app, &f->row);
    taskENTER_CRITICAL();
    f->torque = app->torque_log;
    taskEXIT_CRITICAL();
    taskENTER_CRITICAL();
    f->cells = ams_cell_info(&app->board.ams, HAL_GetTick());
    f->reset = ams_chip_reset(&app->board.ams, HAL_GetTick());
    taskEXIT_CRITICAL();
    f->noise = ecu_event_log_noise();
    f->blockers = ecu_event_log_blockers(HAL_GetTick());
    f->limit_reason = ecu_event_log_limit_reason(HAL_GetTick());
    f->own_supply = chip_supply_get();
    for(uint8_t i = 0u; i <= ECU_AMS_CELL_CHIPS; i++) f->ams_supply[i] = ecu_event_log_supply(i, HAL_GetTick());
    f->ams_fw_known = ecu_ams_fw_text(f->ams_fw, sizeof(f->ams_fw), &f->ams_fw_crc);
    f->ams_crash_count = ecu_event_log_ams_crash(&f->ams_crash, &f->ams_calls);
    f->brownout_code = ecu_brownout_code();
}

/* The ECU's own numbers, in the same form as the AMS sends its own in 0x6C8 and 0x6C9.
 * These two IDs are only in the raw log, and on the bus with ECU_PI_BROADCAST. */
#define ECU_TASK_LOG_ID       0x6F2u
#define ECU_CAN_ERRORS_LOG_ID 0x6F3u
#define ECU_TASK_PERIOD_MS    100u
#define ECU_CAN_ERRORS_PERIOD_MS 1000u

static void to_ring(uint32_t id, const uint8_t payload[8])
{
    taskENTER_CRITICAL();   /* the CAN receive task writes the ring too */
    ecu_data_logger_can_rx(id, true, false, 8u, payload, false, false, false, HAL_GetTick());
    taskEXIT_CRITICAL();
    if(ECU_PI_BROADCAST) ecu_broadcast_add(id, payload);
}

static void run_stats(const app_data_t *app, uint32_t now)
{
    /* Tools/logs/decode_can_log.py has the same order. */
    enum { TASKS = ECU_LOG_TASKS };
    TaskHandle_t handle[TASKS];
    ecu_rtos_log_tasks(app, handle);
    static uint32_t cycles[TASKS], read_ms[TASKS];
    static uint32_t task_ms, errors_ms;
    static uint8_t number, sequence;
    static can_errors_t sent;
    uint8_t payload[8];

    const rtos_queue_t raw = ecu_data_logger_raw_queue();
    if(ecu_rtos_log_next(app, &raw, now, payload)) to_ring(ECU_RTOS_LOG_ID, payload);
    if((uint32_t)(now - errors_ms) >= ECU_CAN_ERRORS_PERIOD_MS)
    {
        errors_ms = now;
        const uint32_t esr = CAN1->ESR;
        const can_errors_t errors = app->can_errors;
        can_errors_encode(&errors, &sent, (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos),
                          (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos), sequence++, payload);
        sent = errors;
        to_ring(ECU_CAN_ERRORS_LOG_ID, payload);
    }
    if((uint32_t)(now - task_ms) < ECU_TASK_PERIOD_MS) return;
    task_ms = now;
    const TaskHandle_t task = handle[number];
    task_time_t time;
    if(task_time_get(task, &time))
    {
        const uint32_t cycles_per_ms = SystemCoreClock / 1000u;
        const uint64_t window = (uint64_t)(now - read_ms[number]) * cycles_per_ms;
        const uint64_t load = (window != 0u) ?
            (((uint64_t)(uint32_t)(time.cycles - cycles[number]) * 1000u) / window) : 0u;
        const uint32_t longest = time.longest / (cycles_per_ms / 100u);
        const run_task_t t = {
            .task = number, .fpu = fpu_flags_take(task),
            .cpu_permille = (uint16_t)((load > 1000u) ? 1000u : load),
            .longest_10us = (uint16_t)((longest > UINT16_MAX) ? UINT16_MAX : longest),
            .stack_free = (uint16_t)uxTaskGetStackHighWaterMark(task) };
        run_stats_task_encode(&t, payload);
        cycles[number] = time.cycles;
        read_ms[number] = now;
        to_ring(ECU_TASK_LOG_ID, payload);
    }
    number = (uint8_t)((number + 1u) % TASKS);
}

static void register_changed(void *context, uint8_t number, const char *name, uint32_t was, uint32_t is)
{
    (void)context;
    changed[changed_count % REGISTERS] = (log_register_t){number, name, was, is};
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    changed_count++;
    if(ECU_PI_BROADCAST) ecu_broadcast_register(number, is);
}

bool log_feed_register(uint32_t *seen, log_register_t *out)
{
    const uint32_t count = changed_count;
    if(count == *seen) return false;
    if((count - *seen) > REGISTERS) *seen = count - REGISTERS;
    *out = changed[*seen % REGISTERS];
    (*seen)++;
    return true;
}

uint32_t log_feed_timelines_released(void) { return timelines_released; }

void log_feed_step(const app_data_t *app, uint32_t now)
{
    if(ecu_data_logger_timelines_saved() != timelines_released)
    {
        timeline_release();
        timelines_released++;
    }
    if(!ecu_data_logger_recording() && !ECU_PI_BROADCAST) return;
    run_stats(app, now);
    ecu_reg_check_poll(now, register_changed);
}

#if ECU_LOGGER_CONTAINED
/* Two copies: the logger reads the last one while the next is made. */
static log_feed_t published[2];
static volatile uint32_t published_count;
static volatile uint32_t fattime;

void log_feed_publish(const app_data_t *app)
{
    static uint32_t passes;
    if((passes++ % 50u) == 0u) fattime = read_fattime();
    capture(app, &published[(published_count + 1u) & 1u]);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    published_count++;
}

void log_feed_read(const app_data_t *app, log_feed_t *out)
{
    uint32_t count;
    (void)app;
    do
    {
        count = published_count;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        *out = published[count & 1u];
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    } while((published_count - count) > 1u);
}
uint32_t log_feed_fattime(void) { return fattime; }
#else
void log_feed_read(const app_data_t *app, log_feed_t *out) { capture(app, out); }
#endif
