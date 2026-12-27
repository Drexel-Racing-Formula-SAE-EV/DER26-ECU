/* values_table.c - see values_table.h. Author: Mahad Faisal* (2026) */
#include "app/values_table.h"

#include <string.h>

#include "app/fault_flags.h"
#include "app/logging/ecu_crash.h"
#include "app/logging/ecu_event_log.h"
#include "shared/can/ams_ecu_messages.h"
#include "shared/diag/chip_supply.h"

/* ---- Bench only, DER_BENCH_HOLDS. What they may not hide is in cool_task.c. ---- */
static const der_hold_t holds[ECU_HOLDS] = {
    [ECU_HOLD_COOLANT_IN] = { "coolant_in", "C", 0.0f, 120.0f },
    [ECU_HOLD_COOLANT_OUT] = { "coolant_out", "C", 0.0f, 120.0f },
    [ECU_HOLD_PUMP] = { "pump", "%", 0.0f, 100.0f },
};
static der_held_t held[ECU_HOLDS];

/* Not ready to drive, the inverter off and the motor stopped. */
static bool may_hold(void)
{
    return (app.rtd_mode < RTD_BUZZING) && !app.board.cm200.inverter_enabled &&
           (app.board.cm200.motor_speed_rpm < 10) && (app.board.cm200.motor_speed_rpm > -10);
}

static uint32_t held_bits(void)
{
    uint32_t bits = 0u;
    for(uint32_t i = 0u; i < ECU_HOLDS; i++) bits |= held[i].on ? (1u << i) : 0u;
    return bits;
}

/* ---- Values that are not one variable. ---- */
enum { COMMIT, UPTIME, THROTTLE, BRAKE, READY, FAULTS, LIMIT_AGE, SUPPLY, CHIP_TEMP, CAN_TX_ERRORS, CAN_RX_ERRORS,
       ANSWERED, DROPPED, STARTS, HELD, MESSAGE_LIST };

static uint32_t limit_age(void)
{
    const uint32_t then = app.board.ams.power_consumer.active_immediate.received_ms;
    const int32_t ms = (int32_t)(HAL_GetTick() - then);
    return (then == 0u) ? UINT32_MAX : (ms < 0) ? 0u : (uint32_t)ms;    /* it can come in between */
}

static uint32_t special(uint8_t which)
{
    switch(which)
    {
        case COMMIT: return ECU_FIRMWARE_COMMIT;
        case UPTIME: return HAL_GetTick();
        case THROTTLE: return (uint32_t)app.throttle;
        case BRAKE: return (uint32_t)app.brake;
        case READY: return (uint32_t)app.rtd_mode;
        case FAULTS: return ecu_fault_flags(&app, UINT32_MAX);
        case LIMIT_AGE: return limit_age();
        case SUPPLY: return chip_supply_get().supply_mv;
        case CHIP_TEMP: return (uint32_t)(int32_t)chip_supply_get().temp_deci_c;
        case CAN_TX_ERRORS: return (app.board.canbus.hcan->Instance->ESR & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;
        case CAN_RX_ERRORS: return (app.board.canbus.hcan->Instance->ESR & CAN_ESR_REC) >> CAN_ESR_REC_Pos;
        case ANSWERED: return ecu_values.answered;
        case DROPPED: return ecu_values.dropped;
        case STARTS: return ecu_crash_run();
        case HELD: return held_bits();
        case MESSAGE_LIST: return CAN_MESSAGES_HASH;
        default: return 0u;
    }
}

/* The least that was ever free. Up to 0.1 ms for the largest stack, right after a torque command. */
static uint32_t stack(uint8_t which)
{
    const TaskHandle_t tasks[] = { app.error_task, app.rtd_task, app.canbus_task, app.apps_task, app.bppc_task, app.bse_task,
                                   app.cool_task, app.cli_task, app.acc_task, app.dashboard_task, app.logger_task,
                                   app.can_rx_task };
    const TaskHandle_t task = tasks[which];
    return (task == NULL) ? 0u : (uint32_t)uxTaskGetStackHighWaterMark(task) * sizeof(StackType_t);
}

#define NM(n, v)     DER_VALUE(n, "Nm", 0.1f, v)
#define TIME(n, v)   DER_VALUE(n, "us", 1.0f / 216.0f, v)     /* counted in processor cycles at 216 MHz */
#define STACK(n, i)  DER_CALL("stack_" n, "B", 1.0f, DER_U16, stack, i)
#define COUNT(n, v)  DER_VALUE(n, "", 1.0f, v)

static const der_value_t table[] = {
    DER_CALL("commit", "hex", 1.0f, DER_U32, special, COMMIT),
    DER_CALL("uptime", "s", 0.001f, DER_U32, special, UPTIME),
    DER_CALL("starts", "", 1.0f, DER_U32, special, STARTS),          /* since the last power-off */
    DER_CALL("held", "", 1.0f, DER_U8, special, HELD),               /* bit n: held value n, bench only */
    DER_CALL("message_list", "hex", 1.0f, DER_U32, special, MESSAGE_LIST),

    COUNT("apps1", app.board.apps1.count), COUNT("apps2", app.board.apps2.count),
    COUNT("brake1", app.board.bse1.count), COUNT("brake2", app.board.bse2.count),
    DER_CALL("throttle", "%", 1.0f, DER_I32, special, THROTTLE),
    DER_CALL("brake", "%", 1.0f, DER_I32, special, BRAKE),
    COUNT("lift_pedal", app.lift_pedal), COUNT("pedal_warning", app.apps_warning), COUNT("brake_warning", app.bse_warning),

    DER_CALL("ready", "", 1.0f, DER_U8, special, READY),             /* rtd_state_t */
    DER_CALL("faults", "hex", 1.0f, DER_U32, special, FAULTS),       /* bit n: row n of ecu_fault_table.h */
    COUNT("firmware_ok", app.fw_state), COUNT("bms_pin_bad", app.bms_fail), COUNT("imd_pin_bad", app.imd_fail),
    COUNT("bspd_pin_ok", app.bspd_ok_raw), COUNT("rearm_required", app.rtd_rearm_required),
    COUNT("side_stopped", app.side_tasks_stopped),

    NM("torque_pedal", app.torque_log.pedal_0p1nm), NM("torque_inverter", app.torque_log.inverter_0p1nm),
    NM("torque_ceiling", app.torque_log.ceiling_0p1nm), NM("torque_ramp", app.torque_log.ramp_0p1nm),
    NM("torque_battery", app.torque_log.battery_0p1nm), NM("torque_sent", app.torque_log.sent_0p1nm),
    COUNT("torque_by", app.torque_log.by),                           /* torque_by_t */
    COUNT("torque_changed", app.torque_log.changed_before_send), COUNT("clamp_reason", app.torque_clamp_reason),
    DER_VALUE("target_current", "A", 1.0f, app.char_limiter.ceiling_current_a),

    COUNT("inv_state", app.board.cm200.inverter_state), COUNT("inv_vsm", app.board.cm200.vsm_state),
    COUNT("inv_enabled", app.board.cm200.inverter_enabled), COUNT("inv_lockout", app.board.cm200.inverter_enable_lockout),
    DER_VALUE("inv_post_faults", "hex", 1.0f, app.board.cm200.post_faults),
    DER_VALUE("inv_run_faults", "hex", 1.0f, app.board.cm200.run_faults),
    DER_VALUE("inv_speed", "rpm", 1.0f, app.board.cm200.motor_speed_rpm),
    DER_VALUE("inv_voltage", "V", 0.1f, app.board.cm200.dc_bus_voltage_0p1v),
    DER_VALUE("inv_current", "A", 0.1f, app.board.cm200.dc_bus_current_0p1a),
    NM("inv_torque", app.board.cm200.torque_feedback_0p1nm), NM("inv_torque_echo", app.board.cm200.commanded_torque_0p1nm),
    NM("inv_torque_max", app.board.cm200.motor_torque_available_0p1nm),
    DER_VALUE("inv_temp", "C", 0.1f, app.board.cm200.inverter_hotspot_temp_0p1c),
    DER_VALUE("motor_temp", "C", 0.1f, app.board.cm200.motor_temp_0p1c),
    COUNT("inv_restarts", app.board.cm200.restart_count),

    DER_VALUE("limit_discharge", "A", 1.0f, app.board.ams.power_consumer.active_immediate.discharge.current_limit_a),
    DER_CALL("limit_age", "ms", 1.0f, DER_U32, special, LIMIT_AGE),
    COUNT("limit_valid", app.board.ams.power_authority_valid),
    DER_VALUE("ams_current", "A", 0.1f, app.board.ams.pack_current_0p1a),
    DER_VALUE("ams_fast_current", "A", 0.1f, app.board.ams.fast_current_0p1a),
    DER_VALUE("ams_voltage", "V", 0.1f, app.board.ams.pack_voltage_0p1v),
    DER_VALUE("ams_cell_min", "V", 0.001f, app.board.ams.min_cell_mv),
    DER_VALUE("ams_temp_max", "C", 0.1f, app.board.ams.max_temp_0p1c),

    COUNT("torque_messages", app.board.cm200.command_tx_count), COUNT("torque_lost", app.board.canbus.torque_lost),
    COUNT("torque_resent", app.board.canbus.tx_resend_count), COUNT("torque_rejected", app.board.canbus.commit_rejections),
    COUNT("can_soft_errors", app.can_soft_error_count),
    DER_VALUE("can_last_error", "hex", 1.0f, app.can_error_code),
    COUNT("can_restarts", app.can_restart_count), COUNT("can_recoveries", app.can_recovery_count),
    COUNT("can_overruns", app.can_rx_overrun_count), COUNT("can_overruns_2", app.can_rx1_overrun_count),
    COUNT("can_malformed", app.board.canbus.rx_malformed_count),
    DER_CALL("can_send_errors", "", 1.0f, DER_U8, special, CAN_TX_ERRORS),
    DER_CALL("can_recv_errors", "", 1.0f, DER_U8, special, CAN_RX_ERRORS),
    COUNT("other_lost", app.board.canbus.after.quiet_lost),
    DER_CALL("live_answered", "", 1.0f, DER_U32, special, ANSWERED),
    DER_CALL("live_dropped", "", 1.0f, DER_U32, special, DROPPED),

    TIME("time_torque", app.torque_clamp_last_cycles), TIME("time_torque_max", app.torque_clamp_max_cycles),
    TIME("time_check_max", app.torque_commit_max_cycles), TIME("time_can_irq_max", app.can_rx_isr_max_cycles),
    TIME("time_send_max", app.board.canbus.tx_wait_max_cycles), COUNT("torque_too_late", app.torque_clamp_deadline_overrun_count),

    STACK("error", 0), STACK("rtd", 1), STACK("can", 2), STACK("pedal", 3), STACK("bppc", 4), STACK("brake", 5),
    STACK("cooling", 6), STACK("cli", 7), STACK("accel", 8), STACK("dash", 9), STACK("logger", 10), STACK("can_rx", 11),

    DER_VALUE("coolant_flow", "", 1.0f, app.coolant_flow), DER_VALUE("coolant_in", "C", 1.0f, app.coolant_temp_in),
    DER_VALUE("coolant_out", "C", 1.0f, app.coolant_temp_out),
    DER_CALL("board_supply", "V", 0.001f, DER_U16, special, SUPPLY),
    DER_CALL("board_temp", "C", 0.1f, DER_I16, special, CHIP_TEMP),
};

/* ---- Lists ---- */
static const char *build_text(uint32_t number)
{
    return (number != 0u) ? NULL : DER_BENCH_HOLDS ? ECU_BUILD_PROFILE_NAME "-holds" : ECU_BUILD_PROFILE_NAME;
}

static const char *event_name(uint32_t id) { return ecu_event_name((uint8_t)id); }

static uint32_t row_word(const ecu_event_row_t *r, uint8_t word)
{
    const der_event_t e = { .ms = r->ms, .duration_ms = r->duration_ms, .value = r->value, .id = r->id,
                            .edge = (uint8_t)(r->edge | (r->shut_down ? 0x10u : 0u)) };
    return der_event_word(&e, word);
}

static bool event_word(uint32_t number, uint8_t word, uint32_t *out)
{
    ecu_event_row_t r;
    if(!ecu_event_log_read(number, &r)) return false;
    *out = row_word(&r, word);
    return true;
}

static void before_range(uint32_t *first, uint32_t *next)
{
    ecu_event_row_t r;
    *first = 0u;
    *next = ecu_event_log_before(0u, &r);
}

static bool before_word(uint32_t number, uint8_t word, uint32_t *out)
{
    ecu_event_row_t r;
    if((number >= ECU_EVENTS_KEPT) || (number >= ecu_event_log_before((uint8_t)number, &r))) return false;
    *out = row_word(&r, word);
    return true;
}

static void crash_range(uint32_t *first, uint32_t *next)
{
    crash_record_t r;
    bool is_new;
    const bool known = ecu_crash_last(&r, &is_new);
    *first = known ? r.sequence : 0u;
    *next = known ? (r.sequence + 1u) : 0u;
}

#define CRASH_WORDS (sizeof(crash_record_t) / 4u)
static bool crash_word(uint32_t number, uint8_t word, uint32_t *out)
{
    crash_record_t r;
    crash_calls_t calls;
    bool is_new;
    if(!ecu_crash_last(&r, &is_new) || (number != r.sequence)) return false;
    *out = 0u;      /* no calls known */
    if(word < CRASH_WORDS) memcpy(out, (const uint8_t *)&r + (4u * word), 4u);
    else if(ecu_crash_last_calls(&calls)) memcpy(out, (const uint8_t *)&calls + (4u * (word - CRASH_WORDS)), 4u);
    return true;
}

static bool hold_word(uint32_t number, uint8_t word, uint32_t *out)
{
    return DER_BENCH_HOLDS && der_hold_word(holds, ECU_HOLDS, number, word, out);
}
static void hold_range(uint32_t *first, uint32_t *next)
{
    *first = 0u;
    *next = DER_BENCH_HOLDS ? ECU_HOLDS : 0u;
}

/* The number of event names is not a constant here, so that list has its own range. */
static void name_range(uint32_t *first, uint32_t *next)
{
    *first = 0u;
    *next = ecu_event_count();
}
static bool name_word(uint32_t number, uint8_t word, uint32_t *out)
{
    return (number < ecu_event_count()) && der_text_word(event_name(number), word, out);
}

static const der_list_t lists[DER_LISTS] = {
    [DER_LIST_BUILD] = DER_TEXT_LIST(8u, 1u, build_text),
    [DER_LIST_EVENTS] = { .words = DER_EVENT_WORDS, .range = ecu_event_log_range, .read = event_word },
    [DER_LIST_EVENT_NAMES] = { .words = 6u, .range = name_range, .read = name_word },
    [DER_LIST_CRASH] = { .words = 2u * CRASH_WORDS, .range = crash_range, .read = crash_word },
    [DER_LIST_EVENTS_BEFORE] = { .words = DER_EVENT_WORDS, .range = before_range, .read = before_word },
    [DER_LIST_HOLDS] = { .words = DER_HOLD_WORDS, .range = hold_range, .read = hold_word },
};

der_values_t ecu_values = {
    .table = table, .count = sizeof(table) / sizeof(table[0]), .lists = lists,
    .holds = holds, .held = held, .hold_count = ECU_HOLDS, .may_hold = may_hold,
};

void ecu_values_answer(canbus_t *canbus, uint32_t now, bool on_time)
{
    static uint16_t counted;
    canbus_request_t *const request = &canbus->request;
    const uint16_t dropped = request->dropped;
    ecu_values.dropped += (uint16_t)(dropped - counted);
    counted = dropped;
    /* Something more important has this gap: the request waits for the next one. */
    if(!request->full || !on_time || (canbus->after.taken >= canbus->after.limit)) return;

    canbus_packet_t reply = { .id = DER_ID_FROM_ECU };
    if(der_values_answer(&ecu_values, now, request->data, request->length, reply.data))
    {
        (void)canbus_send_after_torque(canbus, &reply, true);
    }
    request->full = false;
}
