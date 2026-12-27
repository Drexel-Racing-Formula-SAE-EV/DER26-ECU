/* values_table.c - see values_table.h. Author: Mahad Faisal* (2026) */
#include "app/values_table.h"

#include "app/fault_flags.h"
#include "drivers/chip_supply.h"

/* ---- Values that are not one variable. ---- */
enum { COMMIT, UPTIME, THROTTLE, BRAKE, READY, FAULTS, LIMIT_AGE, SUPPLY, CHIP_TEMP, CAN_TX_ERRORS, CAN_RX_ERRORS,
       ANSWERED, DROPPED };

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

der_values_t ecu_values = { .table = table, .count = sizeof(table) / sizeof(table[0]) };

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
