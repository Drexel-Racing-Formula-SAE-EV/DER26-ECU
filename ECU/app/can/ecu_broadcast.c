/* ecu_broadcast.c - see ecu_broadcast.h. Author: Mahad Faisal* (2026) */
#include "app/can/ecu_broadcast.h"

#include <math.h>
#include <string.h>

#include "app/fault_flags.h"
#include "app/logging/ecu_data_logger.h"
#include "shared/diag/chip_supply.h"
#include "shared/can/ams_ecu_messages.h"
#include "user_diskio_spi.h"

#define NOT_KNOWN INT16_MIN
#define NEW(name) can_##name##_t m = {0}
#define DONE(name) can_##name##_pack(&m, d)

static uint16_t up_to_16(uint32_t value) { return (value > UINT16_MAX) ? UINT16_MAX : (uint16_t)value; }
static uint8_t up_to_8(uint32_t value) { return (value > UINT8_MAX) ? UINT8_MAX : (uint8_t)value; }
static uint16_t in_us(uint32_t cycles) { return up_to_16(stm32f767_cycles_to_us(cycles)); }

static int16_t scaled(float value, float scale)
{
    const float raw = value * scale;
    if(!isfinite(raw)) return NOT_KNOWN;
    return (raw > 32767.0f) ? INT16_MAX : (raw < -32767.0f) ? -INT16_MAX : (int16_t)lrintf(raw);
}
static uint16_t scaled_up(float value, float scale)
{
    const int16_t raw = scaled(value, scale);
    return (raw < 0) ? 0u : (uint16_t)raw;
}
static int8_t percent(float value)
{
    const int16_t raw = scaled(value, 1.0f);
    return (raw > INT8_MAX) ? INT8_MAX : (raw < INT8_MIN) ? INT8_MIN : (int8_t)raw;
}

/* ---- Messages that belong to a moment: a ring, any task writes, the CAN task reads. ---- */
#define RING 16u
static canbus_packet_t ring[RING];
static volatile uint8_t ring_head, ring_tail;
static volatile uint32_t ring_lost;

void ecu_broadcast_add(uint32_t id, const uint8_t payload[8])
{
    taskENTER_CRITICAL();
    if((uint8_t)(ring_head - ring_tail) < RING)
    {
        canbus_packet_t *const p = &ring[ring_head % RING];
        p->id = id;
        memcpy(p->data, payload, sizeof(p->data));
        ring_head++;
    }
    else
    {
        ring_lost++;
    }
    taskEXIT_CRITICAL();
}

void ecu_broadcast_event(uint8_t number, uint8_t edge, uint32_t duration_ms, int32_t value)
{
    const can_ecu_event_t m = { .number = number, .edge = edge, .duration = up_to_16(duration_ms), .value = value };
    uint8_t d[8];
    can_ecu_event_pack(&m, d);
    ecu_broadcast_add(CAN_ID_ECU_EVENT, d);
}

void ecu_broadcast_register(uint8_t number, uint32_t value)
{
    const can_ecu_register_t m = { .number = number, .value = value };
    uint8_t d[8];
    can_ecu_register_pack(&m, d);
    ecu_broadcast_add(CAN_ID_ECU_REGISTER, d);
}

/* ---- Messages with a rate. ---- */
static void pedals(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_pedals);
    m.apps1 = a->board.apps1.count;
    m.apps2 = a->board.apps2.count;
    m.brake1 = a->board.bse1.count;
    m.brake2 = a->board.bse2.count;
    DONE(ecu_pedals);
}

static torque_log_t torque_log(const app_data_t *a)
{
    taskENTER_CRITICAL();
    const torque_log_t t = a->torque_log;
    taskEXIT_CRITICAL();
    return t;
}

static void torque_steps(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    const torque_log_t t = torque_log(a);
    NEW(ecu_torque_steps);
    m.after_pedal = t.pedal_0p1nm;
    m.after_inverter = t.inverter_0p1nm;
    m.after_ceiling = t.ceiling_0p1nm;
    m.after_ramp = t.ramp_0p1nm;
    DONE(ecu_torque_steps);
}

static void torque_sent(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    static uint16_t seen[TORQUE_BY_COUNT];
    (void)now;
    const torque_log_t t = torque_log(a);
    NEW(ecu_torque_sent);
    m.after_battery = t.battery_0p1nm;
    m.sent = t.sent_0p1nm;
    m.set_by = t.changed_before_send ? (uint8_t)TORQUE_BY_CHANGED_BEFORE_SEND : t.by;
    m.clamp_reason = a->torque_clamp_reason;
    for(uint32_t i = 0u; i < TORQUE_BY_COUNT; i++)
    {
        if(t.lowered[i] != seen[i]) m.lowered_by |= (uint16_t)(1u << i);
        seen[i] = t.lowered[i];
    }
    DONE(ecu_torque_sent);
}

static void state(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_state);
    m.throttle = (uint8_t)a->throttle;
    m.brake = (uint8_t)a->brake;
    m.ready_state = (uint8_t)a->rtd_mode;
    m.battery_state = a->battery_authority_state;
    m.firmware_ok = a->fw_state;
    m.inverter_enable = a->cascadia_en;
    m.inverter_power = a->cascadia_on;
    m.brake_light = a->brakelight;
    m.ready_brake_applied = a->rtd_brake_applied;
    m.lift_pedal = a->lift_pedal;
    m.pedal_unproven = a->pedal_unproven;
    m.pedal_warning = a->apps_warning;
    m.brake_warning = a->bse_warning;
    m.hv_bms_warning = a->hv_bms_warning;
    m.ready_button = a->rtd_button;
    m.tsal = a->tsal;
    m.inverter_ok_pin = a->cascadia_ok;
    m.imd_pin_bad = a->imd_fail;
    m.bms_pin_bad = a->bms_fail;
    m.bspd_pin_ok = a->bspd_ok_raw;
    m.rearm_required = a->rtd_rearm_required;
    m.torque_valid = a->torque_clamp_output_valid;
    m.residual_fault = a->current_model_residual_fault;
    m.discharge_limit_valid = a->board.ams.power_authority_valid;
    m.discharge_limit_old = a->board.ams.power_authority_stale;
    m.inverter_latched = a->cm200_runtime_fault_latched;
    m.inverter_start_late = a->cm200_startup_timeout;
    m.torque_overrun = a->torque_clamp_overrun_fault;
    m.apps1_percent = percent(100.0f - a->board.apps1.percent);
    m.apps2_percent = percent(100.0f - a->board.apps2.percent);
    DONE(ecu_state);
}

static uint32_t faults_seen;        /* since the last message, collected at every torque command */
_Static_assert(ECU_FAULT_COUNT == 25, "can/messages.toml ecu_faults has one bit for each fault");

static void faults(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_faults);
    m.side_tasks_stopped = a->side_tasks_stopped;
    m.brake1_percent = percent(a->board.bse1.percent);
    m.brake2_percent = percent(a->board.bse2.percent);
    m.rolling_counter = a->cm200_rolling_counter;
    DONE(ecu_faults);
    for(uint32_t i = 0u; i < 4u; i++) d[i] = (uint8_t)(faults_seen >> (8u * i));  /* same order */
    faults_seen = 0u;
}

static void limiter(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    const ecu_char_limiter_t *const l = &a->char_limiter;
    NEW(ecu_limiter);
    m.torque_limit = scaled(l->torque_limit_nm, 10.0f);
    m.current_target = scaled_up(l->ceiling_current_a, 10.0f);
    m.gain = scaled_up(l->gain, 1000.0f);
    m.over_limit = up_to_8(l->over_limit_ms / 2u);
    m.fault_reason = (uint8_t)l->fault_reason;
    m.fault = l->fault_latched;
    m.data_lost = l->data_lost;
    m.fast_current = l->using_fast;
    DONE(ecu_limiter);
}

static void acceleration(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_acceleration);
    m.x = scaled(a->board.mpu6050.x_acc, 1000.0f);
    m.y = scaled(a->board.mpu6050.y_acc, 1000.0f);
    m.z = scaled(a->board.mpu6050.z_acc, 1000.0f);
    m.temperature = scaled(a->board.mpu6050.temp, 10.0f);
    DONE(ecu_acceleration);
}

static void rotation(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_rotation);
    m.x = scaled(a->board.mpu6050.x_gyro, 10.0f);
    m.y = scaled(a->board.mpu6050.y_gyro, 10.0f);
    m.z = scaled(a->board.mpu6050.z_gyro, 10.0f);
    m.bus_freed = up_to_16(a->acc_bus_freed);
    DONE(ecu_rotation);
}

static void coolant(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_coolant);
    m.pressure = scaled(a->coolant_pressure, 100.0f);
    m.flow = scaled(a->coolant_flow, 100.0f);
    m.temp_in = scaled(a->coolant_temp_in, 10.0f);
    m.temp_out = scaled(a->coolant_temp_out, 10.0f);
    DONE(ecu_coolant);
}

static void pump(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_pump);
    m.command = scaled_up(a->coolant_pump_command_percent, 10.0f);
    m.s_duty = up_to_8(scaled_up(a->coolant_pump_s_duty_percent, 1.0f));
    m.gate_duty = up_to_8(scaled_up(a->coolant_pump_gate_duty_percent, 1.0f));
    m.fault_flags = a->coolant_fault_flags;
    m.pump_flags = a->coolant_pump_flags;
    m.mode = a->coolant_pump_mode;
    m.sensors_valid = a->coolant_telemetry_valid;
    DONE(ecu_pump);
}

static void timing(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_timing);
    m.torque_last = in_us(a->torque_clamp_last_cycles);
    m.torque_longest = in_us(a->torque_clamp_max_cycles);
    m.last_check_last = in_us(a->torque_commit_last_cycles);
    m.last_check_longest = in_us(a->torque_commit_max_cycles);
    DONE(ecu_timing);
}

/* A message that came in after `now` was read is new, not 49 days old. */
static uint16_t age(uint32_t now, uint32_t then)
{
    if(then == 0u) return UINT16_MAX;
    const int32_t ms = (int32_t)(now - then);
    return (ms < 0) ? 0u : up_to_16((uint32_t)ms);
}

static void ages(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    NEW(ecu_ages);
    m.ams_limit = age(now, a->board.ams.power_consumer.active_immediate.received_ms);
    m.ams_status = age(now, a->board.ams.last_status_rx_tick);
    m.inverter_state = age(now, a->board.cm200.frame[CM200_FRAME_INTERNAL_STATES].last_rx_tick);
    m.inverter_torque = age(now, a->board.cm200.frame[CM200_FRAME_TORQUE_TIMER].last_rx_tick);
    DONE(ecu_ages);
}

static void inverter_check(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    const cm200_t *const c = &a->board.cm200;
    NEW(ecu_inverter_check);
    m.echo_mismatches = up_to_16(c->torque_echo_mismatch_total);
    m.restarts = up_to_16(c->restart_count);
    m.voltage_difference = a->ams_cm200_voltage_delta_0p1v;
    m.voltage_compared = a->ams_cm200_voltage_crosscheck_valid;
    m.voltage_mismatch = a->ams_cm200_voltage_mismatch;
    m.echo_warning = c->torque_echo_warning;
    m.counter_warning = c->counter_warning;
    m.timer_warning = c->timer_warning;
    m.echo_fault = c->torque_echo_fault;
    m.counter_fault = c->counter_fault;
    m.timer_reset_fault = c->timer_reset_fault;
    m.frames_bad = (uint8_t)c->bad_rx_count;
    DONE(ecu_inverter_check);
}

static void current_model(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_current_model);
    m.lowest = scaled(a->current_prediction.predicted_pack_current_a.min_a, 10.0f);
    m.highest = scaled(a->current_prediction.predicted_pack_current_a.max_a, 10.0f);
    m.violations = up_to_16(a->current_residual_violation_count);
    m.steady_steps = up_to_8(a->torque_clamp_steady_calls);
    m.change_steps = up_to_8(a->torque_clamp_transition_calls);
    DONE(ecu_current_model);
}

static void can_received(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_can_received);
    m.used = a->board.canbus.rx_accepted_count;
    m.ignored = a->board.canbus.rx_ignored_count;
    DONE(ecu_can_received);
}

static void can_receive_errors(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_can_receive_errors);
    m.malformed = (uint16_t)a->board.canbus.rx_malformed_count;
    m.remote = (uint16_t)a->board.canbus.rx_remote_count;
    m.overruns = (uint16_t)a->can_rx_overrun_count;
    m.overruns_detail = (uint16_t)a->can_rx1_overrun_count;
    DONE(ecu_can_receive_errors);
}

static void can_torque(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_can_torque);
    m.sent = (uint16_t)a->board.cm200.command_tx_count;
    m.lost = (uint16_t)a->board.canbus.torque_lost;
    m.resent = (uint16_t)a->board.canbus.tx_resend_count;
    m.rejected = (uint16_t)a->board.canbus.commit_rejections;
    DONE(ecu_can_torque);
}

static void can_wait(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_can_wait);
    m.wait_longest = in_us(a->board.canbus.tx_wait_max_cycles);
    m.wait_timeouts = (uint16_t)a->board.canbus.tx_wait_timeout_count;
    m.complete_timeouts = (uint16_t)a->board.canbus.tx_complete_timeout_count;
    m.last_rejection_reason = (uint8_t)a->board.canbus.last_rejection_reason;
    m.late_calculations = (uint8_t)a->torque_clamp_soft_overrun_count;
    DONE(ecu_can_wait);
}

static void can_other(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_can_other);
    m.sent = a->board.canbus.after.quiet_sent;
    m.lost = (uint16_t)a->board.canbus.after.quiet_lost;
    m.dropped = (uint16_t)(a->board.canbus.after.dropped + ring_lost);
    DONE(ecu_can_other);
}

static void can_health(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_can_health);
    m.soft_errors = (uint16_t)a->can_soft_error_count;
    m.recoveries = (uint16_t)a->can_recovery_count;
    m.restarts = (uint16_t)a->can_restart_count;
    m.receive_recoveries = (uint16_t)a->can_rx_recovery_count;
    DONE(ecu_can_health);
}

static void can_feedback(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_can_feedback);
    m.sent = (uint16_t)a->board.canbus.feedback_completed;
    m.lost = (uint16_t)a->board.canbus.feedback_failed;
    m.deferred = (uint16_t)a->board.canbus.feedback_tx_deferred_count;
    m.failed = (uint16_t)a->board.canbus.feedback_tx_error_count;
    DONE(ecu_can_feedback);
}

static void can_error(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_can_error);
    m.last_error = a->can_error_code;
    m.receive_interrupt_longest = in_us(a->can_rx_isr_max_cycles);
    m.receive_interrupt_full = (uint16_t)a->can_rx_isr_budget_exhaust_count;
    DONE(ecu_can_error);
}

static void pedal_range(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_pedal_range);
    m.apps1_low = a->apps1_count_min;
    m.apps1_high = a->apps1_count_max;
    m.apps2_low = a->apps2_count_min;
    m.apps2_high = a->apps2_count_max;
    DONE(ecu_pedal_range);
}

static void brake_range(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_brake_range);
    m.brake1_low = a->bse1_count_min;
    m.brake1_high = a->bse1_count_max;
    m.brake2_low = a->bse2_count_min;
    m.brake2_high = a->bse2_count_max;
    DONE(ecu_brake_range);
}

static void supply(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    const chip_supply_t s = chip_supply_get();
    NEW(ecu_supply);
    m.supply = s.supply_mv;
    m.chip_temp = s.temp_deci_c;
    m.supply_dips = up_to_16(s.dips);
    m.reset_cause = (uint8_t)(a->reset_cause >> 24u);
    m.valid = s.valid;
    DONE(ecu_supply);
}

static void limiter_counts(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)now;
    NEW(ecu_limiter_counts);
    m.backoffs = (uint16_t)a->char_limiter.backoff_count;
    m.trips = (uint16_t)a->char_limiter.trip_count;
    m.data_lost = (uint16_t)a->char_limiter.lost_count;
    m.too_late = (uint16_t)a->torque_clamp_deadline_overrun_count;
    DONE(ecu_limiter_counts);
}

static ecu_data_logger_diag_t logger_diag(void)
{
    ecu_data_logger_diag_t l = {0};
    ecu_data_logger_get_diag(&l);
    return l;
}

static void logger(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)a;
    const ecu_data_logger_diag_t l = logger_diag();
    NEW(ecu_logger);
    m.rows = l.decoded_rows;
    m.session = l.session_index;
    m.rate = up_to_8(l.rate_hz);
    m.active = l.active;
    m.raw_on = l.raw_enabled;
    m.files_open = l.files_open;
    m.card_ok = ecu_data_logger_card_ok(now);
    DONE(ecu_logger);
}

static void logger_raw(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)a; (void)now;
    const ecu_data_logger_diag_t l = logger_diag();
    NEW(ecu_logger_raw);
    m.records = l.raw_records;
    m.dropped = up_to_16(l.raw_dropped);
    m.most_waiting = up_to_16(l.raw_high_water);
    DONE(ecu_logger_raw);
}

static void logger_card(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)a; (void)now;
    const ecu_data_logger_diag_t l = logger_diag();
    user_spi_sd_diag_t card;
    USER_SPI_get_diag(&card);
    NEW(ecu_logger_card);
    m.write_errors = up_to_16(l.write_errors);
    m.card_retries = up_to_16(card.retries);
    m.event_rows = up_to_16(l.event_rows);
    m.last_error = up_to_8(l.last_error);
    m.auto_stops = up_to_8(l.auto_stop_count);
    DONE(ecu_logger_card);
}

static void firmware(const app_data_t *a, uint32_t now, uint8_t d[8])
{
    (void)a;
    NEW(ecu_firmware);
    m.commit = ECU_FIRMWARE_COMMIT;
    m.uptime = now;
    DONE(ecu_firmware);
}

/* Most important first. 0 ms: after every torque command. The rates are those of
 * can/messages.toml; host_tests/rig/broadcast_test.py checks that. */
typedef struct
{
    uint16_t id, every_ms;
    void (*fill)(const app_data_t *app, uint32_t now_ms, uint8_t d[8]);
} message_t;

static const message_t message[] = {
    { CAN_ID_ECU_TORQUE_SENT, 0u, torque_sent },
    { CAN_ID_ECU_TORQUE_STEPS, 0u, torque_steps },
    { CAN_ID_ECU_PEDALS, 0u, pedals },
    { CAN_ID_ECU_FAULTS, 20u, faults },
    { CAN_ID_ECU_STATE, 20u, state },
    { CAN_ID_ECU_LIMITER, 20u, limiter },
    { CAN_ID_ECU_AGES, 100u, ages },
    { CAN_ID_ECU_INVERTER_CHECK, 100u, inverter_check },
    { CAN_ID_ECU_TIMING, 100u, timing },
    { CAN_ID_ECU_CURRENT_MODEL, 100u, current_model },
    { CAN_ID_ECU_ACCELERATION, 200u, acceleration },
    { CAN_ID_ECU_ROTATION, 200u, rotation },
    { CAN_ID_ECU_COOLANT, 200u, coolant },
    { CAN_ID_ECU_PUMP, 200u, pump },
    { CAN_ID_ECU_CAN_TORQUE, 1000u, can_torque },
    { CAN_ID_ECU_CAN_WAIT, 1000u, can_wait },
    { CAN_ID_ECU_CAN_HEALTH, 1000u, can_health },
    { CAN_ID_ECU_CAN_ERROR, 1000u, can_error },
    { CAN_ID_ECU_CAN_RECEIVED, 1000u, can_received },
    { CAN_ID_ECU_CAN_RECEIVE_ERRORS, 1000u, can_receive_errors },
    { CAN_ID_ECU_CAN_OTHER, 1000u, can_other },
    { CAN_ID_ECU_CAN_FEEDBACK, 1000u, can_feedback },
    { CAN_ID_ECU_LIMITER_COUNTS, 1000u, limiter_counts },
    { CAN_ID_ECU_SUPPLY, 1000u, supply },
    { CAN_ID_ECU_LOGGER, 1000u, logger },
    { CAN_ID_ECU_LOGGER_RAW, 1000u, logger_raw },
    { CAN_ID_ECU_LOGGER_CARD, 1000u, logger_card },
    { CAN_ID_ECU_PEDAL_RANGE, 1000u, pedal_range },
    { CAN_ID_ECU_BRAKE_RANGE, 1000u, brake_range },
    { CAN_ID_ECU_FIRMWARE, 1000u, firmware },
};
#define MESSAGES (sizeof(message) / sizeof(message[0]))

static bool room(const canbus_t *canbus)
{
    return canbus->after.open && (canbus->after.taken < canbus->after.limit);
}

void ecu_broadcast_send(const app_data_t *app, canbus_t *canbus, uint32_t now, bool on_time)
{
    static uint32_t next_ms[MESSAGES];
    canbus_packet_t p;

    faults_seen |= ecu_fault_flags(app, (1u << ECU_FAULT_COUNT) - 1u);
    if(!on_time) return;
    for(uint32_t i = 0u; (i < MESSAGES) && room(canbus); i++)
    {
        const message_t *const msg = &message[i];
        if((int32_t)(now - next_ms[i]) < 0) continue;
        /* Room is kept for the ring: it is after what every torque command sends. */
        if((msg->every_ms != 0u) && (ring_head != ring_tail))
        {
            p = ring[ring_tail % RING];
            if(canbus_send_after_torque(canbus, &p, true) != HAL_OK) return;
            ring_tail++;
            i--;
            continue;
        }
        p.id = msg->id;
        msg->fill(app, now, p.data);
        if(canbus_send_after_torque(canbus, &p, true) != HAL_OK) return;
        /* On a fixed grid, but nothing to catch up after a break. */
        next_ms[i] += msg->every_ms;
        if((int32_t)(now - next_ms[i]) >= (int32_t)msg->every_ms) next_ms[i] = now;
    }
}
