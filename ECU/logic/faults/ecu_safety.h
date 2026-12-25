/*
 * ecu_safety.h
 *
 * Small pure-logic helpers for ECU safety state machines. These functions are
 * intentionally independent of HAL/FreeRTOS so they can be exercised by host
 * SIL tests before touching the STM32 board.
 */

#ifndef __ECU_SAFETY_H_
#define __ECU_SAFETY_H_

#include <stdbool.h>
#include <stdint.h>

#define ECU_CM200_DATALEN 8u
#define ECU_CM200_DISABLE_UNLOCK_CYCLES 5u
#define ECU_CM200_STARTUP_GRACE_MS 10000u
/* Lost or bad CM200 feedback cuts torque at once (cm200_allows_torque). It
 * becomes a latched fault, which opens the AIRs and powers the inverter down,
 * only after this long. A fault the inverter itself reports still latches. */
#if (defined(ECU_WHEELS_UP_60S) && ECU_WHEELS_UP_60S) || (defined(ECU_TEST_RELAXED) && ECU_TEST_RELAXED)
#define ECU_CM200_FEEDBACK_HOLD_MS 5000u
#else
#define ECU_CM200_FEEDBACK_HOLD_MS 2000u
#endif
#define ECU_CM200_FAULT_CLEAR_MS 500u
#define ECU_CM200_FAULT_RETRIES 3u
#define ECU_CM200_FAULT_FORGET_MS 60000u    /* without a fault: count from 0 again */
#define ECU_CM200_FAULT_POWER_OFF_MS 2000u  /* then switch the inverter off and on */
#define ECU_RTD_BUZZ_TIME_MS 2000u
#define ECU_RTD_BUZZ_FAULT_MS 200u          /* a shorter fault does not stop the start */
#define ECU_RTD_TRIP_PULSE_MS 100u

typedef enum {
    RTD_AWAIT_TSAL,
    RTD_AWAIT_BUTTON_FALSE,
    RTD_AWAIT_CONDITIONS,
    RTD_BUZZING,
    RTD_ENABLED
} rtd_state_t;

typedef struct
{
    bool hard_fault;
    bool apps_fault;
    bool bse_fault;
    bool bppc_fault;
    bool ams_fault;
    bool canbus_fault;
    bool canbus_rx_fault;
    bool canbus_tx_fault;
    bool imd_fail;
    bool bms_fail;
    bool bspd_fail;
    bool cm200_fault;
} ecu_fault_inputs_t;

typedef struct
{
    bool tsal;
    bool rtd_button;
    bool cascadia_ok;
    bool brake_applied;
    ecu_fault_inputs_t faults;
} ecu_rtd_inputs_t;

typedef struct
{
    rtd_state_t state;
    uint32_t buzz_start_tick;
    bool buzzer_on;
    bool trip_pulse_requested;
} ecu_rtd_step_t;

typedef struct
{
    bool cascadia_ok;
    bool hard_fault;
    bool apps_fault;
    bool bppc_fault;
    bool bse_fault;
    bool ams_fault;
    bool canbus_fault;
    bool canbus_rx_fault;
    bool canbus_tx_fault;
    bool imd_fail;
    bool bms_fail;
    bool bspd_fail;
    bool cm200_fault;
    rtd_state_t rtd_mode;
} ecu_torque_inputs_t;

typedef struct
{
    bool initialized;
    bool faulted;
    uint8_t healthy_samples;
    uint8_t bad_samples;
} ecu_discrete_filter_t;

typedef struct
{
    bool controller_power_seen;
    bool ever_ready;
    bool startup_timeout_latched;
    bool runtime_fault_latched;
    bool feedback_lost;
    uint32_t feedback_lost_tick;
    uint32_t controller_power_tick;
    /* ECU_TEST_RELAXED only. An inverter fault that is gone for
     * ECU_CM200_FAULT_CLEAR_MS is cleared, ECU_CM200_FAULT_RETRIES times. */
    bool fault;
    bool fault_counted;
    bool power_off;             /* the fault stays: restart the inverter */
    uint8_t fault_count;
    uint32_t fault_tick;
    uint32_t fault_seen_tick;
} ecu_cm200_supervisor_t;

bool ecu_faults_clear(const ecu_fault_inputs_t *faults);
bool ecu_rtd_conditions_met(const ecu_rtd_inputs_t *inputs);
ecu_rtd_step_t ecu_rtd_step(rtd_state_t state,
                            uint32_t buzz_start_tick,
                            const ecu_rtd_inputs_t *inputs,
                            uint32_t now_ms);

bool ecu_torque_allowed(const ecu_torque_inputs_t *inputs);
void ecu_discrete_filter_init(ecu_discrete_filter_t *filter);
/* Persistent-fault filter: trips once a fault episode has lasted persist_ms
 * (counted from the episode's first fault); an episode ends, and the trip
 * releases, only after recover_ms of continuous health. Starts tripped. */
typedef struct
{
    bool tripped;
    bool active;
    uint32_t since;
    uint32_t clear_since;
} ecu_persistent_fault_t;

void ecu_persistent_fault_init(ecu_persistent_fault_t *filter, uint32_t now);
bool ecu_persistent_fault_update(ecu_persistent_fault_t *filter,
                                 bool fault_now,
                                 uint32_t now,
                                 uint32_t persist_ms,
                                 uint32_t recover_ms);

bool ecu_discrete_fault_update(ecu_discrete_filter_t *filter,
                               bool raw_fault,
                               uint8_t assert_samples,
                               uint8_t clear_samples);

/* Faults as ready-to-drive should see them while it is active. Torque does not
 * use this: every fault still cuts torque at once.
 * - hard, IMD, BMS, BSPD and latched CM200 faults: passed through;
 * - AMS, CAN, CM200 feedback, APPS, BSE: only after ECU_RTD_FAULT_HOLD_MS;
 * - BPPC: never. It holds zero torque until the pedal is released. */
ecu_fault_inputs_t ecu_rtd_hold_faults(ecu_persistent_fault_t *hold,
                                       const ecu_fault_inputs_t *faults,
                                       bool cm200_not_ready,
                                       bool rtd_active,
                                       uint32_t now);
bool ecu_bspd_raw_is_fault(bool raw_pin_high);
void ecu_cm200_build_disable_packet(uint8_t data[ECU_CM200_DATALEN]);
void ecu_cm200_build_torque_packet(uint8_t data[ECU_CM200_DATALEN], int16_t torque_cmd);
void ecu_cm200_apply_rolling_counter(uint8_t data[ECU_CM200_DATALEN], uint8_t rolling_counter);
uint8_t ecu_cm200_next_rolling_counter(uint8_t rolling_counter);
bool ecu_cm200_packet_enabled(const uint8_t data[ECU_CM200_DATALEN]);
int16_t ecu_cm200_packet_torque(const uint8_t data[ECU_CM200_DATALEN]);
bool ecu_cm200_update_unlock(bool torque_allowed, uint8_t *disable_unlock_cycles);
int16_t ecu_torque_slew_limit(int16_t current_0p1nm,
                              int16_t target_0p1nm,
                              uint16_t rise_step_0p1nm,
                              uint16_t fall_step_0p1nm);
void ecu_cm200_supervisor_init(ecu_cm200_supervisor_t *supervisor);
bool ecu_cm200_supervisor_update(ecu_cm200_supervisor_t *supervisor,
                                 bool controller_on,
                                 bool feedback_ready,
                                 bool immediate_fault,
                                 uint32_t now_ms);
bool ecu_heartbeat_expired(uint32_t last_tick, uint32_t now_tick, uint32_t max_age_ms);
/* CAN RX0 (protected traffic) fault recovery rule. A FIFO0 overrun or
 * receive failure inhibits torque/RTD; it may clear only after hold_ms with
 * no newer fault AND at least one protected frame accepted since the fault.
 * Protocol-level checks (AMS sequence/CRC/freshness, CM200 staleness) still
 * independently gate any data lost in the overrun. */
bool ecu_can_rx_fault_may_clear(bool fault_active,
                                uint32_t fault_tick,
                                uint32_t now_tick,
                                uint32_t hold_ms,
                                uint32_t accepted_at_fault,
                                uint32_t accepted_now);

/* HV present, from the inverter bus voltage. Old or missing data means no. */
bool ecu_hv_active(bool was_active, int16_t bus_0p1v, uint32_t age_ms);

/* Warning only: HV at the inverter for ECU_HV_BMS_WARN_MS with BMS_OK low. */
bool ecu_hv_bms_warning(ecu_persistent_fault_t *filter, bool bms_ok_low,
                        int16_t bus_0p1v, uint32_t age_ms, uint32_t now);

#endif /* __ECU_SAFETY_H_ */
