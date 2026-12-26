/*
 * torque_chain.h - from the pedal to the torque that is asked of the inverter.
 * Author: Mahad Faisal* (2026)
 *
 * 1 gate      no torque with a fault, before ready-to-drive or until the pedal was lifted
 * 2 pedal     pedal position to torque
 * 3 inverter  not above what the CM200 says it can give
 * 4 ceiling   not above ECU_WHEELS_UP_MOTORING_CEILING_0P1NM (60S car)
 * 5 ramp      how fast torque rises and falls
 * 6 battery   not above the battery current limit, and steps 3 and 4 once more, because a
 *             falling ramp can still be above them
 * 7 last check  right before the inverter message is sent, against the values of that moment
 *
 * The pedal task runs 1 to 6 every cycle, the CAN task runs 7 for each send. No hardware, RTOS or globals in here.
 * Torque is in 0.1 Nm up to the ramp and in Nm in the battery step.
 */
#ifndef TORQUE_CHAIN_H
#define TORQUE_CHAIN_H

#include <stdbool.h>
#include <stdint.h>

#include "config/ecu_config.h"
#include "logic/torque/ecu_characterization_limiter.h"
#include "logic/torque/ecu_pack_current_model.h"
#include "logic/torque/ecu_torque_clamp.h"

/* Torque at 100% pedal. A build with a lower ceiling uses all of the pedal for it. */
#define PEDAL_FULL_TORQUE_0P1NM (ECU_PACK_60S ? ECU_WHEELS_UP_MOTORING_CEILING_0P1NM : (MAXTRQ * 10))

/* Everything the steps look at, taken at one moment. */
typedef struct
{
    bool torque_ok;                 /* no fault, ready to drive, inverter ready */
    bool lift_pedal_first;
    uint8_t pedal_percent;
    uint32_t cycle_ms;              /* since the last run */
    uint32_t now_ms;

    /* Inverter. */
    int16_t speed_rpm;
    int16_t dc_bus_0p1v;
    int16_t inverter_temp_0p1c;
    int16_t motor_temp_0p1c;
    int16_t torque_feedback_0p1nm;
    int16_t available_0p1nm;        /* motoring */
    int16_t regen_available_0p1nm;
    bool available_fresh;
    bool torque_feedback_fresh;
    bool state_fresh;
    bool inverter_enabled;
    bool inverter_ready;
    uint32_t speed_age_ms;
    uint32_t dc_bus_age_ms;
    uint32_t temperature_age_ms;
    uint32_t speed_generation;
    uint32_t dc_bus_generation;
    uint32_t temperature_generation;
    uint32_t available_generation;

    /* Limits of the AMS. */
    float discharge_limit_a;
    float charge_limit_a;
    uint32_t ams_limit_received_ms;
    uint8_t ams_limit_counter;
    bool ams_limit_valid;
    bool discharge_authorized;
    bool charge_authorized;

    /* Battery step. */
    const ecu_pack_current_calibration_runtime_t *calibration;
    float zero_torque_nm;           /* below this the motor counts as stopped giving torque */
    ecu_torque_clamp_state_t clamp_state;
    ecu_char_limiter_t limiter;     /* with ECU_MEASURED_CURRENT_LIMITER only, as is the next */
    bool current_fresh;
} torque_in_t;

/* What one run leaves for the next. */
typedef struct
{
    int16_t ramp_0p1nm;
    uint8_t unlock_cycles;          /* disable messages the inverter still needs */
} torque_state_t;

typedef struct
{
    bool gate_open;
    int16_t target_0p1nm;           /* after the ceiling, before the ramp */
    int16_t command_0p1nm;          /* 0: disable the inverter */
    bool valid;                     /* the contract is, too */
    ecu_torque_command_contract_t contract;     /* for the last check before sending */
} torque_out_t;

void torque_chain_init(torque_state_t *state);
void torque_chain_run(const torque_in_t *in, torque_state_t *state, torque_out_t *out);

/* The run took too long: zero instead. */
void torque_chain_too_late(const torque_in_t *in, torque_state_t *state, torque_out_t *out);

/* Step 7. Never above the candidate. */
typedef struct
{
    ecu_torque_commit_verification_t now;
    const ecu_char_limiter_t *limiter;  /* with ECU_MEASURED_CURRENT_LIMITER only, as is the next */
    bool current_fresh;
} torque_last_in_t;

void torque_chain_last_check(const ecu_torque_clamp_output_t *candidate, const torque_last_in_t *in,
                             float *torque_nm, ecu_torque_clamp_reason_t *reason);

/* Nm to the 0.1 Nm of the inverter message. */
int16_t torque_nm_to_0p1nm(float torque_nm);

#endif
