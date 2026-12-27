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
    bool too_late;
    bool valid;                     /* the contract is, too */
    int16_t pedal_0p1nm;            /* after each step; all 0 with the gate closed */
    int16_t inverter_0p1nm;
    int16_t target_0p1nm;           /* after the ceiling */
    int16_t ramp_0p1nm;
    int16_t command_0p1nm;          /* after the battery limit. 0: disable the inverter */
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

/* For the log: what decided the torque. Tools/logs/decode_can_log.py has the names. */
typedef enum
{
    TORQUE_BY_PEDAL,                /* nothing lowered it */
    TORQUE_BY_FAULT,                /* 1: the gate, a fault that cuts torque */
    TORQUE_BY_NOT_READY,            /*    no ready-to-drive, or the inverter is not ready */
    TORQUE_BY_LIFT_PEDAL,           /*    waits until the driver lifts the pedal */
    TORQUE_BY_INVERTER_LIMIT,       /* 3, also when step 6 applied it */
    TORQUE_BY_CEILING,              /* 4, the same */
    TORQUE_BY_RAMP,                 /* 5, rising or falling */
    TORQUE_BY_BATTERY_LIMIT,        /* 6 */
    TORQUE_BY_TOO_LATE,
    TORQUE_BY_CHANGED_BEFORE_SEND,  /* 7 */
    TORQUE_BY_COUNT,
} torque_by_t;

/* Returns the step that set the torque of one run. *lowered has bit n for each torque_by_t n
 * that lowered it. fault: one that cuts torque was there. */
torque_by_t torque_chain_explain(const torque_in_t *in, const torque_out_t *out, bool fault,
                                 uint32_t *lowered);

/* What the log keeps of it. */
typedef struct
{
    int16_t pedal_0p1nm, inverter_0p1nm, ceiling_0p1nm, ramp_0p1nm, battery_0p1nm; /* one run */
    uint8_t by;                     /* torque_by_t of that run */
    bool changed_before_send;       /* the last message had less torque than its run gave */
    int16_t sent_0p1nm;             /* in that message */
    uint16_t lowered[TORQUE_BY_COUNT]; /* how often each one lowered the torque; wraps */
} torque_log_t;

/* Nm to the 0.1 Nm of the inverter message. */
int16_t torque_nm_to_0p1nm(float torque_nm);

#endif
