/*
 * Wheels-up current-model characterization limiter.
 *
 * Used ONLY by the ECU_WHEELS_UP_CHARACTERIZATION build, which exists to
 * collect the data that produces the pack-current calibration artifact. It
 * replaces the model-based torque clamp and residual monitor with:
 *
 *   - a fixed motoring-only torque ceiling (no regen);
 *   - a measured-current limiter on AMS 0x681 pack current, targeting
 *     min(ECU_CHAR_CURRENT_LIMIT_A, AMS DCL);
 *   - a latched hard trip when |measured current| exceeds that limit, or when
 *     current data is invalid/stale while torque is active.
 *
 * The latched fault is reported through current_model_residual_fault, so the
 * existing hard-fault, error-task and commit paths remove torque unchanged.
 * Nothing here qualifies the calibration artifact or any drive release.
 */
#ifndef ECU_CHARACTERIZATION_LIMITER_H
#define ECU_CHARACTERIZATION_LIMITER_H

#include <stdbool.h>
#include <stdint.h>

/* Limiter begins backing off torque at this fraction of the active limit. */
#define ECU_CHAR_BACKOFF_FRACTION       0.80f
/* Torque-limit change per accepted current sample. */
#define ECU_CHAR_LIMIT_STEP_UP_NM       2.0f   /* 20 Nm/s at 10 Hz */
#define ECU_CHAR_LIMIT_STEP_DOWN_NM     10.0f
/* Anti-windup: the limit may lead the committed torque by at most this. */
#define ECU_CHAR_LIMIT_HEADROOM_NM      10.0f
/* Consecutive over-limit samples before the hard trip latches. One sample:
 * at the 10 Hz 0x681 rate a second sample would add 100 ms of exposure. */
#define ECU_CHAR_TRIP_SAMPLES           1u
/* Maximum age of the current sample used for nonzero torque. 0x681 is a
 * 10 Hz frame: one period plus the measured 49 ms worst protected latency. */
#define ECU_CHAR_MAX_MEASUREMENT_AGE_MS 150u

typedef enum
{
    ECU_CHAR_FAULT_NONE = 0,
    ECU_CHAR_FAULT_OVERCURRENT,
    ECU_CHAR_FAULT_MEASUREMENT_LOST,
    ECU_CHAR_FAULT_INPUT_INVALID
} ecu_char_fault_t;

typedef struct
{
    float torque_limit_nm;      /* current dynamic ceiling, 0..ceiling */
    float last_measured_a;
    uint32_t last_sample_tick_ms;
    uint32_t last_sequence;
    uint16_t over_limit_count;
    uint32_t backoff_count;
    uint32_t trip_count;
    ecu_char_fault_t fault_reason;
    bool sample_seen;
    bool fault_latched;
} ecu_char_limiter_t;

typedef struct
{
    float measured_pack_current_a;  /* AMS 0x681, sign ignored (|I| used) */
    float dcl_a;
    float committed_torque_nm;      /* last hardware-committed torque */
    float ceiling_nm;               /* fixed build ceiling */
    float current_limit_a;          /* fixed build current limit */
    uint32_t sample_tick_ms;
    uint32_t sample_sequence;
    uint32_t now_ms;
    bool measurement_valid;
    bool authority_valid;
    bool discharge_authorized;
} ecu_char_monitor_input_t;

void ecu_char_limiter_init(ecu_char_limiter_t *lim);

/* Call on every CAN-task monitor cycle. Only a new sample sequence moves the
 * dynamic limit. Returns true when the fault is latched (latched until reset). */
bool ecu_char_limiter_update(ecu_char_limiter_t *lim,
                             const ecu_char_monitor_input_t *in);

/* Effective current limit: min(fixed limit, DCL); 0 if unusable. */
float ecu_char_effective_limit_a(float current_limit_a, float dcl_a);

/* Torque the APPS task may request. Motoring only, never above the ceiling,
 * the CM200 positive capability or the dynamic limit. Returns 0 when any
 * precondition fails. */
float ecu_char_select_torque(const ecu_char_limiter_t *lim,
                             float requested_nm,
                             float ceiling_nm,
                             float cm200_positive_cap_nm,
                             bool authority_valid,
                             bool discharge_authorized,
                             float dcl_a,
                             bool measurement_fresh);

#endif
