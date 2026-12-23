/*
 * Wheels-up current-model characterization limiter.
 *
 * Used ONLY by the ECU_WHEELS_UP_CHARACTERIZATION build, which exists to
 * collect the data that produces the pack-current calibration artifact. It
 * replaces the model-based torque clamp and residual monitor with:
 *
 *   - a fixed motoring-only torque ceiling (no regen);
 *   - a measured-current limiter on AMS pack current, targeting
 *     min(ECU_CHAR_CURRENT_LIMIT_A, AMS DCL). It follows 0x68C (every 20 ms)
 *     and falls back to 0x681 (100 ms average) when 0x68C is missing;
 *   - a latched hard trip when |measured current| exceeds that limit for
 *     300 ms: three 0x681 averages or fifteen 0x68C samples in a row. Torque
 *     is cut at 500 Nm/s from the first sample over, so a trip means that
 *     current stayed high after the torque was already gone;
 *   - zero torque while neither message is usable. This is not latched: when
 *     current data returns, torque ramps up again from zero;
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
/* Torque-limit rates. Each sample moves the limit by rate x its period. */
#define ECU_CHAR_LIMIT_RATE_UP_NM_S     20.0f
#define ECU_CHAR_LIMIT_RATE_DOWN_NM_S   100.0f
/* Over the limit but not yet for ECU_CHAR_TRIP_TIME_MS. */
#define ECU_CHAR_LIMIT_RATE_OVER_NM_S   500.0f
#define ECU_CHAR_SLOW_PERIOD_MS         100u
#define ECU_CHAR_FAST_PERIOD_MS         20u
/* Anti-windup: the limit may lead the committed torque by at most this. */
#define ECU_CHAR_LIMIT_HEADROOM_NM      10.0f
/* A cut shorter than this resumes at the earlier limit instead of ramping up
 * from zero again. */
#define ECU_CHAR_RESUME_MS              500u
/* Continuous time over the limit before the hard trip latches. */
#define ECU_CHAR_TRIP_TIME_MS           300u
/* An over-current cut ends after this long with the current back below the
 * back-off level. The pedal must still be released before torque returns. */
#define ECU_CHAR_TRIP_CLEAR_MS          1500u
/* Maximum age of the current sample used for nonzero torque. 0x681 is a
 * 10 Hz frame: three periods plus the measured 49 ms worst protected latency. */
#define ECU_CHAR_MAX_MEASUREMENT_AGE_MS 400u
/* 0x68C older than this (four in a row lost) hands over to 0x681. */
#define ECU_CHAR_MAX_FAST_AGE_MS        100u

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
    uint32_t last_fast_sequence;
    uint32_t over_limit_ms;
    uint32_t slow_over_limit_ms;    /* the same on 0x681 averages */
    bool using_fast;
    bool fast_seen;
    uint32_t backoff_count;
    uint32_t trip_count;
    uint32_t lost_count;            /* times torque was cut for lost data */
    bool data_lost;
    float last_torque_nm;           /* highest in the last ECU_CHAR_RESUME_MS */
    uint32_t last_torque_ms;
    ecu_char_fault_t fault_reason;
    bool sample_seen;
    bool fault_latched;
    uint32_t fault_tick_ms;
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
    float fast_current_a;           /* 0x68C */
    uint32_t fast_sequence;
    uint32_t fast_tick_ms;
    bool fast_valid;
    bool authority_valid;
    bool discharge_authorized;
} ecu_char_monitor_input_t;

void ecu_char_limiter_init(ecu_char_limiter_t *lim);

/* Call on every CAN-task monitor cycle. Only a new sample sequence moves the
 * dynamic limit. Returns true while the fault is active (over-current clears itself, see
 * ECU_CHAR_TRIP_CLEAR_MS). */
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
