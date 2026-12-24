/*
 * Measured-current limiter.
 *
 * Used by the ECU_MEASURED_CURRENT_LIMITER builds: wheels-up characterization,
 * which collects the data for the pack-current calibration artifact, and the 60S
 * driving build. It replaces the model-based torque clamp and residual monitor
 * with:
 *
 *   - a fixed motoring-only torque ceiling (no regen);
 *   - a torque limit worked out from motor speed and bus voltage:
 *       torque = gain x 95 % of the current limit x volts / speed
 *     where the current limit is min(ECU_CHAR_CURRENT_LIMIT_A, AMS DCL). It is
 *     renewed every CAN cycle, so it follows a slipping wheel or a lower AMS
 *     limit without waiting for the current sensor;
 *   - the gain (mechanical power per electrical power) starts low and is
 *     corrected by the measured current: 0x68C (every 20 ms), or 0x681 (100 ms
 *     average) when 0x68C is missing. That current is up to 160 ms old, so the
 *     gain only moves when no torque and speed of that time explain it;
 *   - a latched hard trip when |measured current| exceeds the limit for
 *     300 ms: three 0x681 averages or fifteen 0x68C samples in a row. Current
 *     that the last commands do not explain cuts torque at 500 Nm/s from the
 *     first sample over;
 *   - zero torque while neither message is usable. This is not latched: when
 *     current data returns, torque ramps up again;
 *
 * The latched fault is reported through current_model_residual_fault, so the
 * existing hard-fault, error-task and commit paths remove torque unchanged.
 * Nothing here qualifies the calibration artifact or any drive release.
 */
#ifndef ECU_CHARACTERIZATION_LIMITER_H
#define ECU_CHARACTERIZATION_LIMITER_H

#include <stdbool.h>
#include <stdint.h>

/* The limiter holds this fraction of the active limit. */
#define ECU_CHAR_TARGET_FRACTION        0.95f
/* Held instead while the last sample is over the limit, to get below it soon. */
#define ECU_CHAR_OVER_FRACTION          0.70f
/* Below this fraction the current is low again: an over-current cut may end. */
#define ECU_CHAR_CLEAR_FRACTION         0.80f
/* The torque limit rises at most this fast: the 150 Nm ceiling in 0.3 s. It
 * falls at once. */
#define ECU_CHAR_LIMIT_RATE_UP_NM_S     500.0f
/* Over the limit and not explained by the last commands. */
#define ECU_CHAR_LIMIT_RATE_OVER_NM_S   500.0f
/* Without torque for ECU_CHAR_RESUME_MS the limit waits here and rises again. */
#define ECU_CHAR_LIMIT_HEADROOM_NM      10.0f
#define ECU_CHAR_SLOW_PERIOD_MS         100u
#define ECU_CHAR_FAST_PERIOD_MS         20u
/* Mechanical power per electrical power. The start value must be below the real
 * one: that only makes the first press a little weak. */
#define ECU_CHAR_GAIN_START             0.75f
#define ECU_CHAR_GAIN_MIN               0.40f
#define ECU_CHAR_GAIN_MAX               0.95f
/* Share of the difference taken per 0x68C sample. */
#define ECU_CHAR_GAIN_STEP              0.50f
/* A current sample tells nothing about the gain below this share of the limit. */
#define ECU_CHAR_GAIN_MIN_LOAD          0.40f
/* Torque lags the command by about this: use the speed the motor will have. */
#define ECU_CHAR_SPEED_LEAD_S           0.06f
/* How long an earlier command can still show in the measured current. */
#define ECU_CHAR_HISTORY_SLOT_MS        20u
#define ECU_CHAR_HISTORY_SLOTS          16u
#define ECU_CHAR_FAST_WINDOW_SLOTS      8u
#define ECU_CHAR_SLOW_WINDOW_SLOTS      16u
/* A cut shorter than this resumes at the earlier limit instead of ramping up
 * from zero again. */
#define ECU_CHAR_RESUME_MS              500u
/* Continuous time over the limit before the hard trip latches. A sample is up to
 * ECU_CHAR_FAST_WINDOW_SLOTS old, so it counts against the highest limit of that
 * time: a sudden drop of the AMS limit is not an over-current. */
#define ECU_CHAR_TRIP_TIME_MS           300u
/* An over-current cut ends after this long with the current back below the
 * back-off level. The pedal must still be released before torque returns. */
#define ECU_CHAR_TRIP_CLEAR_MS          1500u
/* Maximum age of the current sample used for nonzero torque. 0x681 is a
 * 10 Hz frame: three periods plus the measured 49 ms worst protected latency. */
#define ECU_CHAR_MAX_MEASUREMENT_AGE_MS 400u
/* Motor speed and bus voltage are sent every 10 ms. */
#define ECU_CHAR_MAX_POINT_AGE_MS       100u
/* 0x68C older than this (four in a row lost) hands over to 0x681. */
#define ECU_CHAR_MAX_FAST_AGE_MS        100u

typedef enum
{
    ECU_CHAR_FAULT_NONE = 0,
    ECU_CHAR_FAULT_OVERCURRENT,
    ECU_CHAR_FAULT_MEASUREMENT_LOST,
    ECU_CHAR_FAULT_INPUT_INVALID
} ecu_char_fault_t;

/* Lowest and highest torque, commanded or reported back, and speed / voltage in
 * ECU_CHAR_HISTORY_SLOT_MS. */
typedef struct
{
    float torque_min_nm, torque_max_nm;
    float ratio_min, ratio_max;             /* rad/s per volt */
    float limit_max_a;                      /* active current limit */
} ecu_char_slot_t;

typedef struct
{
    float torque_limit_nm;      /* current dynamic ceiling, 0..ceiling */
    float gain;                 /* see ECU_CHAR_GAIN_START */
    float ceiling_current_a;    /* Effective limit used at the last update. */
    float predicted_ceiling_nm;  /* Current-based ceiling before ramp and torque caps. */
    float speed_rad_s;
    float speed_rate_rad_s2;
    uint32_t last_update_ms;
    uint32_t history_slot;
    bool history_seen;
    ecu_char_slot_t history[ECU_CHAR_HISTORY_SLOTS];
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
    float torque_feedback_nm;       /* what the CM200 says the motor gives */
    float motor_speed_rpm;
    float bus_voltage_v;
    bool operating_point_valid;     /* speed and voltage are fresh */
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

/* Call on every CAN-task monitor cycle. The torque limit follows speed, voltage
 * and DCL on every call; only a new sample moves the gain. Returns true while the fault is active (over-current clears itself, see
 * ECU_CHAR_TRIP_CLEAR_MS). */
bool ecu_char_limiter_update(ecu_char_limiter_t *lim,
                             const ecu_char_monitor_input_t *in);

/* Effective current limit: min(fixed limit, DCL); 0 if unusable. */
float ecu_char_effective_limit_a(float current_limit_a, float dcl_a);

/* Round a nonnegative torque down to the 0.1 Nm wire resolution. */
float ecu_char_quantize_torque_down(float torque_nm);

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
