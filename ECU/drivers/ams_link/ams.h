/*
 * ams.h
 *
 *  Created on: Mar 28, 2024
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 */

#ifndef __AMS_H_
#define __AMS_H_

#include <stdbool.h>
#include <stdint.h>

#include "config/ecu_config.h"
#include "drivers/ams_link/ams_power_consumer.h"

#define NSEGS ECU_AMS_SEGMENT_COUNT
#define NFANS 10
#define NVOLTS 15
#define NTEMPS 24

/* Legacy bulk telemetry is retired by DER26-CAN-V4 because it
 * numerically outranked protected battery-authority traffic. The parser may
 * remain for offline/backward compatibility, but production CAN filters do
 * not accept it. */
#define AMS_TELEM_CANBUS_ID 0x6B1u
#define AMS_ESTIMATOR_CANBUS_ID 0x6B2u
/* Preserve the historical 75S wire slots for offline legacy decoding. */
#define AMS_PACKET_COUNT 72u

/* Compact AMS->ECU frames from the hardened AMS firmware. */
#define AMS_ECU_STATUS_CANBUS_ID 0x680u
#define AMS_ECU_ELECTRICAL_CANBUS_ID 0x681u
#define AMS_ECU_THERMAL_CANBUS_ID 0x682u
#define AMS_ECU_HEALTH_CANBUS_ID 0x683u
#define AMS_ECU_CURRENT_DIAG_CANBUS_ID 0x68Bu
#define AMS_ECU_FAST_CURRENT_CANBUS_ID 0x68Cu
#define AMS_ECU_CELL_INFO_CANBUS_ID 0x6C1u
#define AMS_ECU_CHIP_RESET_CANBUS_ID 0x6C2u
#define AMS_ECU_COMPACT_PROTOCOL_VERSION 1u

/* Passive AMS diagnostic/logger range. These frames are recorded and decoded
 * for observability only; they never participate in ECU torque permission. */
#define AMS_LOGGER_CAN_ID_FIRST 0x690u
#define AMS_LOGGER_CAN_ID_HEARTBEAT 0x690u
/* Existing AMS logger frames decoded for `ams why` (AMS logger contract v1). */
#define AMS_DIAG_CAN_ID_FAULT_REASONS 0x691u
#define AMS_DIAG_CAN_ID_SAFETY        0x69Du
#define AMS_DIAG_CAN_ID_WATCHDOG      0x69Eu
#define AMS_DIAG_CAN_ID_ADBMS         0x69Fu
#define AMS_LOGGER_CAN_ID_CELL_DETAIL 0x6A0u
#define AMS_LOGGER_CAN_ID_TEMP_DETAIL 0x6A1u
#define AMS_LOGGER_CAN_ID_VOLTAGE_MASKS 0x6A2u
#define AMS_LOGGER_CAN_ID_TEMP_MASKS_A 0x6A3u
#define AMS_LOGGER_CAN_ID_TEMP_MASKS_B 0x6A4u
#define AMS_LOGGER_CAN_ID_VOLTAGE_PEC 0x6A5u
#define AMS_LOGGER_CAN_ID_TEMP_DIAG_A 0x6A9u
#define AMS_LOGGER_CAN_ID_TEMP_DIAG_B 0x6AAu
#define AMS_LOGGER_CAN_ID_VOLTAGE_DIAG 0x6ABu
#define AMS_LOGGER_CAN_ID_SNAPSHOT_META 0x6ADu
#define AMS_LOGGER_CAN_ID_APM_SAMPLE 0x6AEu
#define AMS_LOGGER_CAN_ID_APM_HEALTH 0x6AFu
#define AMS_LOGGER_CAN_ID_APM_RAW 0x6B0u
#define AMS_LOGGER_CAN_ID_TX_SCHED_DIAG 0x6B3u
#define AMS_LOGGER_CAN_ID_ESTIMATOR_VOLTAGE_COMPARE 0x6B4u
#define AMS_LOGGER_CAN_ID_EKF_STATE 0x6B5u
#define AMS_LOGGER_CAN_ID_EKF_MODEL 0x6B6u
#define AMS_LOGGER_CAN_ID_EKF_COVARIANCE 0x6B7u
#define AMS_LOGGER_CAN_ID_EKF_SOH 0x6B8u
#define AMS_LOGGER_CAN_ID_EKF_CONTEXT 0x6B9u
#define AMS_LOGGER_CAN_ID_SOP_DISCHARGE 0x6BAu
#define AMS_LOGGER_CAN_ID_SOP_CHARGE 0x6BBu
#define AMS_LOGGER_CAN_ID_SOP_BINDING 0x6BCu
#define AMS_LOGGER_CAN_ID_FUSE_STATE 0x6BDu
#define AMS_LOGGER_CAN_ID_FUSE_LIMIT 0x6BEu
#define AMS_LOGGER_CAN_ID_TUNING_META 0x6BFu
#define AMS_LOGGER_CAN_ID_SOP_META 0x6C0u
#define AMS_LOGGER_CAN_ID_LAST 0x6C0u
#define AMS_LOGGER_PROTOCOL_VERSION_V4 3u
#define AMS_LOGGER_SNAPSHOT_VERSION_V4 2u
#define AMS_LOGGER_PHASE_BITS 3u
#define AMS_LOGGER_PHASE_MASK 0x07u
#define AMS_LOGGER_FRAGMENT_SEQ_MASK 0x1Fu
#define AMS_ECU_DIAG_FEEDBACK_CAN_ID 0x6F0u
#define AMS_ECU_DIAG_FEEDBACK_VERSION 1u

static inline uint8_t ams_logger_phase_from_tag(uint8_t tag)
{
    return (uint8_t)(tag & AMS_LOGGER_PHASE_MASK);
}
static inline uint8_t ams_logger_seq5_from_tag(uint8_t tag)
{
    return (uint8_t)((tag >> AMS_LOGGER_PHASE_BITS) &
                     AMS_LOGGER_FRAGMENT_SEQ_MASK);
}

/* Authoritative SoP/SoH protocol v2 from AMS v0.3.3+. */
#ifndef AMS_POWER_AUTHORITY_REQUIRED_FOR_TORQUE
#define AMS_POWER_AUTHORITY_REQUIRED_FOR_TORQUE 1u
#endif

#define AMS_FRAME_DLC 8u
#define AMS_STALE_TIMEOUT_MS 1000u
/* AMS_ECU_CAN_CONTRACT: torque/inverter authority must be removed no later
 * than 1000 ms after the last fresh, sequence-advancing 0x680. The same bound
 * applies to the torque-gating 0x681/0x682 summaries sent in that bundle.
 * A repeated 0x680 sequence does not refresh this timer. AMS bus-off policy
 * (2000 ms hard-fail) is ordered after this deadline, so it must stay < 2000. */
#define AMS_COMPACT_STATUS_TIMEOUT_MS 1000u

/* Physical-plausibility envelope for summaries used by the ECU torque gate.
 * These are data-integrity bounds, not the AMS's operational trip limits. */
#define AMS_CELL_VALID_MIN_MV       500u
#define AMS_CELL_VALID_MAX_MV      5000u
#define AMS_PACK_VALID_MAX_0P1V   10000u
/* 0x681 pack voltage is rounded to 0.1 V; allow source/cell-sum rounding. */
#define AMS_PACK_CELL_SUM_TOLERANCE_MV 200u
#define AMS_CURRENT_VALID_MIN_0P1A (-10000)
#define AMS_CURRENT_VALID_MAX_0P1A  10000
#define AMS_TEMP_VALID_MIN_0P1C     (-400)
#define AMS_TEMP_VALID_MAX_0P1C      1500
#define AMS_TOTAL_CELL_COUNT          (NSEGS * NVOLTS)
#define AMS_TOTAL_TEMP_COUNT          (NSEGS * NTEMPS)
#if ECU_PACK_60S && (AMS_TOTAL_CELL_COUNT != 60 || AMS_TOTAL_TEMP_COUNT != 96)
#error "The 60S car requires the 60-cell, 96-temperature AMS contract"
#endif

#define AMS_THERMAL_OVERTEMP_FAULT_BIT       4u
#define AMS_THERMAL_SEVERE_OVERTEMP_BIT      5u
#define AMS_THERMAL_INVALID_OR_READ_FAULT_BIT 7u
#define AMS_THERMAL_TORQUE_BLOCK_MASK \
    ((uint8_t)((1u << AMS_THERMAL_OVERTEMP_FAULT_BIT) | \
               (1u << AMS_THERMAL_SEVERE_OVERTEMP_BIT) | \
               (1u << AMS_THERMAL_INVALID_OR_READ_FAULT_BIT)))

typedef struct
{
    uint16_t header;
    uint16_t *d0;
    uint16_t *d1;
    uint16_t *d2;
} ams_data_packet_t;

typedef struct
{
    uint16_t volts[NVOLTS];
    uint16_t temps[NTEMPS];
} segment_t;

typedef struct
{
    uint16_t words[4];

    uint32_t last_rx_tick;
    uint32_t rx_count;
    bool valid;
} ams_estimator_status_t;

/* 0x6C1 values for the command line and the log only. -1 means not known: an
 * AMS that does not send the frame, a frame older than
 * AMS_CELL_INFO_TIMEOUT_MS, or a value the AMS marked not valid. */
#define AMS_CELL_INFO_TIMEOUT_MS 3000u
typedef struct
{
    int16_t chip_resets;
    int16_t chain_restarts;
    int16_t weak_charge_0p1pct;
    int8_t weak_segment;        /* From 0. */
    int8_t weak_cell;
    int8_t weak_held;           /* 1: measured at an earlier rest. */
    int8_t parallel_warning;
    int8_t parallel_segment;
    int8_t parallel_cell;
} ams_cell_info_t;

/* 0x6C2, the last cell chip that reset by itself. Same rules as 0x6C1. */
typedef struct
{
    int16_t sequence;
    int16_t chip_mask;          /* bit 0: segment 0. 0: none since power-up. */
    int16_t full;               /* 1: full restart, 0: quiet recovery. */
    int16_t bms_dropped;
    int32_t duration_ms;        /* -1 also while it runs. */
    int16_t quiet_count;
    int16_t full_count;
} ams_chip_reset_t;

typedef struct
{
    uint16_t state;
    uint16_t air_state;
    uint16_t imd_ok;
    uint16_t imd_status;
    uint16_t imd_duty;
    uint16_t current;
    uint16_t max_temp;
    uint16_t min_volt;
    uint16_t max_volt;
    segment_t segs[NSEGS];
    uint16_t fans[NFANS];
    ams_estimator_status_t estimator;

    /* Compact 0x680 status frame. */
    uint8_t compact_protocol_version;
    uint8_t compact_sequence;
    uint8_t compact_state;
    uint8_t compact_status_flags;
    uint8_t compact_fault_flags;
    uint8_t voltage_fault_reason;
    uint8_t temp_fault_reason;
    uint8_t current_fault_reason;
    bool compact_status_valid;
    bool compact_protocol_valid;
    bool bms_ok;
    bool bms_inhibited;
    bool ams_hard_fault;
    bool ams_soft_fault;
    bool voltage_valid;
    bool current_valid;
    bool temp_valid;
    bool ams_can_fault;
    bool voltage_fault;
    bool temp_fault;
    bool current_fault;
    bool charger_fault;
    bool adbms_diag_fault;
    bool task_heartbeat_fault;
    bool logger_heartbeat_fault;
    bool compact_sequence_repeated;
    bool compact_sequence_fault;
    uint8_t compact_sequence_repeats;
    uint32_t compact_status_rx_count;
    uint32_t compact_sequence_error_count;
    uint32_t last_status_rx_tick;
    bool compact_status_stale;

    /* Compact 0x681 electrical frame. */
    uint16_t pack_voltage_0p1v;
    int16_t pack_current_0p1a;
    uint16_t min_cell_mv;
    uint16_t max_cell_mv;
    bool compact_electrical_valid;
    bool compact_electrical_sane;
    bool compact_electrical_stale;
    uint32_t last_electrical_rx_tick;
    uint32_t compact_electrical_sequence;

    /* Compact 0x682 thermal frame. */
    int16_t max_temp_0p1c;
    int16_t min_temp_0p1c;
    int16_t avg_temp_0p1c;
    uint8_t max_fan_percent;
    uint8_t thermal_flags;
    bool compact_thermal_valid;
    bool compact_thermal_sane;
    bool compact_thermal_stale;
    uint32_t last_thermal_rx_tick;

    /* Compact 0x683 health/location frame. */
    uint8_t max_voltage_segment;
    uint8_t max_voltage_cell;
    uint8_t min_voltage_segment;
    uint8_t min_voltage_cell;
    uint8_t max_temp_segment;
    uint8_t max_temp_sensor;
    uint8_t usable_cell_count;
    uint8_t usable_temp_count;
    bool compact_health_valid;
    bool compact_health_sane;
    bool compact_health_stale;
    uint32_t last_health_rx_tick;

    /* 0x68C: every DHAB sample, 50 Hz, wheels-up AMS r12 and later. The AMS
     * current task sends it, so it says nothing about the rest of the AMS and
     * must never refresh AMS liveness. */
    int16_t fast_current_0p1a;
    bool fast_current_valid;
    uint8_t fast_current_sequence;
    uint32_t fast_current_rx_count;
    uint32_t last_fast_current_rx_tick;

    /* 0x6C1, 1 Hz, information only. Read it through ams_cell_info(). It must
     * never refresh AMS liveness. */
    uint8_t cell_info[AMS_FRAME_DLC];
    uint32_t cell_info_rx_count;
    uint32_t last_cell_info_rx_tick;

    /* 0x6C2, 1 Hz and after an event, information only. ams_chip_reset(). */
    uint8_t chip_reset[AMS_FRAME_DLC];
    uint32_t chip_reset_rx_count;
    uint32_t last_chip_reset_rx_tick;

    /* Advisory 0x68B canonical pack-current source diagnostics. Source ID is
     * never used to select a different torque model or grant authority. */
    uint8_t current_source;
    uint8_t current_quality;
    uint8_t current_boundary;
    uint8_t current_source_epoch;
    uint16_t current_sample_sequence_low;
    uint16_t current_sample_age_ms;
    uint32_t current_physical_sample_tick;
    bool current_diag_valid;
    bool current_diag_sane;
    uint32_t current_diag_rx_count;
    uint32_t last_current_diag_rx_tick;

    /* Passive 0x690-0x6C0 logger stream health and selected decoded APM/data.
     * This block is diagnostic-only and intentionally excluded from
     * ams_allows_torque(). */
    uint8_t logger_protocol_version;
    uint8_t logger_sequence;
    uint8_t logger_snapshot_version;
    uint8_t logger_snapshot_sequence;
    uint8_t logger_phase;
    uint8_t logger_phase_count;
    uint32_t logger_measurement_sequence;
    uint32_t logger_rx_count;
    uint32_t logger_bad_count;
    uint32_t logger_last_rx_tick;
    uint16_t logger_last_id;
    bool logger_fragment_seq_valid;
    uint8_t logger_fragment_seq5;
    uint8_t logger_phase_seen_mask;
    uint8_t logger_cell_fragment_mask[NSEGS];
    uint8_t logger_temp_fragment_mask[NSEGS];
    bool logger_snapshot_complete;

    /* Decoded AMS readiness diagnostics from existing passive logger frames
     * (0x690 heartbeat, 0x691 fault reasons, 0x69D safety, 0x69E watchdog,
     * 0x69F ADBMS). Observability only: never used for torque or shutdown. */
    uint8_t diag_state;
    uint8_t diag_hb_flags;       /* 0x690 byte 3 */
    uint8_t diag_valid_flags;    /* 0x690 byte 4 */
    uint8_t diag_current_flags;  /* 0x690 byte 5 */
    uint8_t diag_reasons[8];     /* 0x691 bytes 0..7 */
    uint8_t diag_safety_flags;   /* 0x69D byte 7 */
    uint8_t diag_watchdog_flags; /* 0x69E byte 0 */
    uint8_t diag_adbms_flags;    /* 0x69F byte 6 */
    uint8_t diag_adbms_state;    /* 0x69F byte 7 */
    uint8_t diag_seen_mask;      /* bit per frame above, in that order */
    uint32_t diag_sop_reason;    /* 0x6C0 h=0 bytes 4..7 */
    uint8_t diag_fuse_flags;     /* 0x6BD sub0 byte 1 */
    uint16_t diag_fuse_util;     /* 0x6BD sub0 bytes 2..3, x1e-4 */
    uint16_t diag_fuse_reason;   /* 0x6BD sub2 bytes 2..3 */
    uint8_t diag_sop_seen;       /* bit0 0x6C0, bit1 fuse sub0, bit2 fuse sub2 */
    uint32_t diag_hb_rx_tick;
    uint32_t logger_snapshot_gap_count;
    uint32_t logger_incomplete_snapshot_count;
    uint32_t logger_phase_gap_count;
    uint32_t logger_cell_fragment_gap_count;
    uint32_t logger_temp_fragment_gap_count;
    uint32_t logger_duplicate_fragment_count;
    uint32_t logger_out_of_order_count;
    uint16_t tx_sched_protected_deadline_miss;
    uint16_t tx_sched_detail_superseded;
    uint16_t tx_sched_detail_recovery_discard;
    uint8_t tx_sched_protected_superseded;
    uint8_t tx_sched_flags;
    uint8_t estimator_voltage_compare_index;
    uint8_t estimator_voltage_compare_flags;
    int16_t estimator_avg_minus_raw_mv;
    int16_t estimator_iir_minus_raw_mv;
    uint16_t estimator_voltage_compare_sequence;
    int16_t apm_current1_0p01a;
    int16_t apm_current2_0p01a;
    uint16_t apm_voltage1_0p1v;
    uint16_t apm_voltage2_0p1v;
    uint8_t apm_flags;
    uint8_t apm_stage;
    uint8_t apm_reason;
    uint8_t apm_device_id;
    uint16_t apm_conversion_count;
    uint16_t apm_sample_age_ms;
    int32_t apm_i1_raw;
    int16_t apm_vb1_raw;
    uint8_t apm_i1_phase;
    uint8_t apm_calibration_profile;

    /* Authoritative dynamic power envelope (0x684-0x687) plus optional
     * strategy/resource (0x689) and binding metadata (0x68A). */
    der26_power_consumer_t power_consumer;
    der26_power_immediate_authority_t power_authority;
    bool power_authority_valid;
    bool power_authority_stale;

    uint32_t last_rx_tick;
    uint32_t rx_count;
    uint32_t bad_rx_count;
    uint16_t last_packet_header;
    bool stale;
} ams_t;

void segment_init(segment_t *dev);
void ams_init(ams_t *dev);
bool ams_parse_telemetry_frame(ams_t *dev, const uint8_t *data, uint8_t dlc, uint32_t now_ms);
bool ams_parse_estimator_frame(ams_t *dev, const uint8_t *data, uint8_t dlc, uint32_t now_ms);
bool ams_parse_can_frame(ams_t *dev, uint32_t std_id, bool is_standard, uint8_t dlc, const uint8_t *data, uint32_t now_ms);
/* Measured pack current usable for torque: 0x681 or 0x68C, each by its own
 * age. 0x680 must report current valid for either. */
/* Skipped 0x680 counters are only counted; lost data is caught by its age.
 * The same counter this many times in a row is a stuck AMS sender. */
#define AMS_SEQUENCE_STUCK_COUNT 5u
bool ams_slow_current_fresh(const ams_t *dev, uint32_t now_ms, uint32_t max_age_ms);
bool ams_fast_current_fresh(const ams_t *dev, uint32_t now_ms, uint32_t max_age_ms);
ams_cell_info_t ams_cell_info(const ams_t *dev, uint32_t now_ms);
ams_chip_reset_t ams_chip_reset(const ams_t *dev, uint32_t now_ms);
bool ams_is_known_can_id(uint32_t std_id);
bool ams_is_logger_can_id(uint32_t std_id);
void ams_invalidate_can_frame(ams_t *dev, uint32_t std_id);
void ams_update_stale(ams_t *dev, uint32_t now_ms);
bool ams_allows_torque(const ams_t *dev);
/* Everything in ams_allows_torque() except SoP power authority. */
bool ams_temperature_coverage_ok(const ams_t *dev);
bool ams_health_ok(const ams_t *dev);
/* A fresh power limit that allows discharge. */
bool ams_discharge_allowed(const ams_t *dev);
bool ams_power_authority_allows_torque_command(
    const der26_power_immediate_authority_t *authority,
    int16_t torque_0p1nm);

bool ams_get_immediate_power_authority(const ams_t *dev,
                                       uint32_t now_ms,
                                       der26_power_immediate_authority_t *authority);
bool ams_get_feasibility_envelope(const ams_t *dev,
                                  uint32_t now_ms,
                                  der26_power_feasibility_envelope_t *envelope);
bool ams_get_power_resource_state(const ams_t *dev,
                                  uint32_t now_ms,
                                  der26_power_resource_state_t *resource);
bool ams_get_power_soh(const ams_t *dev,
                       uint32_t now_ms,
                       der26_power_soh_t *soh);
bool ams_encode_mission_request(uint8_t profile,
                                uint8_t counter,
                                bool stationary_confirmed,
                                uint8_t payload[8]);

#endif /* __AMS_H_ */
