/*
 * ecu_config.h
 *
 * Safety-critical build contract for the DER26 ECU.  Keep hardware semantics
 * here instead of relying on generated CubeMX net names.
 */

#ifndef __ECU_CONFIG_H_
#define __ECU_CONFIG_H_

/*
 * 0: bench profile.  Torque requests and the two CM200 hardware-enable outputs
 *    remain inhibited while all sensing, CAN reception, CLI, and diagnostics run.
 * 1: vehicle profile. Requires all release evidence below.
 * 2: test-day profile. Real sensing/CAN/logging/cooling execute, but propulsion
 *    outputs remain inhibited exactly like bench.
 */
#ifndef ECU_BUILD_PROFILE
#define ECU_BUILD_PROFILE 0
#endif

#define ECU_BUILD_PROFILE_BENCH   0
#define ECU_BUILD_PROFILE_VEHICLE 1
#define ECU_BUILD_PROFILE_TESTDAY 2

/* The current release only qualifies four segments for LV bench use. */
#ifndef ECU_WHEELS_UP_60S
#define ECU_WHEELS_UP_60S 0
#endif
/* Driving on the ground with the 60S pack. The fault rules are those of the full
 * vehicle profile, not the relaxed ones of the wheels-up build. */
#ifndef ECU_DRIVE_60S
#define ECU_DRIVE_60S 0
#endif
#ifndef ECU_AMS_SEGMENT_COUNT
#define ECU_AMS_SEGMENT_COUNT 5u
#endif
#if ECU_AMS_SEGMENT_COUNT != 4u && ECU_AMS_SEGMENT_COUNT != 5u
#error "ECU_AMS_SEGMENT_COUNT must be 4 or 5"
#endif
#if (ECU_DRIVE_60S != 0) && (ECU_DRIVE_60S != 1)
#error "ECU_DRIVE_60S must be 0 or 1"
#endif
#if ECU_DRIVE_60S && ECU_WHEELS_UP_60S
#error "A build is either wheels-up or driving"
#endif
#if ECU_DRIVE_60S && (ECU_BUILD_PROFILE != ECU_BUILD_PROFILE_VEHICLE || ECU_AMS_SEGMENT_COUNT != 4u)
#error "The 60S driving build requires the four-segment vehicle profile"
#endif
/* What belongs to the car with the 60S pack, wheels up or driving. */
#define ECU_PACK_60S (ECU_WHEELS_UP_60S || ECU_DRIVE_60S)
#if ECU_WHEELS_UP_60S
#if ECU_WHEELS_UP_60S != 1 || ECU_BUILD_PROFILE != ECU_BUILD_PROFILE_VEHICLE || ECU_AMS_SEGMENT_COUNT != 4u
#error "Physical wheels-up requires the four-segment vehicle profile"
#endif
#elif !ECU_DRIVE_60S && ECU_AMS_SEGMENT_COUNT == 4u && ECU_BUILD_PROFILE != ECU_BUILD_PROFILE_BENCH
#error "The four-segment AMS configuration requires the inhibited ECU bench profile"
#endif

/* Wheels-up pack-current characterization. Breaks the dependency where the
 * pack-current calibration artifact can only be measured on a wheels-up run,
 * but the model clamp refuses torque without that artifact. This build replaces
 * the model clamp and residual monitor with a measured-current limiter
 * (power/ecu_characterization_limiter.h). It is never a drive release: it
 * cannot claim the current-model or residual evidence, and it is locked to the
 * wheels-up 60S vehicle profile. */
#ifndef ECU_WHEELS_UP_CHARACTERIZATION
#define ECU_WHEELS_UP_CHARACTERIZATION 0
#endif
#if (ECU_WHEELS_UP_CHARACTERIZATION != 0) && (ECU_WHEELS_UP_CHARACTERIZATION != 1)
#error "ECU_WHEELS_UP_CHARACTERIZATION must be 0 or 1"
#endif
#if ECU_WHEELS_UP_CHARACTERIZATION && !ECU_WHEELS_UP_60S
#error "Characterization requires the wheels-up 60S vehicle profile"
#endif
/* The driving build uses the same measured-current limiter, because the current
 * model is not calibrated. */
#define ECU_MEASURED_CURRENT_LIMITER (ECU_WHEELS_UP_CHARACTERIZATION || ECU_DRIVE_60S)
#if ECU_MEASURED_CURRENT_LIMITER
#if defined(ECU_CURRENT_MODEL_VALIDATED) && ECU_CURRENT_MODEL_VALIDATED
#error "A measured-current limiter build cannot claim ECU_CURRENT_MODEL_VALIDATED"
#endif
#if defined(ECU_CURRENT_RESIDUAL_VALIDATED) && ECU_CURRENT_RESIDUAL_VALIDATED
#error "A measured-current limiter build cannot claim ECU_CURRENT_RESIDUAL_VALIDATED"
#endif
#endif

/* Immutable source-package provenance for this reviewed TESTDAY drop.
 * This is an archive identity, not a claim that a Git object was available in
 * the review environment. */
#ifndef ECU_BUILD_SOURCE_REVISION
#define ECU_BUILD_SOURCE_REVISION "DER26-ECU-v2.10.7-SAFETY2-20260827"
#endif
/* Select the demand curve only. Pedal plausibility still uses raw position. */
/* Test and data-logging car: log a problem and keep driving, recover without a
 * reset. Cell limits, pedal faults, IMD, BSPD and BMS_OK stay as they are.
 * docs/TEST_RELAXED.md lists every difference. */
#ifndef ECU_TEST_RELAXED
#define ECU_TEST_RELAXED 0
#endif
#if (ECU_TEST_RELAXED != 0) && (ECU_TEST_RELAXED != 1)
#error "ECU_TEST_RELAXED must be 0 or 1"
#endif
#if ECU_TEST_RELAXED && !ECU_PACK_60S
#error "ECU_TEST_RELAXED is for wheels-up-60s and drive-60s"
#endif
/* All numbers the team may want to change. They are in config/settings.toml. */
#include "config/ecu_settings.h"
/* Saves the memory of the ECU at a crash (app/logging/crash_dump.h). Not in the car until it
 * is tested on the bench. */
#if defined(ECU_CRASH_DUMP) && ECU_CRASH_DUMP && ECU_DRIVE_60S
#error "ECU_CRASH_DUMP is for the bench"
#endif
/* A crash of the SD logger stops only the logger (app/logging/logger_guard.h). */
#ifndef ECU_LOGGER_CONTAINED
#define ECU_LOGGER_CONTAINED 0
#endif
#if (ECU_LOGGER_CONTAINED != 0) && (ECU_LOGGER_CONTAINED != 1)
#error "ECU_LOGGER_CONTAINED must be 0 or 1"
#endif
#if ECU_LOGGER_CONTAINED && ECU_DRIVE_60S
#error "ECU_LOGGER_CONTAINED is for the bench"
#endif
#if ECU_LOGGER_CONTAINED && defined(ECU_CRASH_DUMP) && ECU_CRASH_DUMP
#error "ECU_CRASH_DUMP does not know the task memory of ECU_LOGGER_CONTAINED"
#endif
/* Measures the longest critical section (drivers/interrupts_off.h). */
/* Bench only: a laptop can hold the values of `der hold`, shared/values/values.h. */
#ifndef DER_BENCH_HOLDS
#define DER_BENCH_HOLDS 0
#endif
#if (DER_BENCH_HOLDS != 0 && DER_BENCH_HOLDS != 1) || (DER_BENCH_HOLDS && ECU_BUILD_PROFILE != 0)
#error "DER_BENCH_HOLDS is 0 or 1 and only for the bench build"
#endif
#ifndef ECU_BENCH_INTERRUPTS_OFF
#define ECU_BENCH_INTERRUPTS_OFF 0
#endif
#if (ECU_BENCH_INTERRUPTS_OFF != 0) && (ECU_BENCH_INTERRUPTS_OFF != 1)
#error "ECU_BENCH_INTERRUPTS_OFF must be 0 or 1"
#endif
#if ECU_BENCH_INTERRUPTS_OFF && ECU_DRIVE_60S
#error "ECU_BENCH_INTERRUPTS_OFF is for the bench"
#endif

#ifndef ECU_PEDAL_SQUARED
#define ECU_PEDAL_SQUARED 0
#endif
#if (ECU_PEDAL_SQUARED != 0) && (ECU_PEDAL_SQUARED != 1)
#error "ECU_PEDAL_SQUARED must be 0 or 1"
#endif

/* The ECU's own values on the CAN bus, for a Raspberry Pi that logs it (app/can/ecu_broadcast.h).
 * 1 only when something listens: it adds about 500 messages a second, 7 % of the bus. */
#ifndef ECU_PI_BROADCAST
#define ECU_PI_BROADCAST 0
#endif
#if (ECU_PI_BROADCAST != 0) && (ECU_PI_BROADCAST != 1)
#error "ECU_PI_BROADCAST must be 0 or 1"
#endif
/* First 8 digits of the commit, from the build script. 0: not known. */
#ifndef ECU_FIRMWARE_COMMIT
#define ECU_FIRMWARE_COMMIT 0u
#endif

#define ECU_CAN_LOGGER_SCHEMA_REVISION "LOGGER3"
#define ECU_BUILD_CONFIG_FINGERPRINT \
    (0xEC021007u ^ (ECU_WHEELS_UP_CHARACTERIZATION ? 0x00C4A700u : 0u) ^ \
     (ECU_DRIVE_60S ? 0x00D21600u : 0u) ^ (ECU_PEDAL_SQUARED ? 1u : 0u) ^ (ECU_TEST_RELAXED ? 2u : 0u))

#if ((ECU_BUILD_PROFILE != ECU_BUILD_PROFILE_BENCH) && \
     (ECU_BUILD_PROFILE != ECU_BUILD_PROFILE_VEHICLE) && \
     (ECU_BUILD_PROFILE != ECU_BUILD_PROFILE_TESTDAY))
#error "ECU_BUILD_PROFILE must be 0 (bench), 1 (vehicle), or 2 (testday)"
#endif

#if ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE
#if ECU_WHEELS_UP_CHARACTERIZATION
#define ECU_BUILD_PROFILE_NAME "wheels-up-60s-char"
#elif ECU_WHEELS_UP_60S
#define ECU_BUILD_PROFILE_NAME "wheels-up-60s-1m"
#elif ECU_DRIVE_60S
#define ECU_BUILD_PROFILE_NAME "drive-60s"
#else
#define ECU_BUILD_PROFILE_NAME "vehicle"
#endif
#elif ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_TESTDAY
#define ECU_BUILD_PROFILE_NAME "testday"
#elif ECU_AMS_SEGMENT_COUNT == 4u
#define ECU_BUILD_PROFILE_NAME "bench-60s-1m"
#else
#define ECU_BUILD_PROFILE_NAME "bench"
#endif

/*
 * The original BSPD schematic exported a nominal 12 V, active-high 'BSPD Ok'
 * signal. The 2026-08-25 hardware correction adds a protected fail-low 3.3 V
 * interface before PE13; this reviewed package records that hardware item as
 * resolved.
 */
#ifndef ECU_BSPD_INTERFACE_3V3_VALIDATED
#define ECU_BSPD_INTERFACE_3V3_VALIDATED 1
#endif

#if ((ECU_BSPD_INTERFACE_3V3_VALIDATED != 0) && \
     (ECU_BSPD_INTERFACE_3V3_VALIDATED != 1))
#error "ECU_BSPD_INTERFACE_3V3_VALIDATED must be 0 or 1"
#endif

#if ((ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE) && \
     (ECU_BSPD_INTERFACE_3V3_VALIDATED != 1))
#error "Vehicle profile requires a validated 12 V BSPD-OK to 3.3 V PE13 interface"
#endif

/* The torque gate depends on these CM200 EEPROM/CAN settings being
 * measured on the real controller: standard 11-bit offset 0x0A0, required
 * A5/A7/AA/AB/AC/B1 broadcasts active at the documented rates, CAN torque
 * mode, and rolling-counter checking enabled. The fixed 333 Hz 0x0B0 high-
 * speed stream and other unused 100 Hz broadcasts must remain disabled unless
 * the whole-vehicle DER26-CAN-V4 arbitration/load test explicitly budgets them.
 * Vehicle target is 1 Mbit/s (the CM200 must be configured to match); the
 * safety/authority architecture must remain
 * correct at 250 kbps with detail telemetry allowed to degrade/supersede. */
#ifndef ECU_CM200_CAN_CONTRACT_VALIDATED
#define ECU_CM200_CAN_CONTRACT_VALIDATED 0
#endif

#if ((ECU_CM200_CAN_CONTRACT_VALIDATED != 0) && \
     (ECU_CM200_CAN_CONTRACT_VALIDATED != 1))
#error "ECU_CM200_CAN_CONTRACT_VALIDATED must be 0 or 1"
#endif

#if ((ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE) && \
     (ECU_CM200_CAN_CONTRACT_VALIDATED != 1))
#error "Vehicle profile requires validated CM200 broadcast IDs/rates/mode/counter settings"
#endif


/* The deterministic torque-to-pack-current clamp implementation and contract
 * tests are present. Vehicle use remains independently locked by the validation
 * evidence gate and by the deliberately invalid checked-in calibration. */
#ifdef ECU_AMS_POWER_CLAMP_IMPLEMENTED
#error "ECU_AMS_POWER_CLAMP_IMPLEMENTED is source controlled; do not define it externally"
#endif
#define ECU_AMS_POWER_CLAMP_IMPLEMENTED 1

#if ((ECU_AMS_POWER_CLAMP_IMPLEMENTED != 0) && \
     (ECU_AMS_POWER_CLAMP_IMPLEMENTED != 1))
#error "ECU_AMS_POWER_CLAMP_IMPLEMENTED must be 0 or 1"
#endif

/* Independent evidence acknowledgement.  This may be supplied by a release
 * build only after the source-owned implementation latch is enabled. */
#ifndef ECU_AMS_POWER_CLAMP_VALIDATED
#define ECU_AMS_POWER_CLAMP_VALIDATED 0
#endif

#if ((ECU_AMS_POWER_CLAMP_VALIDATED != 0) && \
     (ECU_AMS_POWER_CLAMP_VALIDATED != 1))
#error "ECU_AMS_POWER_CLAMP_VALIDATED must be 0 or 1"
#endif

#if ((ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE) && \
     (ECU_AMS_POWER_CLAMP_IMPLEMENTED != 1))
#error "Vehicle profile requires the conservative AMS DCL/CCL torque clamp implementation"
#endif

#if ((ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE) && \
     (ECU_AMS_POWER_CLAMP_VALIDATED != 1))
#error "Vehicle profile requires validation evidence for the conservative AMS DCL/CCL torque clamp"
#endif


/* Full-vehicle release evidence gates. Bench builds remain available with all
 * gates at zero. Each gate corresponds to an independently reviewable artifact
 * and may not be replaced by one generic release switch. */
#ifndef ECU_PINMAP_VALIDATED
#define ECU_PINMAP_VALIDATED 0
#endif
#ifndef ECU_APPS_CALIBRATION_VALIDATED
#define ECU_APPS_CALIBRATION_VALIDATED 0
#endif
#ifndef ECU_BSE_CALIBRATION_VALIDATED
#define ECU_BSE_CALIBRATION_VALIDATED 0
#endif
#ifndef ECU_DISCRETE_INPUTS_VALIDATED
#define ECU_DISCRETE_INPUTS_VALIDATED 0
#endif
#ifndef ECU_AMS_PROTOCOL_VALIDATED
#define ECU_AMS_PROTOCOL_VALIDATED 0
#endif
#ifndef ECU_CURRENT_MODEL_VALIDATED
#define ECU_CURRENT_MODEL_VALIDATED 0
#endif
#ifndef ECU_CURRENT_RESIDUAL_VALIDATED
#define ECU_CURRENT_RESIDUAL_VALIDATED 0
#endif
/* The measured-current limiter held the limit without a trip in a logged run on
 * this car. Only the driving build needs it. */
#ifndef ECU_CURRENT_LIMITER_VALIDATED
#define ECU_CURRENT_LIMITER_VALIDATED 0
#endif
/* Inverter restart time measured on this car (Tools/logs/inverter_restart.py). The
 * driving build faults after 100 ms of wrong torque echoes, and the inverter may
 * echo 0 Nm for a while after an enable. */
#ifndef ECU_INVERTER_RESTART_VALIDATED
#define ECU_INVERTER_RESTART_VALIDATED 0
#endif
/* Residual-monitor measurement uncertainty is part of the vehicle release
 * evidence, not a magic test-only constant. Values are in 0.1 A so they remain
 * usable in preprocessor gates and are converted to amperes by canbus_task. */
#ifndef ECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A
#define ECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A 0u
#endif
#ifndef ECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A
#define ECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A 0u
#endif

#if (ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE) && \
    ECU_CURRENT_RESIDUAL_VALIDATED && \
    ((ECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A == 0u) || \
     (ECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A == 0u))
#error "Vehicle current-residual validation requires nonzero measured negative/positive current uncertainty"
#endif
#ifndef ECU_COOLING_VALIDATED
#define ECU_COOLING_VALIDATED 0
#endif

#if (ECU_COOLANT_FLOW_SENSOR_REQUIRED != 0) && (ECU_COOLANT_FLOW_SENSOR_REQUIRED != 1)
#error "ECU_COOLANT_FLOW_SENSOR_REQUIRED must be 0 or 1"
#endif
#if (ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED != 0) && \
    (ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED != 1)
#error "ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED must be 0 or 1"
#endif

/* Source-owned implementation latch. Conversion, plausibility, debounced
 * fault policy and inverted PCE-XL PWM are implemented and host tested.
 * ECU_COOLING_VALIDATED remains a separate target-evidence gate for bath,
 * pressure, flow and assembled-loop validation. */
#ifdef ECU_COOLING_IMPLEMENTATION_COMPLETE
#error "ECU_COOLING_IMPLEMENTATION_COMPLETE is source controlled; do not define it externally"
#endif
#define ECU_COOLING_IMPLEMENTATION_COMPLETE 1
#ifndef ECU_RTOS_MEMORY_VALIDATED
#define ECU_RTOS_MEMORY_VALIDATED 0
#endif
#ifndef ECU_WCET_VALIDATED
#define ECU_WCET_VALIDATED 0
#endif
#ifndef ECU_CAN_LOAD_VALIDATED
#define ECU_CAN_LOAD_VALIDATED 0
#endif
#ifndef ECU_WATCHDOG_VALIDATED
#define ECU_WATCHDOG_VALIDATED 0
#endif
#ifndef ECU_SAFE_OUTPUTS_VALIDATED
#define ECU_SAFE_OUTPUTS_VALIDATED 0
#endif

#define ECU_FULL_RELEASE_EVIDENCE \
    (ECU_PINMAP_VALIDATED && ECU_APPS_CALIBRATION_VALIDATED && \
     ECU_BSE_CALIBRATION_VALIDATED && ECU_DISCRETE_INPUTS_VALIDATED && \
     ECU_AMS_PROTOCOL_VALIDATED && \
     (ECU_MEASURED_CURRENT_LIMITER || \
      (ECU_CURRENT_MODEL_VALIDATED && ECU_CURRENT_RESIDUAL_VALIDATED)) && \
     (!ECU_DRIVE_60S || (ECU_CURRENT_LIMITER_VALIDATED && ECU_INVERTER_RESTART_VALIDATED)) && \
     ECU_COOLING_VALIDATED && \
     ECU_RTOS_MEMORY_VALIDATED && ECU_WCET_VALIDATED && \
     ECU_CAN_LOAD_VALIDATED && ECU_WATCHDOG_VALIDATED && \
     ECU_SAFE_OUTPUTS_VALIDATED)

#if ((ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE) && \
     !(ECU_FULL_RELEASE_EVIDENCE))
#if !ECU_PINMAP_VALIDATED
#error "Vehicle release evidence missing for target pin mapping (ECU_PINMAP_VALIDATED)"
#endif
#if !ECU_APPS_CALIBRATION_VALIDATED
#error "Vehicle release evidence missing for pedal calibration (ECU_APPS_CALIBRATION_VALIDATED)"
#endif
#if !ECU_BSE_CALIBRATION_VALIDATED
#error "Vehicle release evidence missing for brake sensor calibration (ECU_BSE_CALIBRATION_VALIDATED)"
#endif
#if !ECU_DISCRETE_INPUTS_VALIDATED
#error "Vehicle release evidence missing for discrete inputs and fault response (ECU_DISCRETE_INPUTS_VALIDATED)"
#endif
#if !ECU_AMS_PROTOCOL_VALIDATED
#error "Vehicle release evidence missing for AMS protocol on the target pair (ECU_AMS_PROTOCOL_VALIDATED)"
#endif
#if ECU_DRIVE_60S && !ECU_CURRENT_LIMITER_VALIDATED
#error "Vehicle release evidence missing for the measured-current limiter (ECU_CURRENT_LIMITER_VALIDATED)"
#endif
#if ECU_DRIVE_60S && !ECU_INVERTER_RESTART_VALIDATED
#error "Vehicle release evidence missing for the inverter restart time (ECU_INVERTER_RESTART_VALIDATED)"
#endif
#if !ECU_CURRENT_MODEL_VALIDATED && !ECU_MEASURED_CURRENT_LIMITER
#error "Vehicle release evidence missing for pack current model (ECU_CURRENT_MODEL_VALIDATED)"
#endif
#if !ECU_CURRENT_RESIDUAL_VALIDATED && !ECU_MEASURED_CURRENT_LIMITER
#error "Vehicle release evidence missing for current residual monitoring (ECU_CURRENT_RESIDUAL_VALIDATED)"
#endif
#if !ECU_COOLING_VALIDATED
#error "Vehicle release evidence missing for assembled cooling loop (ECU_COOLING_VALIDATED)"
#endif
#if !ECU_RTOS_MEMORY_VALIDATED
#error "Vehicle release evidence missing for RTOS memory usage (ECU_RTOS_MEMORY_VALIDATED)"
#endif
#if !ECU_WCET_VALIDATED
#error "Vehicle release evidence missing for worst-case execution time (ECU_WCET_VALIDATED)"
#endif
#if !ECU_CAN_LOAD_VALIDATED
#error "Vehicle release evidence missing for CAN load on the target bus (ECU_CAN_LOAD_VALIDATED)"
#endif
#if !ECU_WATCHDOG_VALIDATED
#error "Vehicle release evidence missing for watchdog reset and recovery (ECU_WATCHDOG_VALIDATED)"
#endif
#if !ECU_SAFE_OUTPUTS_VALIDATED
#error "Vehicle release evidence missing for physical safe outputs (ECU_SAFE_OUTPUTS_VALIDATED)"
#endif
#endif

#if ((ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE) && \
     (ECU_COOLING_IMPLEMENTATION_COMPLETE != 1))
#error "Vehicle profile is locked: coolant temperature conversion and coolant fault policy are not implemented/calibrated"
#endif

/* Best-effort SD logger. It is deliberately non-gating and lower priority
 * than every sensing/control task. Bench images auto-start when a card is
 * available; vehicle release still requires separate logging/CAN-load proof. */
#ifndef ECU_DATA_LOGGER_ENABLE
#define ECU_DATA_LOGGER_ENABLE 1
#endif
#ifndef ECU_DATA_LOGGER_AUTOSTART
#define ECU_DATA_LOGGER_AUTOSTART \
    ((ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_BENCH) || \
     (ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_TESTDAY) || \
     ((ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE) && ECU_CAN_LOAD_VALIDATED) || \
     ECU_WHEELS_UP_CHARACTERIZATION)
#endif
#if (ECU_DATA_LOGGER_DEFAULT_HZ < 1u) || (ECU_DATA_LOGGER_DEFAULT_HZ > 100u)
#error "ECU_DATA_LOGGER_DEFAULT_HZ must be 1..100 Hz"
#endif

#define ECU_OUTPUTS_INHIBITED (ECU_BUILD_PROFILE != ECU_BUILD_PROFILE_VEHICLE)
#define ECU_ENABLE_IWDG       (ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE)

/* Approx. 2 s at the nominal 32 kHz LSI: /64, reload 999. */
#define ECU_IWDG_PRESCALER_REGISTER 4u
#define ECU_IWDG_RELOAD_REGISTER    999u

/* Discrete input semantics after the external interface circuitry. */
/* Only for the inverting interface on the 60S car.
 * The original fail-low interface must keep the default polarity. */
#ifndef ECU_BSPD_INVERTING_INTERFACE
#define ECU_BSPD_INVERTING_INTERFACE (ECU_PACK_60S ? 1 : 0)
#endif
#if ECU_BSPD_INVERTING_INTERFACE == 1 && ECU_PACK_60S
#define ECU_BSPD_OK_ACTIVE_HIGH       0
#elif ECU_BSPD_INVERTING_INTERFACE == 0
#define ECU_BSPD_OK_ACTIVE_HIGH       1
#else
#error "Inverting BSPD interface requires a 60S vehicle profile"
#endif
#define ECU_BMS_FAIL_ACTIVE_HIGH      1
#define ECU_IMD_FAIL_ACTIVE_HIGH      1
#define ECU_MTR_FAULT_ACTIVE_HIGH     1
#define ECU_MTR_OK_ACTIVE_LOW         1
#define ECU_RTD_BUTTON_ACTIVE_LOW     1

/* The CAN controller does not repeat a frame that lost the bus (automatic
 * retransmission is off), so the CAN task sends a lost command again, and only
 * this many lost commands in a row (10 ms each) are a CAN fault. */
#define ECU_CM200_COMMAND_RESENDS     3u
#define ECU_CM200_COMMAND_LOST_LIMIT  5u
#if ECU_DRIVE_60S && ECU_APPS_MISMATCH_WARN_ONLY
#error "The driving build must cut torque on a pedal or brake sensor mismatch"
#endif

/* CM200 command contract from 0A-0163-04. */
#define ECU_CM200_FORWARD_DIRECTION   1u
#define ECU_CM200_ROLLING_COUNTER_MASK 0xF0u
#define ECU_CM200_CONTROL_MASK         0x0Fu

/* Sample the pedal every 2 ms and command a change at once instead of at the
 * next 10 ms cycle. The model clamp assumes a 10 ms command period, so only the
 * builds with the measured-current limiter use this. */
#ifndef ECU_PEDAL_EVENTS
#define ECU_PEDAL_EVENTS ECU_MEASURED_CURRENT_LIMITER
#endif
#if ECU_PEDAL_EVENTS && !ECU_MEASURED_CURRENT_LIMITER
#error "ECU_PEDAL_EVENTS is only reviewed for the measured-current limiter"
#endif
/* Target WCET instrumentation. The hard threshold is below the 10 ms control
 * period so a late nonzero command is converted to zero before publication. */
#define ECU_TORQUE_CLAMP_SOFT_BUDGET_US 3000u
#define ECU_TORQUE_CLAMP_HARD_BUDGET_US 8000u
#define ECU_TORQUE_CLAMP_OVERRUN_TRIP_COUNT 20u

#if (ECU_TORQUE_CLAMP_SOFT_BUDGET_US >= ECU_TORQUE_CLAMP_HARD_BUDGET_US)
#error "Torque-clamp soft WCET budget must be below the hard budget"
#endif
#if (ECU_TORQUE_CLAMP_HARD_BUDGET_US >= 10000u)
#error "Torque-clamp hard WCET budget must remain below the 100 Hz period"
#endif

#endif /* __ECU_CONFIG_H_ */
