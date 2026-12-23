# DER26-ECU wheels-up 60S changes, 2026-12-13

Base: ebf3cce plus its local changes.

## Build (wheels-up characterization)
From this folder, with arm-none-eabi-gcc on PATH and the tree committed:

    ECU_BUILD_PROFILE=wheels-up-60s ECU_WHEELS_UP_CHARACTERIZATION=1 \
    ECU_BSPD_INTERFACE_3V3_VALIDATED=1 ECU_CM200_CAN_CONTRACT_VALIDATED=1 \
    ECU_AMS_POWER_CLAMP_VALIDATED=1 ECU_PINMAP_VALIDATED=1 \
    ECU_APPS_CALIBRATION_VALIDATED=1 ECU_BSE_CALIBRATION_VALIDATED=1 \
    ECU_DISCRETE_INPUTS_VALIDATED=1 ECU_COOLING_VALIDATED=1 \
    ECU_RTOS_MEMORY_VALIDATED=1 ECU_WCET_VALIDATED=1 ECU_WATCHDOG_VALIDATED=1 \
    ECU_SAFE_OUTPUTS_VALIDATED=1 ECU_AMS_PROTOCOL_VALIDATED=1 \
    ECU_CAN_LOAD_VALIDATED=1 bash ci/stm32/build_ecu_headless_gcc.sh

## Changes
- Characterization build (`wheels-up-60s-char`): measured-current limiter
  replaces the model clamp/residual monitor. 150 Nm ceiling, motoring only,
  limit min(50 A, AMS DCL), back-off from 80 %, latched zero-torque trip on
  overcurrent or stale current with torque active (ECU reset clears). Cannot claim
  current-model/residual evidence. SD logger autostarts.
- Coolant: no thermistors/pressure/flow supervision on wheels-up-60s; pump locked
  at full speed.
- Build script accepts the characterization, AMS-protocol and CAN-load inputs.

- APPS PROVISIONAL calibration (Core/Inc/board.h): released anchors from the
  measured released counts (APPS1 3918, APPS2 3303) minus a 5 % dead zone; full
  points assume the old spans (700 / 1100 counts) and decreasing counts with
  travel. Per-sensor fault windows APPS1 3033..4040, APPS2 1998..3453 (replace
  the shared 100..3000). Wrong direction gives 0 %; open/short/mismatched span
  gives an APPS fault (zero torque). Verify with a full-pedal `apps` reading and
  replace before driving.

## New CLI (115200 8N1)
- `rtd`: RTD state, TSAL/button/brake/MTR_OK, every RTD fault, and what is blocking.
- `char`: limiter torque limit, commanded/requested torque, measured current and
  age, effective current limit (50 A / DCL), back-off point, trip state/reason/counts.
- `ams why`: BMS_OK readiness checklist decoded from existing AMS CAN frames
  (voltage/cells, temps, current, DHAB record applied, ADBMS, IMD, faults, watchdog,
  SoP/DCL). No AMS change, no new CAN traffic.
- `apps`, `apps reset`: raw pedal counts, percents and sweep min/max for APPS
  calibration (constants in Core/Inc/board.h; `_0` = FULL pedal, `_100` = released).

## Wheels-up session order
1. `ams why` until no FAIL and BMS_OK high.
2. `status` / `sd`: Firmware_OK high, shutdown inputs clear.
3. Activate TS (hardware precharge/AIRs). `rtd` until "ready to drive".
4. `char` during pulls; `log status` to confirm logging.

## Tests (host)
make drivers ams-why-decode characterization-limiter task-contract-gate
fault-path-gate host-test-manifest-gate; ci/scripts/check_can_v4_contract.py.
Not done: ARM link, flash, bench or vehicle run.
