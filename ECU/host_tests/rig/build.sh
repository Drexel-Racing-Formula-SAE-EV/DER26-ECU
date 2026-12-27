#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# RIG_BUILD=drive builds the 60S driving profile instead of wheels-up.
# RIG_BUILD=model builds the 75S vehicle profile, whose battery step is the current model, with
# the calibration of power/torque_clamp_test.c. The real one doesn't exist yet.
# RIG_RELAXED=1 builds the test version, docs/ecu/TEST_RELAXED.md.
# Build the ECU rig, or a test on top of it: rig/build.sh [ECU root] [output] [source]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; root="$(realpath "${1:-$here/../..}")"; out="${2:-$here/../build/ecu_rig}"; mkdir -p "$(dirname "$out")"
car="-DECU_WHEELS_UP_60S=1 -DECU_WHEELS_UP_CHARACTERIZATION=1"; [[ "${RIG_BUILD:-}" != drive ]] || car="-DECU_DRIVE_60S=1 -DECU_CURRENT_LIMITER_VALIDATED=1 -DECU_INVERTER_RESTART_VALIDATED=1"
segments=4; extra=(); [[ "${RIG_BUILD:-}" != model ]] || { segments=5; extra=("$here/model_calibration.c")
  car="-DRIG_MODEL -DECU_CURRENT_MODEL_VALIDATED=1 -DECU_CURRENT_RESIDUAL_VALIDATED=1 -DECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A=100u -DECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A=100u"; }
D="-DCHIP_SUPPLY_HOST_TEST -DECU_HOST_TEST=1 -DECU_BUILD_PROFILE=1 -DECU_AMS_SEGMENT_COUNT=$segments $car"
[[ "${RIG_RELAXED:-0}" != 1 ]] || D="$D -DECU_TEST_RELAXED=1"
# RIG_BROADCAST=1 builds with ECU_PI_BROADCAST, the values for a logger on the bus.
[[ "${RIG_BROADCAST:-0}" != 1 ]] || { D="$D -DECU_PI_BROADCAST=1"; extra+=("$root/app/can/ecu_broadcast.c"); }
[[ ! -f "$root/app/values_table.c" ]] || extra+=("$root/app/values_table.c" "$root/shared/values/values.c")  # not in versions before it
for f in BSPD_INTERFACE_3V3 CM200_CAN_CONTRACT AMS_POWER_CLAMP PINMAP APPS_CALIBRATION BSE_CALIBRATION DISCRETE_INPUTS COOLING RTOS_MEMORY WCET WATCHDOG SAFE_OUTPUTS AMS_PROTOCOL CAN_LOAD; do D="$D -DECU_${f}_VALIDATED=1"; done
diag="$(ls "$root"/{shared/diag,drivers}/{chip_supply,task_wait}.c "$root"/shared/log/*.c 2>/dev/null || true)"  # older versions have them in drivers/ and logic/
gcc -std=gnu11 -g -O2 -w $D -I"$here/include" -iquote "$here/include" -I"$root" -I"$root/board/Core/Inc" -I"$here/../include" -I"$root/board/FATFS/Target" -I"$root/board/FATFS/App" -I"$root/board/Middlewares/Third_Party/FatFs/src" \
  "$here/${3:-ecu_rig.c}" "${extra[@]}" "$root"/app/tasks/{error,rtd,canbus,bse,apps,bppc}_task.c "$root"/app/tasks/side_task_guard.c "$root"/app/logging/ecu_event_log.c "$root"/logic/{pedals,torque,faults}/*.c \
  "$root"/drivers/{canbus,cm200}.c $diag "$here/../support/rtos_log_stub.c" "$root"/drivers/ams_link/*.c "$root"/drivers/sensors/{poten,map,pressure_sensor}.c -lm -o "$out"
