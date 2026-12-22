#!/usr/bin/env bash
# Build and run the ECU rig: rig/build.sh [ECU root] [output]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; root="$(realpath "${1:-$here/../..}")"; out="${2:-$here/../build/ecu_rig}"; mkdir -p "$(dirname "$out")"
C="$root/Core"; D="-DECU_HOST_TEST=1 -DECU_BUILD_PROFILE=1 -DECU_WHEELS_UP_60S=1 -DECU_AMS_SEGMENT_COUNT=4 -DECU_WHEELS_UP_CHARACTERIZATION=1"
for f in BSPD_INTERFACE_3V3 CM200_CAN_CONTRACT AMS_POWER_CLAMP PINMAP APPS_CALIBRATION BSE_CALIBRATION DISCRETE_INPUTS COOLING RTOS_MEMORY WCET WATCHDOG SAFE_OUTPUTS AMS_PROTOCOL CAN_LOAD; do D="$D -DECU_${f}_VALIDATED=1"; done
gcc -std=gnu11 -g -O2 -w $D -I"$here/include" -iquote "$here/include" -I"$C/Inc" -I"$C/Inc/ext_drivers" -I"$C/Inc/power" -I"$here/../include" \
  "$here/ecu_rig.c" $C/Src/tasks/{error,rtd,canbus,bse,apps,bppc}_task.c $C/Src/ecu_pedal_event.c $C/Src/power/*.c \
  $C/Src/ext_drivers/{ams,ams_power_consumer,cm200,ecu_safety,canbus,poten,map,pressure_sensor}.c -lm -o "$out"
