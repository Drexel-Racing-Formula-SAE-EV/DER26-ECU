#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
set -euo pipefail
ROOT="${1:-ECU}"
APPS="$ROOT/app/tasks/apps_task.c"
CAN="$ROOT/app/tasks/canbus_task.c"
ERROR_TASK="$ROOT/app/tasks/error_task.c"
TABLE="$ROOT/logic/faults/ecu_fault_table.h"

grep -Eq '^F\(PACK_CURRENT, +CUT, .* SOFT\)' "$TABLE"
grep -q 'FLAG(PACK_CURRENT, d->current_model_residual_fault)' "$ROOT/app/fault_flags.h"
grep -q 'ecu_fault_flags(data, ECU_FAULTS_CUT_TORQUE)' "$APPS"
grep -q 'ecu_fault_flags(data, ECU_FAULTS_CUT_TORQUE)' "$CAN"
grep -q 'ECU_CLAMP_REASON_CURRENT_MODEL_RESIDUAL' "$APPS"
grep -q 'ECU_CLAMP_REASON_CURRENT_MODEL_RESIDUAL' "$CAN"
grep -q 'ecu_fault_flags(data, ECU_FAULTS_SOFT)' "$ERROR_TASK"

echo "PASS residual fault removes torque authority and has an explicit commit reason"
