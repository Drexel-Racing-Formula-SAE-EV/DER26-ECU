#!/usr/bin/env bash
set -euo pipefail

required_paths=(
  "ECU/board/.cproject"
  "ECU/app/app.h"
  "ECU/app/board.h"
  "ECU/config/ecu_config.h"
  "ECU/drivers/ams_link/ams.h"
  "ECU/drivers/ams_link/ams.c"
  "ECU/drivers/ams_link/ams_power_consumer.h"
  "ECU/drivers/ams_link/ams_power_consumer.c"
  "ECU/drivers/cm200.h"
  "ECU/drivers/cm200.c"
  "ECU/logic/torque/ecu_pack_current_model.h"
  "ECU/logic/torque/ecu_pack_current_model.c"
  "ECU/logic/torque/ecu_torque_clamp.h"
  "ECU/logic/torque/ecu_torque_clamp.c"
  "ECU/logic/torque/ecu_current_residual_monitor.h"
  "ECU/logic/torque/ecu_current_residual_monitor.c"
  "docs/ECU_TORQUE_TO_PACK_CURRENT_CLAMP.md"
  "docs/ECU_CURRENT_MODEL_CERTIFICATION_CAMPAIGN.md"
  "ECU/app/tasks/canbus_task.c"
  "ECU/board/Core/Src/stm32f7xx_it.c"
  "docs/BSPD_INTERFACE_AND_TEST_PLAN.md"
  "docs/ECU_HARDWARE_BRINGUP.md"
  "docs/CM200_CAN_CONTRACT_AND_BRINGUP.md"
  "docs/ECU_AMS_CAN_CONTRACT.md"
  "docs/ECU_AMS_POWER_PROTOCOL_V2.md"
  "docs/ECU_TORQUE_REMOVAL_AND_AVAILABILITY_BUDGET.md"
  "ECU/host_tests/tools/check_residual_authority_gate.sh"
  "ECU/host_tests/tools/check_current_model_evidence_gate.sh"
  "ci/scripts/check_core_host_syntax.sh"
  "ECU/board/Core/Startup/startup_stm32f767zitx.s"
  "ECU/board/Drivers/CMSIS"
  "ECU/board/Drivers/STM32F7xx_HAL_Driver"
  "ECU/board/Middlewares/Third_Party/FreeRTOS"
  "ECU/board/STM32F767ZITX_FLASH.ld"
  "ECU/host_tests/Makefile"
  "ECU/host_tests/power/ams_power_consumer_test.c"
  "ECU/host_tests/power/ams_power_integration_test.c"
  "ECU/host_tests/power/ams_v036_golden_vector_test.c"
  "ECU/host_tests/power/ams_source_compat_test.c"
  "ECU/host_tests/power/torque_clamp_test.c"
  "ECU/host_tests/power/rev7_invariant_probe.c"
  "ECU/host_tests/power/bundle_availability_probe.c"
  "ECU/host_tests/power/current_residual_monitor_test.c"
  "ECU/host_tests/power/current_model_vector_dump.c"
  "sim/models/current_model/current_model_oracle.py"
  "sim/models/current_model/differential_check.py"
)

for path in "${required_paths[@]}"; do
  if [[ ! -e "$path" ]]; then
    echo "Missing required path: $path"
    exit 1
  fi
done

python3 Tools/settings.py check
python3 Tools/can_messages.py check

# CubeMX regeneration must not silently reintroduce an all-pass CAN filter or
# pre-start notification activation in main.c.  The driver owns acceptance
# filters/startup; app_create() owns the single checked notification activation.
if grep -q "HAL_CAN_ConfigFilter" ECU/board/Core/Src/main.c; then
  echo "main.c must not configure CAN filters; canbus_device_init() is the sole owner"
  exit 1
fi
if grep -q "HAL_CAN_ActivateNotification" ECU/board/Core/Src/main.c; then
  echo "main.c must not activate CAN notifications before driver initialization"
  exit 1
fi
notification_count=$(grep -R --include='*.c' -c "HAL_CAN_ActivateNotification" ECU/app ECU/logic ECU/drivers ECU/shared ECU/board/Core/Src ECU/board/stm32f767.c | awk -F: '{sum += $2} END {print sum + 0}')
if [[ "$notification_count" -ne 1 ]]; then
  echo "Expected exactly one checked CAN notification activation, found $notification_count"
  exit 1
fi
if ! grep -q "HAL_CAN_ActivateNotification(app.board.canbus.hcan" ECU/app/app.c; then
  echo "app_create() must own the checked post-start CAN notification activation"
  exit 1
fi

# The ECU subscribes to bxCAN TX/RX0/RX1/SCE notification classes. Keep the NVIC,
# vector handlers, and CubeMX project in sync so bus-off/error handling cannot
# become dependent on unrelated RX traffic.
for irq in CAN1_TX CAN1_RX0 CAN1_RX1 CAN1_SCE; do
  grep -q "HAL_NVIC_EnableIRQ(${irq}_IRQn)" ECU/board/Core/Src/stm32f7xx_hal_msp.c || { echo "Missing ${irq} NVIC enable"; exit 1; }
  grep -q "HAL_NVIC_DisableIRQ(${irq}_IRQn)" ECU/board/Core/Src/stm32f7xx_hal_msp.c || { echo "Missing ${irq} NVIC disable"; exit 1; }
  grep -q "void ${irq}_IRQHandler(void)" ECU/board/Core/Src/stm32f7xx_it.c || { echo "Missing ${irq} IRQ handler"; exit 1; }
done

grep -q 'NVIC.CAN1_TX_IRQn=true' ECU/board/DER26-ECU.ioc || { echo "CubeMX must enable CAN1_TX_IRQn"; exit 1; }
grep -q 'NVIC.CAN1_RX0_IRQn=true' ECU/board/DER26-ECU.ioc || { echo "CubeMX must enable CAN1_RX0_IRQn"; exit 1; }
grep -q 'NVIC.CAN1_RX1_IRQn=true' ECU/board/DER26-ECU.ioc || { echo "CubeMX must enable CAN1_RX1_IRQn"; exit 1; }
grep -q 'NVIC.CAN1_SCE_IRQn=true' ECU/board/DER26-ECU.ioc || { echo "CubeMX must enable CAN1_SCE_IRQn"; exit 1; }

for notification in CAN_IT_TX_MAILBOX_EMPTY CAN_IT_RX_FIFO0_MSG_PENDING CAN_IT_RX_FIFO0_OVERRUN CAN_IT_RX_FIFO1_MSG_PENDING CAN_IT_RX_FIFO1_OVERRUN CAN_IT_ERROR_WARNING CAN_IT_ERROR_PASSIVE CAN_IT_BUSOFF CAN_IT_LAST_ERROR_CODE CAN_IT_ERROR; do
  grep -q "$notification" ECU/app/app.c || { echo "Missing CAN notification: $notification"; exit 1; }
done

# This package is an explicit BENCH Validation target. Propulsion outputs are
# source-inhibited by ECU_BUILD_PROFILE_BENCH while sensing, CAN, logging, CLI
# and coolant-pump manual control remain available for validation.
python3 -c 'import xml.etree.ElementTree as E; E.parse("ECU/board/.cproject")'
[[ "$(grep -c 'name="BENCH Validation Debug"' ECU/board/.cproject)" -ge 1 ]] || { echo "Missing BENCH Validation Debug CubeIDE configuration"; exit 1; }
[[ "$(grep -c 'name="BENCH Validation Release"' ECU/board/.cproject)" -ge 1 ]] || { echo "Missing BENCH Validation Release CubeIDE configuration"; exit 1; }
[[ "$(grep -c 'value="ECU_BUILD_PROFILE=0"' ECU/board/.cproject)" -eq 2 ]] || { echo "Both ECU CubeIDE configurations must select BENCH"; exit 1; }
[[ "$(grep -c 'value="DER26_CAN_BITRATE_KBPS=1000"' ECU/board/.cproject)" -eq 2 ]] || { echo "Both ECU CubeIDE configurations must select 1 Mbit/s"; exit 1; }

python3 ci/scripts/check_layers.py ECU
python3 ci/scripts/check_switches.py ECU

echo "Project structure check passed."
