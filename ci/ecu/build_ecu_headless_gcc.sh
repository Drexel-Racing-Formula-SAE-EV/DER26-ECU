#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
FW_DIR="$ROOT_DIR/ECU"
BUILD_DIR="$FW_DIR/build"
# A setting out of range, a broken rule or an old header stops the build here.
python3 "$ROOT_DIR/Tools/settings.py" check
ECU_BUILD_PROFILE="${ECU_BUILD_PROFILE:-0}"
ECU_WHEELS_UP_60S=0
if [[ "$ECU_BUILD_PROFILE" == wheels-up-60s ]]; then
  [[ "${ECU_AMS_SEGMENT_COUNT:-4}" == 4 ]] || { echo "Wheels-up requires four SMBs" >&2; exit 2; }
  ECU_BUILD_PROFILE=1
  ECU_WHEELS_UP_60S=1
  ECU_AMS_SEGMENT_COUNT=4
fi
ECU_DRIVE_60S=0
if [[ "$ECU_BUILD_PROFILE" == drive-60s ]]; then
  [[ "${ECU_AMS_SEGMENT_COUNT:-4}" == 4 ]] || { echo "The 60S pack has four SMBs" >&2; exit 2; }
  ECU_BUILD_PROFILE=1
  ECU_DRIVE_60S=1
  ECU_AMS_SEGMENT_COUNT=4
fi
ECU_AMS_SEGMENT_COUNT="${ECU_AMS_SEGMENT_COUNT:-5}"
ECU_BSPD_INTERFACE_3V3_VALIDATED="${ECU_BSPD_INTERFACE_3V3_VALIDATED:-0}"
ECU_CM200_CAN_CONTRACT_VALIDATED="${ECU_CM200_CAN_CONTRACT_VALIDATED:-0}"
ECU_AMS_POWER_CLAMP_VALIDATED="${ECU_AMS_POWER_CLAMP_VALIDATED:-0}"
# Wheels-up characterization: measured-current limiter instead of the model
# clamp. Produces the data for the pack-current calibration artifact.
ECU_WHEELS_UP_CHARACTERIZATION="${ECU_WHEELS_UP_CHARACTERIZATION:-0}"
case "$ECU_WHEELS_UP_CHARACTERIZATION" in
  0) ;;
  1)
    [[ "$ECU_WHEELS_UP_60S" == 1 ]] || { echo "ECU_WHEELS_UP_CHARACTERIZATION requires wheels-up-60s" >&2; exit 2; }
    for claim in ECU_CURRENT_MODEL_VALIDATED ECU_CURRENT_RESIDUAL_VALIDATED; do
      if [[ -v "$claim" && "${!claim}" != 0 ]]; then
        echo "$claim cannot be claimed by a characterization build" >&2; exit 2
      fi
    done
    ;;
  *) echo "ECU_WHEELS_UP_CHARACTERIZATION must be 0 or 1" >&2; exit 2 ;;
esac

if [[ "$ECU_BUILD_PROFILE" != "0" && "$ECU_BUILD_PROFILE" != "1" ]]; then
  echo "ECU_BUILD_PROFILE must be 0 (bench), 1 (vehicle), wheels-up-60s or drive-60s"
  exit 1
fi
# Accept explicit operator reports for this target only. Do not infer CAN
# or cooling qualification, or manufacture the runtime calibration artifact.
wheel_inputs=()
for name in ECU_PINMAP_VALIDATED ECU_APPS_CALIBRATION_VALIDATED \
    ECU_BSE_CALIBRATION_VALIDATED ECU_DISCRETE_INPUTS_VALIDATED ECU_COOLING_VALIDATED \
    ECU_CURRENT_MODEL_VALIDATED ECU_CURRENT_RESIDUAL_VALIDATED ECU_CURRENT_LIMITER_VALIDATED \
    ECU_INVERTER_RESTART_VALIDATED \
    ECU_RTOS_MEMORY_VALIDATED ECU_WCET_VALIDATED ECU_WATCHDOG_VALIDATED \
    ECU_SAFE_OUTPUTS_VALIDATED ECU_AMS_PROTOCOL_VALIDATED ECU_CAN_LOAD_VALIDATED \
    ECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A \
    ECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A; do
  [[ -v "$name" ]] || continue
  if [[ "$ECU_WHEELS_UP_60S" != 1 && "$ECU_DRIVE_60S" != 1 ]]; then
    echo "$name is only accepted for wheels-up-60s and drive-60s" >&2
    exit 2
  fi
  value="${!name}"
  if [[ "$name" == *_0P1A ]]; then
    if [[ ! "$value" =~ ^[1-9][0-9]{0,9}$ ]] || (( value > 4294967295 )); then
      echo "$name requires a positive uint32 in tenths of an ampere" >&2
      exit 2
    fi
  elif [[ ! "$value" =~ ^[01]$ ]]; then
    echo "$name must be 0 or 1" >&2
    exit 2
  fi
  wheel_inputs+=("-D$name=$value")
done
case "$ECU_AMS_SEGMENT_COUNT" in
  4)
    if [[ "$ECU_WHEELS_UP_60S" == 1 ]]; then
      output_root="$FW_DIR/build/wheels-up-60s"
    elif [[ "$ECU_DRIVE_60S" == 1 ]]; then
      output_root="$FW_DIR/build/drive-60s"
    else
      [[ "$ECU_BUILD_PROFILE" == 0 ]] || { echo "4 SMBs require ECU bench profile 0" >&2; exit 1; }
      output_root="$FW_DIR/build/bench-60s"
    fi
    mkdir -p "$output_root"
    BUILD_DIR="$(mktemp -d "$output_root/1m.XXXXXX")"
    ;;
  5) ;;
  *) echo "ECU_AMS_SEGMENT_COUNT must be 4 or 5" >&2; exit 1 ;;
esac
for value_name in ECU_BSPD_INTERFACE_3V3_VALIDATED ECU_CM200_CAN_CONTRACT_VALIDATED ECU_AMS_POWER_CLAMP_VALIDATED; do
  value="${!value_name}"
  if [[ "$value" != "0" && "$value" != "1" ]]; then
    echo "$value_name must be 0 or 1"
    exit 1
  fi
done

if [[ "$ECU_AMS_SEGMENT_COUNT" == 5 ]]; then
  mkdir -p "$BUILD_DIR"
  find "$BUILD_DIR" -maxdepth 1 -type f -delete # the folders of the other builds stay
fi
echo "Build artifacts: $BUILD_DIR"

# USB bootloader layout: application at 0x08020200, updated by Tools/flash/derflash.py.
ECU_USB_BOOT="${ECU_USB_BOOT:-0}"
boot_flags=()
case "$ECU_USB_BOOT" in
  0) linker_script="$FW_DIR/board/STM32F767ZITX_FLASH.ld" ;;
  1) linker_script="$FW_DIR/board/STM32F767ZITX_FLASH_BOOT.ld"
     boot_flags=(-DECU_USB_BOOT=1 -DFAST_CODE_ITCM -DUSER_VECT_TAB_ADDRESS -DVECT_TAB_OFFSET=0x20200U) ;;
  *) echo "ECU_USB_BOOT must be 0 or 1" >&2; exit 2 ;;
esac

# -O2 by default; ECU_OPT=0 for stepping through code. Floating-point results stay
# those of the unoptimized build (no fused multiply-add).
ECU_OPT="${ECU_OPT:-2}"
[[ "$ECU_OPT" =~ ^[0-3sg]$ ]] || { echo "ECU_OPT must be 0, 1, 2, 3, s or g" >&2; exit 2; }

CFLAGS=(
  -mcpu=cortex-m7
  -mthumb
  -mfpu=fpv5-d16
  -mfloat-abi=hard
  -std=gnu11
  "-O$ECU_OPT"
  -ffp-contract=off
  -fno-strict-aliasing
  -g3
  -ffunction-sections
  -fdata-sections
  -Wall
  -Wextra
  -Wno-unused-parameter
  -Wno-missing-field-initializers
  -Werror=implicit-function-declaration
  -Werror=int-conversion
  -DDEBUG
  -DUSE_HAL_DRIVER
  -DSTM32F767xx
  "-DECU_PEDAL_SQUARED=${ECU_PEDAL_SQUARED:-0}"
  "-DECU_PI_BROADCAST=${ECU_PI_BROADCAST:-0}" # the ECU's own values on CAN, for a logger
  "-DECU_FIRMWARE_COMMIT=0x$(git -C "$ROOT_DIR" rev-parse --short=8 HEAD 2>/dev/null | cut -c1-8 || echo 0)u"
  "-DECU_BUILD_PROFILE=${ECU_BUILD_PROFILE}"
  "-DECU_WHEELS_UP_60S=${ECU_WHEELS_UP_60S}"
  "-DECU_DRIVE_60S=${ECU_DRIVE_60S}"
  "-DECU_TEST_RELAXED=${ECU_TEST_RELAXED:-0}"
  "-DECU_CRASH_DUMP=${ECU_CRASH_DUMP:-0}" # bench only: memory at a crash to the SD card
  "-DECU_LOGGER_CONTAINED=${ECU_LOGGER_CONTAINED:-0}" # bench only: app/logging/logger_guard.h
  "-DDER_BENCH_HOLDS=${DER_BENCH_HOLDS:-0}" # bench only: `der hold`, shared/values/values.h
  "-DECU_BENCH_INTERRUPTS_OFF=${ECU_BENCH_INTERRUPTS_OFF:-0}" # bench only: longest critical section
  "-DECU_AMS_SEGMENT_COUNT=${ECU_AMS_SEGMENT_COUNT}"
  "-DECU_BSPD_INTERFACE_3V3_VALIDATED=${ECU_BSPD_INTERFACE_3V3_VALIDATED}"
  "-DECU_CM200_CAN_CONTRACT_VALIDATED=${ECU_CM200_CAN_CONTRACT_VALIDATED}"
  "-DECU_AMS_POWER_CLAMP_VALIDATED=${ECU_AMS_POWER_CLAMP_VALIDATED}"
  "-DECU_WHEELS_UP_CHARACTERIZATION=${ECU_WHEELS_UP_CHARACTERIZATION}"
  "${wheel_inputs[@]}"
  "${boot_flags[@]}"
)

if [[ "$ECU_DRIVE_60S" == 1 ]]; then
  printf '%s\n' "${CFLAGS[@]}" > "$BUILD_DIR/BUILD_FLAGS.txt"
  # ecu_config.h refuses the build too; this names everything at once.
  missing=()
  for name in ECU_BSPD_INTERFACE_3V3_VALIDATED ECU_CM200_CAN_CONTRACT_VALIDATED \
      ECU_AMS_POWER_CLAMP_VALIDATED ECU_PINMAP_VALIDATED ECU_APPS_CALIBRATION_VALIDATED \
      ECU_BSE_CALIBRATION_VALIDATED ECU_DISCRETE_INPUTS_VALIDATED ECU_AMS_PROTOCOL_VALIDATED \
      ECU_CURRENT_LIMITER_VALIDATED ECU_INVERTER_RESTART_VALIDATED ECU_COOLING_VALIDATED ECU_RTOS_MEMORY_VALIDATED \
      ECU_WCET_VALIDATED ECU_CAN_LOAD_VALIDATED ECU_WATCHDOG_VALIDATED \
      ECU_SAFE_OUTPUTS_VALIDATED; do
    [[ "${!name:-0}" == 1 ]] || missing+=("$name")
  done
  if (( ${#missing[@]} )); then
    echo "The driving build is locked. Still to prove on the car:" >&2
    printf '  %s\n' "${missing[@]}" >&2
    exit 1
  fi
fi

if [[ "$ECU_WHEELS_UP_60S" == 1 ]]; then
  # Preserve the attempted configuration even if a release check fails.
  printf '%s\n' "${CFLAGS[@]}" > "$BUILD_DIR/BUILD_FLAGS.txt"
  # Surface a runtime blocker even when compilation stops in ecu_config.h.
  # This diagnostic never qualifies an artifact or changes the torque policy.
  if grep -Eq '\.evidence_valid[[:space:]]*=[[:space:]]*false|\.crc32[[:space:]]*=[[:space:]]*0u?,' \
      "$FW_DIR/logic/torque/ecu_pack_current_calibration.c"; then
    if [[ "$ECU_WHEELS_UP_CHARACTERIZATION" == 1 ]]; then
      echo "NOTE: characterization build. Model clamp replaced by the measured-current limiter (50 A / AMS DCL, motoring only). Not a drive release." >&2
    else
      echo "WARNING: ECU pack-current calibration is a placeholder. DHAB sensor calibration alone cannot qualify the torque clamp." >&2
    fi
  fi
fi

INCLUDES=(
  -I"$FW_DIR"
  -I"$FW_DIR/board/Core/Inc"
  -I"$FW_DIR/board/Drivers/STM32F7xx_HAL_Driver/Inc"
  -I"$FW_DIR/board/Drivers/STM32F7xx_HAL_Driver/Inc/Legacy"
  -I"$FW_DIR/board/Drivers/CMSIS/Device/ST/STM32F7xx/Include"
  -I"$FW_DIR/board/Drivers/CMSIS/Include"
  -I"$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/include"
  -I"$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2"
  -I"$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1"
  -I"$FW_DIR/board/FATFS/App"
  -I"$FW_DIR/board/FATFS/Target"
  -I"$FW_DIR/board/Middlewares/Third_Party/FatFs/src"
  -I"$FW_DIR/board/Middlewares/Third_Party/CmBacktrace"
  -I"$FW_DIR/board/Middlewares/Third_Party/CrashCatcher"
)

SOURCES=()
while IFS= read -r src; do SOURCES+=("$src"); done < <(find "$FW_DIR"/{app,logic,drivers,config,shared,board/Core/Src} "$FW_DIR"/board/*.c -name "*.c" ! -name "boot_*.c" -print | sort)
while IFS= read -r src; do SOURCES+=("$src"); done < <(find "$FW_DIR/board/Drivers/STM32F7xx_HAL_Driver/Src" -name "*.c" -print | sort)
while IFS= read -r src; do SOURCES+=("$src"); done < <(find "$FW_DIR/board/FATFS" -name "*.c" -print | sort)
while IFS= read -r src; do SOURCES+=("$src"); done < <(find "$FW_DIR/board/Middlewares/Third_Party/FatFs/src" -name "*.c" -print | sort)

SOURCES+=("$FW_DIR/board/Middlewares/Third_Party/CmBacktrace/cm_backtrace.c")
[[ "${ECU_CRASH_DUMP:-0}" != 1 ]] || SOURCES+=("$FW_DIR/board/Middlewares/Third_Party/CrashCatcher/CrashCatcher.c")

FREERTOS_SOURCES=(
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/croutine.c"
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/event_groups.c"
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/list.c"
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/queue.c"
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c"
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/tasks.c"
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/timers.c"
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c"
  "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1/port.c"
)

if [[ "${ECU_LOGGER_CONTAINED:-0}" == 1 ]]; then
  # The kernel port with memory protection instead of the normal one.
  P="$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/portable"
  FREERTOS_SOURCES=("${FREERTOS_SOURCES[@]/%GCC\/ARM_CM7\/r0p1\/port.c/GCC/ARM_CM4_MPU/port.c}"
    "$P/GCC/ARM_CM4_MPU/mpu_wrappers_v2_asm.c" "$P/Common/mpu_wrappers_v2.c")
  INCLUDES=("${INCLUDES[@]/ARM_CM7\/r0p1/ARM_CM4_MPU}")
  python3 "$ROOT_DIR/ci/ecu/logger_contained_ld.py" "$linker_script" "$BUILD_DIR/logger_contained.ld"
  linker_script="$BUILD_DIR/logger_contained.ld"
fi

FREERTOS_CONFIG="$FW_DIR/board/Core/Inc/FreeRTOSConfig.h"
if grep -Eq '^[[:space:]]*#define[[:space:]]+configSUPPORT_DYNAMIC_ALLOCATION[[:space:]]+1([[:space:]]|$)' \
    "$FREERTOS_CONFIG"; then
  FREERTOS_SOURCES+=(
    "$FW_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c"
  )
elif grep -Eq '^[[:space:]]*#define[[:space:]]+configSUPPORT_DYNAMIC_ALLOCATION[[:space:]]+0([[:space:]]|$)' \
    "$FREERTOS_CONFIG"; then
  echo "FreeRTOS static-only build: heap_4.c excluded."
else
  echo "Unable to resolve configSUPPORT_DYNAMIC_ALLOCATION in $FREERTOS_CONFIG"
  exit 1
fi

for src in "${FREERTOS_SOURCES[@]}"; do
  if [[ -f "$src" ]]; then
    SOURCES+=("$src")
  else
    echo "Missing expected FreeRTOS source: $src"
    exit 1
  fi
done

OBJECTS=()
echo "Compiling ${#SOURCES[@]} C files (ECU profile ${ECU_BUILD_PROFILE})..."
for src in "${SOURCES[@]}"; do
  rel="${src#$FW_DIR/}"
  obj="$BUILD_DIR/${rel//\//_}.o"
  quiet=(); [[ "$src" != */CmBacktrace/* && "$src" != */CrashCatcher/* ]] || quiet=(-w) # unchanged library file
  # What runs as the contained logger calls the kernel through its wrappers.
  own=(); [[ "$src" != */app/logging/ecu_data_logger.c && "$src" != */drivers/storage/sdcard_service.c ]] || own=(-DLOGGER_KERNEL_CALLS)
  arm-none-eabi-gcc "${CFLAGS[@]}" "${quiet[@]}" "${own[@]}" "${INCLUDES[@]}" -c "$src" -o "$obj"
  OBJECTS+=("$obj")
done

STARTUP="$FW_DIR/board/Core/Startup/startup_stm32f767zitx.s"
STARTUP_OBJ="$BUILD_DIR/startup_stm32f767zitx.o"
arm-none-eabi-gcc "${CFLAGS[@]}" "${INCLUDES[@]}" -x assembler-with-cpp -c "$STARTUP" -o "$STARTUP_OBJ"
OBJECTS+=("$STARTUP_OBJ")

LDFLAGS=(
  -mcpu=cortex-m7
  -mthumb
  -mfpu=fpv5-d16
  -mfloat-abi=hard
  -T"$linker_script"
  -Wl,-Map="$BUILD_DIR/DER26-ECU.map"
  -Wl,--gc-sections
  -specs=nano.specs
  -u _printf_float
  -specs=nosys.specs
  -lc
  -lm
  -lnosys
)

[[ "${ECU_BENCH_INTERRUPTS_OFF:-0}" != 1 ]] || LDFLAGS+=(-Wl,--wrap=vPortEnterCritical -Wl,--wrap=vPortExitCritical)

echo "Linking DER26-ECU.elf..."
arm-none-eabi-gcc "${OBJECTS[@]}" "${LDFLAGS[@]}" -o "$BUILD_DIR/DER26-ECU.elf"
arm-none-eabi-size "$BUILD_DIR/DER26-ECU.elf"
arm-none-eabi-objcopy -O binary --gap-fill 0xFF -R .dfu_header "$BUILD_DIR/DER26-ECU.elf" "$BUILD_DIR/DER26-ECU.bin"
if [[ "$ECU_USB_BOOT" == 1 ]]; then
  bash "$ROOT_DIR/ci/ecu/build_ecu_bootloader.sh" "$BUILD_DIR"
  python3 "$ROOT_DIR/Tools/flash/dfu_pack.py" --board ecu --app "$BUILD_DIR/DER26-ECU.bin" --elf "$BUILD_DIR/DER26-ECU.elf" \
    --boot "$BUILD_DIR/ECU-bootloader.bin" --out "$BUILD_DIR" \
    --cells "$((ECU_AMS_SEGMENT_COUNT * 15))" --profile "$ECU_BUILD_PROFILE" \
    --version "$(git -C "$ROOT_DIR" rev-parse --short=10 HEAD 2>/dev/null || echo nogit) $([[ "$ECU_WHEELS_UP_60S" == 1 ]] && echo wheels-up-60s || { [[ "$ECU_DRIVE_60S" == 1 ]] && echo drive-60s || echo "profile$ECU_BUILD_PROFILE"; })"
fi
arm-none-eabi-objcopy -O ihex "$BUILD_DIR/DER26-ECU.elf" "$BUILD_DIR/DER26-ECU.hex"
arm-none-eabi-objdump -h -S "$BUILD_DIR/DER26-ECU.elf" > "$BUILD_DIR/DER26-ECU.list"

echo "Headless STM32 ARM-GCC build complete."
