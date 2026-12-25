#!/usr/bin/env bash
# Tests on the real FreeRTOS kernel with the board's FreeRTOSConfig.h, on an emulated
# Cortex-M7 (qemu-system-arm, machine mps2-an500). IDENTICAL COPY in DER26-AMS and
# DER26-ECU. Needs arm-none-eabi-gcc and qemu-system-arm.
#   kernel/run.sh [output directory]
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; root="$(cd "$here/../.." && pwd)"
out="$(realpath -m "${1:-$here/../build/kernel}")"; mkdir -p "$out"
K="$root/board/Middlewares/Third_Party/FreeRTOS/Source"
if [[ -d "$root/app/diagnostics" ]]; then
  board=(-DKERNEL_TEST_AMS -DAMS_BENCH_INTERRUPTS_OFF=1); own=("$root/app/diagnostics/ams_perf.c")
else
  board=(-DECU_BENCH_INTERRUPTS_OFF=1); own=("$root/drivers/task_time.c")
fi
flags=(-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -std=gnu11 -Og -g3 -Wall -Wextra -Wno-unused-parameter
  -Wno-missing-field-initializers -ffunction-sections -fdata-sections -DUSE_HAL_DRIVER -DSTM32F767xx "${board[@]}"
  -I"$here/include" -I"$here" -I"$root" -I"$root/board/Core/Inc" -I"$K/include" -I"$K/CMSIS_RTOS_V2"
  -I"$K/portable/GCC/ARM_CM7/r0p1" -I"$root/board/Drivers/CMSIS/Device/ST/STM32F7xx/Include" -I"$root/board/Drivers/CMSIS/Include"
  -I"$root/board/Drivers/STM32F7xx_HAL_Driver/Inc")
kernel=("$K"/{tasks,queue,list,timers,event_groups,stream_buffer}.c "$K/CMSIS_RTOS_V2/cmsis_os2.c")
! grep -Eq 'configSUPPORT_DYNAMIC_ALLOCATION[[:space:]]+1' "$root/board/Core/Inc/FreeRTOSConfig.h" ||
  kernel+=("$K/portable/MemMang/heap_4.c")

build() { # name, more flags and sources
  local name="$1"; shift
  arm-none-eabi-gcc "${flags[@]}" "$here/mps2_an500.c" "$@" -T "$here/mps2_an500.ld" -nostartfiles -specs=nano.specs \
    -Wl,--gc-sections -Wl,--no-warn-rwx-segments -o "$out/$name.elf"
}
run() { # name: one instruction takes 32 ns of the emulated time, so every run is the same
  (cd "$out" && timeout 120 qemu-system-arm -M mps2-an500 -nographic -monitor none -serial none -icount shift=5 \
    -semihosting-config enable=on,target=native -kernel "$1.elf")
}

build rtos_log "$here/rtos_log_kernel_test.c" "${kernel[@]}" "$K/portable/GCC/ARM_CM7/r0p1/port.c" "${own[@]}" \
  "$root"/drivers/{timeline,task_wait,lock_wait,late_timer,interrupts_off,fpu_flags}.c \
  -Wl,--wrap=vPortEnterCritical -Wl,--wrap=vPortExitCritical
run rtos_log
echo "PASS real FreeRTOS kernel on an emulated Cortex-M7"
