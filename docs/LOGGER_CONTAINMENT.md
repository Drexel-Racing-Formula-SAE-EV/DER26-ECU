# A crash of the SD logger stops only the logger

Bench only and off by default: build with `ECU_LOGGER_CONTAINED=1`. The driving builds and
`ECU_CRASH_DUMP=1` refuse it. Without the option nothing changes: not the kernel port, not
the linker script, not a task.

```bash
ECU_LOGGER_CONTAINED=1 bash ci/stm32/build_release.sh wheels-up-60s
```

## What is different in this build

| | Normal build | `ECU_LOGGER_CONTAINED=1` |
|---|---|---|
| Kernel port | `ARM_CM7/r0p1` | `ARM_CM4_MPU` with `mpu_wrappers_v2.c`, 8 regions |
| Logger task | like all others | without privileges |
| All other tasks | no protection | as before (`portPRIVILEGE_BIT`) |
| Kernel functions | partly in the fast ITCM | all in flash, in their own 32 KB |
| What the logger needs from the car | the logger collects it | the "Log feed" task collects it, same priority, every 20 ms |
| Stack check of the other tasks | in the kernel | the same check in `FreeRTOSConfig.h`; the kernel's is compiled out in this port |
| Math-error flags per task (`0x6F2`) | yes | no, the registers are not on the stack |

## What the logger may use

| Region | What | Logger |
|---:|---|---|
| 0 | all 512 KB of RAM | read |
| 1 | registers of SPI6 (SD card) | read, write |
| 2 | registers of port G (chip select PG8) | read, write |
| 3 | its own 16 KB: stack, `g_logger`, FatFs, SD driver | read, write |
| 4 | fast code in the ITCM, without its first 2 KB | read, run; read-only for every task |
| 5 | flash | read, run; read-only for every task |
| 6, 7 | code and data of the kernel | nothing |

Everything else is a memory fault: other registers, address 0, the outputs `Firmware_OK`
and `MTR_EN`. The linker script is made from the normal one by
`ci/stm32/logger_contained_ld.py`.

What other tasks read of the logger's memory cannot hurt them after a crash: whether it
logs, its place in the raw ring (only compared, never used as an address), and its counters
for the dashboard, `0x6F0` and the command line.

**Kernel access list.** It is on (`configENABLE_ACCESS_CONTROL_LIST 1`), with room for 8
objects. The number used is 1: the logger itself. The logger needs no queue, mutex,
semaphore or notification, so there are no `vGrantAccessTo...` calls and nothing to give
again after a restart. It asks the kernel only to wait (`vTaskDelay`). Only the files that
run as the logger go through the wrappers (`LOGGER_KERNEL_CALLS`), so no other task,
mutex or queue is in the kernel's list at all.

## After a crash

1. The fault handler writes down task, address and PC, and parks the task. It makes no
   kernel call.
2. The error task deletes it in its next cycle.
3. After 100 ms the error task has it started again, with empty memory and a new session.
   The "Log feed" task does the work, because filling the memory takes longer than the
   pedal task should wait.
4. After the third restart one more crash leaves it off until the next start of the ECU.

Bit 4 of byte 3 of `0x6F0` is set, the event `LOGGER_CRASH` with the PC goes into the next
session, and `log status` shows PC, address and fault bits. The car keeps driving. A fault
of another task, in an interrupt or inside a kernel call does what it does without this
option: the record, the safe outputs and the restart.

## On the bench

This build has the command `log crash write|fwok|mtren|stack|suspend|delete|hang`. The logger
does it in the middle of its next write to the card. It is refused while the car is ready to
drive. `suspend` tries to suspend the pedal task and to take the ADC mutex: both are refused
and there is no crash. `hang` is an endless loop, not a crash. After each of the others `log status` shows the crash, and about 2 s
later a new session. The fourth crash leaves the logger off until the next start.

A logger that hangs instead of crashing is stopped as described in [SIDE_TASKS.md](SIDE_TASKS.md).

## Test

`make -C ECU/host_tests kernel-test` runs the real logger, FatFs and SD driver on the real
kernel in an emulated Cortex-M7, with tasks at the priority and period of the pedal, CAN
and error tasks: bad write, write to `Firmware_OK` and `MTR_EN`, stack overflow, write to a
kernel structure, each in the middle of a card write; suspend and delete a safety task,
take its lock; a fault of another task, in an interrupt and inside a kernel call; 20
restarts for the kernel's pool. It also prints the cost of a task switch on both ports.
The emulator counts instructions; the time on the ECU has to be measured on the bench with
the timing log ([TIMING_LOG.md](TIMING_LOG.md)).
