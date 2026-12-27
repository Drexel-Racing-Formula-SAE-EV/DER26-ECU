# Timing log of the ECU and the AMS

What the scheduler does, for the log only: nothing here acts on the car.

## Every second in the raw log

`decode_can_log.py CAN###.BIN` (add `--plot` for a chart) reads it. The AMS sends the same as `0x6CA`, each value about every 1.6 s; the ECU's own is `0x6F4` and never on the bus.

- **Tasks:** cycles that came late, periods skipped because of that, and the most processor time of one cycle. Load, longest run and free stack are in `0x6C8` and `0x6F2`.
- **Interrupts:** load, longest one, number per second.
- **Mutexes:** longest wait, who waited, who had it, number of waits and time-outs.
- **Queues:** most ever used, size, lost. On the ECU `can_receive` holds the messages between the receive interrupt and the task that reads them. Its first 48 places take any message, the last 16 only those the car needs.

A task that ran late starts its next cycle at the next multiple of its period. Before, it started at once. The pedal, CAN, cell chip, estimator and logger tasks wait in their own way as before and only count. The command line sleeps until a typed line wakes it, so it is never late.

Does every task still fit its period if everything takes its longest time at once?

```bash
python Tools/logs/response_time.py CAN012.BIN
```

It ends with an error if one does not.

## Timeline

Both boards always record the last 2,048 task switches, interrupts and events, about a quarter of a second, in RAM that a reset does not clear. It is kept when

- the ECU cuts the torque while the car is ready to drive,
- BMS_OK drops (AMS),
- the board crashes, or its watchdog is not fed.

The ECU saves it as `TL###_nn.BIN` with the number of the session, at most 10 per session, and adds a `TIMELINE` row to `EVT###.CSV`. The AMS writes it to its flash: after a crash at the next start, after BMS_OK dropped within some seconds while it stays low. Read that with ST-LINK:

```bash
STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -u 0x08180000 0x40000 ams_flash.bin
```

Then, for either file:

```bash
python Tools/logs/timeline.py TL012_00.BIN
```

and open the `.json` in <https://ui.perfetto.dev>: one row per task and interrupt, events across all rows. `waited_us` is how long a task was ready before it ran.

The AMS has 15 places. A start that finds all of them full erases them first, which takes up to a few seconds.

## A task that hangs

`ECU_CRASH` and `AMS_CRASH` rows of a watchdog reset have the code position of the late task in `pc`, and what it waited for in `detail`. Look `detail` up in the `.elf`:

```bash
arm-none-eabi-gdb -batch -ex "info symbol 0x20003F3C" DER26-ECU.elf
```

Inside a mutex or queue: it waited for that. `xDelayedTaskList1` or `2`: it slept. `xSuspendedTaskList`: it waited for a notification. `pxReadyTasksLists`: it ran, or a task above it did not stop.

## Longest time with interrupts off (bench only)

```bash
ECU_BENCH_INTERRUPTS_OFF=1 bash ci/stm32/build_release.sh wheels-up-60s OUT
AMS_BENCH_INTERRUPTS_OFF=1 bash ci/stm32/build_release.sh wheels-up-60s OUT
```

adds the longest critical section and the code address where it began (`arm-none-eabi-addr2line -fe DER26-ECU.elf ADDRESS`). Not seen are critical sections inside an interrupt and the few places that switch all interrupts off. A driving build refuses the option.
