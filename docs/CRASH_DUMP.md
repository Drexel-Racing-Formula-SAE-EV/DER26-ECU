# Crash dump of the ECU (bench only)

After a CPU fault this build saves the ECU's registers and memory, and a debugger on a PC can then show the crash as if it had just happened: the call stack with its variables, every task, and all of `app`. It is off in all presets, and a driving build refuses it.

The normal crash record (`ECU_CRASH` in `EVT###.CSV`, see ECU_SD_CAN_DATA_LOGGER.md) does not depend on any of this and is saved first.

## Build

```bash
ECU_CRASH_DUMP=1 bash ci/stm32/build_release.sh wheels-up-60s OUT
```

Keep `OUT/DER26-ECU.elf`. A dump can only be read with the `.elf` of the same build; the script puts it next to every image it makes.

## What happens

1. Outputs safe, then the crash record, as without this build.
2. [CrashCatcher](https://github.com/adamgreen/CrashCatcher) puts the registers, the stack that was in use, `app`, the scheduler's lists, all task control blocks and the used stacks of the other tasks into 32 KB of RAM that a reset does not clear. Then the reset, as today. This adds about 0.2 ms.
3. When the logger has opened its files, it writes the RAM to `CRASH###.DMP`, with the number of the session, 1 KB at a time. `EVT###.CSV` then has a `CRASH_DUMP` row with the size.

Without a card, or if the write fails, the ECU goes on and the dump waits in RAM for the next start. A power-off clears it. A failed assert or a stack overflow makes no dump, only the crash record.

## Open a dump

Needed once: `arm-none-eabi-gdb` with Python (the one from ST or Arm), [CrashDebug](https://github.com/adamgreen/CrashDebug) (`bins/win32/CrashDebug.exe`, or build it with `make CrashDebug`), and `pip install freertos-gdb` for the Python that GDB uses.

In a folder with the `.elf`, the dump and `CrashDebug`:

```bash
arm-none-eabi-gdb DER26-ECU.elf -ex "set target-charset ASCII" -ex "target remote | ./CrashDebug --elf DER26-ECU.elf --dump CRASH012.DMP"
```

Then, in GDB:

```text
bt                          the calls that led to the crash
info registers
p app.throttle              any part of app
p/x *(unsigned *)0xE000ED28 the fault register (CFSR)
python import freertos_gdb
freertos task               all tasks and their state
```

`bt` of a waiting task needs its registers from its stack; `freertos task` shows where that stack is. Memory that is not in the dump gives an error instead of a value.

## Test on the bench

Not done yet. Low voltage only, inverter not enabled, SD card in.

1. Flash the build. Connect a debugger and let the ECU run for ten seconds.
2. Stop it, note `p app.throttle` and `bt`, and make the CPU take a bus fault right there: `set *(unsigned *)0xE000ED24 |= 0x4000`, then `continue`.
3. The ECU must restart by itself. After ten seconds there must be a `CRASH###.DMP` on the card and a `CRASH_DUMP` row in the newest `EVT###.CSV`.
4. Open the dump. `bt` and `app.throttle` must be the ones you noted.
5. Do it again without the card: the ECU must start as usual.
