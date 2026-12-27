# ECU SD/CAN Data Logger

## Purpose

The ECU best-effort, non-safety data recorder introduced in v2.8.0 and hardened during the DER26-CAN-V4 work is retained in the current ECU source. It records both decoded ECU/AMS/CM200 state and every CAN frame accepted by the ECU hardware filter while a logging session is active.

The logger is deliberately separated from control authority:

- It runs at priority 2, below every ECU control task.
- It owns no torque, RTD, BSPD, AMS, CM200, or shutdown state.
- CAN reception never performs an SD/FatFs operation.
- The ISR writes into a fixed single-producer/single-consumer ring and drops records if the ring is full.
- A logger failure increments diagnostics but does not relax a safety gate or change an output.
- All memory is statically allocated.

## Session files

Each new session uses the first free index from `000` through `999` and creates four files without overwriting an existing session:

| File | Contents |
|---|---|
| `ECU###.CSV` | Decoded 1-100 Hz ECU snapshot; default 10 Hz. |
| `CAN###.BIN` | Raw CAN records captured at receive time. |
| `EVT###.CSV` | Start and end of every fault, warning and relaxed check, both boards' last crash (`ECU_CRASH`, `AMS_CRASH`) and the functions that led to it (`ECU_CRASH_CALLS`, `AMS_CRASH_CALLS`), start, stop, operator marker, raw-ring drop, `LOG_GAP`, and both boards' firmware (`ECU_FW`, `AMS_FW`). |
| `META###.TXT` | Firmware/profile/schema, both boards' image CRC, reset cause, the crash records, and matching file names. |

The bench build attempts to start a session automatically after startup and retries every five seconds when no usable card is available. After a card error a session started by hand is started again too. Manual `log start`, `log stop`, or `log new` disables that runtime auto-start behavior until the next reset.

## Events

`EVT###.CSV` has the columns `ms,event,value,detail,duration_ms,would_shut_down`. A fault, warning or relaxed check gives a `start` row and an `end` row with its duration. A signal that comes back within 100 ms is the same event. `active` repeats what is still going on when a new file starts. `would_shut_down` is 1 if it lasted long enough to open the shutdown circuit, or to end ready-to-drive or latch a fault, before the test version. The `AMS_*` events up to `AMS_CHARGE_DIAG` are the reasons for BMS_OK in the AMS's `0x6C3`, with the cell, thermistor or chip counted from 1.

`python Tools/logs/event_summary.py EVT000.CSV` lists them by count and total time.

`REGISTER_CHANGED` names a setup register of the ECU (CAN, ADC, SPI, I2C, timers, pin modes) that is not what it was 5 s after start, with the old and new value. `AMS_REGISTER_CHANGED` names one of the AMS. Both boards look once per second and write nothing back. `brownout_level` in `META###.TXT` and `AMS_BROWNOUT_LEVEL` are the brown-out reset levels from the option bytes. `ACCELEROMETER_BUS_FREED` counts how often the accelerometer held its I2C bus and was clocked free.

## Crashes

After a hard fault, a failed assert or a stack overflow the ECU sets its outputs safe, saves a record in RAM that survives a reset, and resets at once. The third crash within 60 s waits for the watchdog instead. A watchdog reset also gives a record, with the task that stopped and the place it was in: `late_timer.c` looks at 60 % of the watchdog time. If the crystal stops, the chip goes on with its own clock, the outputs go safe and the record says `crystal stopped`. The next start copies the record to flash (`0x08010000`, 64 KB, kept through a power-off and a firmware update over USB or CAN), writes it to the next `EVT` and `META` file and sends it once on CAN (`0x6F1`, same layout as the AMS's `0x6C5`). `crash` on the command line lists the last 20. A build without the bootloader keeps only the last one, until power-off. Flashing a `first-install.bin` with a debugger erases the list.

`python Tools/logs/read_crash.py LOG_FOLDER AMS.elf ECU.elf` lists the crashes of both boards with the time, the reason, the task, and the file and line. It uses an `.elf` only for crashes of exactly that firmware.

## Errors of the SD card

A block that fails is tried up to three more times. If a file still has an error, all four files are closed and a new session starts after 5 s, for as long as the ECU is on. Its `LOG_GAP` event has the time without a log. The card's own checksums (`CMD59`) are used in both directions if the card knows them. The dashboard gets `sd_warn 1` when nothing reached the card for 3 s, and `SD_CARD_NOT_LOGGING` goes into the events. Neither changes torque.

## Decoded CSV coverage

`ECU###.CSV` includes:

- APPS and brake percentages, RTD state, ECU hard/soft/startup faults, firmware and motor-enable state.
- Brake light and coolant pressure, flow, inlet/outlet temperature, and coolant-valid status.
- CAN accepted/ignored/malformed/remote/overrun/error counters.
- Target and commanded torque, clamp reason/validity, battery-authority state, and current-model residual diagnostics.
- AMS compact `0x680-0x683` status, electrical, thermal, health, freshness, sequence, fault, and validity data.
- AMS `0x68B` current-source/quality/age diagnostics.
- Passive AMS logger stream sequence, snapshot phase, source measurement sequence, receive count, and age.
- ADBMS2950 current channels, voltage channels, health flags, stage, and reason from `0x6AE-0x6B0`, V4 scheduler/voltage-product diagnostics at `0x6B3-0x6B4`, and passive DADEKF/SoP/fuse tuning at `0x6B5-0x6C0`.
- AMS dynamic DCL/CCL and discharge/charge power authority.
- CM200 readiness/fault, speed, DC voltage/current, commanded/feedback torque, temperatures, state, and fault words.
- Raw ADC counts of both pedal and both brake sensors, CAN soft errors (lost arbitration included), torque command resends, the reset cause (`RCC_CSR`), and `hv_bms_warn`: the inverter reads high voltage while BMS_OK is low.
- AMS cell information from `0x6C1`: `ams_chip_resets`, `ams_chain_restarts`, `ams_weak_0p1pct` (charge of the weakest cell), `ams_weak_seg`, `ams_weak_cell`, `ams_weak_held` (1: measured at an earlier rest), `ams_parallel_warn`, `ams_parallel_seg` and `ams_parallel_cell`. Segments and cells count from 0. `-1` means not known, and is what an older AMS gives.
- The last cell-chip reset from `0x6C2`: `ams_reset_seq` (changes with every event), `ams_reset_chips` (bit 0 is segment 0), `ams_reset_full` (1: full restart, 0: quiet), `ams_reset_bms_dropped`, `ams_reset_ms`, and the totals `ams_quiet_recoveries` and `ams_full_restarts`. `-1` means not known. The raw log keeps every frame.
- `commit_rejections`: torque commands refused at the last check, counted since boot, and `last_rejection_reason` (`ecu_torque_clamp_reason_t`; the summary below prints its name).
- The torque after each step of [the torque chain](../../ECU/logic/torque/torque_chain.h), all of one pedal cycle: `torque_pedal_0p1Nm`, `torque_inverter_0p1Nm`, `torque_ceiling_0p1Nm`, `torque_ramp_0p1Nm`, `torque_battery_0p1Nm`, and `torque_sent_0p1Nm` of the last message. With the gate closed they are all 0.
- `torque_set_by`: what set that torque, and `torque_lowered_by`: bit n is 1 if n lowered it at least once since the last row (there are 100 torque commands a second and 10 rows). 0 `pedal`, 1 `fault`, 2 `not_ready` (no ready-to-drive, or the inverter is not ready), 3 `lift_pedal`, 4 `inverter_limit`, 5 `ceiling`, 6 `ramp`, 7 `battery_limit`, 8 `too_late` (the calculation), 9 `changed_before_send` (the last check). `clamp_reason` is as before: it says current limit for 4, 5 and 7 alike.
- From `0x6C3`: `ams_blockers` (bits of what holds or would hold BMS_OK low) and `ams_limit_reason`. `-1` means not known.
- From `0x6C4`, counted since the ECU started: `noise_frames`, `noise_bus_off`, `noise_bad_seg1` to `noise_bad_seg4` (bad replies of the cell chips), `noise_spi`, `noise_bad_current`.
- `sd_retries`: blocks written or read again. `sd_restarts`: sessions closed after an error.
- Supplies and chip temperatures, `-1000` means not known: `ecu_3v3_mV`, `ecu_chip_0p1C`, `ecu_supply_dips` (3.3 V below about 2.9 V, counted since the start) and the same for the AMS from `0x6C6`. `seg1_chip_mV` to `seg4_chip_0p1C`: analog and digital supply and temperature of the cell chips. Nothing is corrected with them.
- Every edge of the four fault inputs, by pin interrupt: `INVERTER_FAULT_PIN`, `IMD_PIN`, `BMS_OK_PIN` and `BSPD_PIN` in `EVT###.CSV`. One row per burst: `ms` and `first +N us` say when the first edge came, so the rows show which pin moved first. `value` is the number of edges, and the detail has the shortest fault pulse. After 8 edges in 10 ms a pin is off until the next cycle (`or more`). The ECU still decides from the pins as it reads them every 10 ms.
- `CAN###.BIN` also holds the ECU's own processor time and math errors per task (`0x6F2`) and its CAN errors by type (`0x6F3`), in the form the AMS sends its own (`0x6C8`, `0x6C9`). These are never on the bus. It also holds the CM200's `0x0A8` and `0x0AD`, if the CM200 sends them; nothing in the ECU uses those. `decode_can_log.py` reads all of them, and puts the AMS's noise peaks (`0x6C7`) with the motor's and the inverter's frequency into `*_ams_noise.csv`.
- The AMS's pack current around a fault (`0x6CB`), if the AMS was built with `AMS_CURRENT_STREAM=1`. `decode_can_log.py` writes `*_ams_fault_1_20ms.csv` with every reading of the 20 ms around the event and `*_ams_fault_1_1s.csv` with the second before it. The AMS needs about 40 s to send one, so keep both boards powered that long.
- Late cycles, waits for mutexes and the use of the queues (`0x6F4`, from the AMS `0x6CA`), and `TL###_nn.BIN`, what ran in the last moments before the torque was cut or the ECU crashed: [TIMING_LOG.md](TIMING_LOG.md).
- The accelerometer: `CAN###.BIN` has all of its 100 samples a second as `0x706` (acceleration and chip temperature) and `0x707` (rotation), as in `can/messages.toml`, each with the time it was measured. The sensor collects them and the ECU takes them out every 50 ms, so they stand up to 50 ms behind their neighbours in the file; `*_plot.csv` puts them in order. The sensor filters at 44 Hz and measures up to 2 g and 250 deg/s. `acc_x_mg` to `gyro_z_0p1dps` in `ECU###.CSV` are the last sample, `-32768` when the sensor does not work.
- `BEFORE_CRASH`: after a crash, the up to 16 last events before it, also those that had not reached the card. `value` is their time in ms. They survive a reset, not a power-off; the crash record itself survives both.
- `NO_TORQUE_LIFT_PEDAL`: everything is ready for torque, but it stays at 0 until the driver lifts the pedal. `value` is the throttle in %.
- A supply dip is also an event, `ECU_SUPPLY_DIP` or `AMS_SUPPLY_DIP`. `reset_reason` in `META###.TXT` and `AMS_RESET_REASON` in `EVT###.CSV` tell a brown-out from a power-up, a watchdog reset and a software reset.

The AMS sends its image CRC, CAN contract and bootloader version, but not its version text.

Column names include the stored engineering scale, such as `_0p1V`, `_0p1A`, `_mV`, or `_0p1C`.

## Raw CAN format

`CAN###.BIN` begins with a 32-byte header:

- Bytes `0-6`: ASCII `DERCAN1`.
- Byte `8`: raw schema version.
- Bytes `10-11`: little-endian record size; currently 24 bytes.
- Bytes `12-14`: ECU firmware major/minor/patch.

Each packed 24-byte little-endian record contains:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 4 | `timestamp_ms` |
| 4 | 4 | monotonically increasing capture sequence |
| 8 | 4 | CAN identifier |
| 12 | 1 | DLC, clamped to 8 |
| 13 | 1 | flags |
| 14 | 8 | payload bytes |
| 22 | 2 | reserved |

Flag bits are:

- bit 0: standard identifier
- bit 1: remote frame
- bit 2: known AMS identifier
- bit 3: known CM200 identifier
- bit 4: production parser accepted the payload

Decode a raw file on a computer with:

```bash
python Tools/logs/decode_can_log.py CAN000.BIN
```

`python Tools/logs/decode_can_log.py CAN000.BIN --plot` also writes `CAN000_plot.csv` for PlotJuggler: time in seconds, then one number per column for each signal. A cell is empty when there is no new value.

`python Tools/logs/decode_can_log.py ECU000.CSV` prints a summary of the session: firmware, reset cause, CAN errors and raw sensor ranges.

`python Tools/logs/inverter_restart.py CAN000.BIN` prints how long the inverter takes from enabled (`0x0AA`) to its first torque echo (`0x0AC`): each enable, count, median and maximum.

The generated CSV includes identifier names for the compact AMS, dynamic power, current-source, and `0x690-0x6C0` passive V4 telemetry streams, relocated estimator/compatibility IDs `0x6B1/0x6B2`, and ECU→AMS feedback `0x6F0`; historical pre-V4 `0x069/0x421` names remain available for old-log decoding. Derived tables include separate EKF, covariance, SoH, SoP, and fuse CSVs while `CAN###.BIN` remains the source of truth.

## Runtime CLI

```text
log status
log start
log stop
log flush
log new
log rate 10
log raw on
log raw off
log mark 1
```

`log status` reports active/files-open state, session index, decoded/raw/event counts, ring usage and high-water mark, dropped raw records, sync count, write errors, and the last FatFs result.

`log flush` drains the raw ring and synchronizes all open data files. `log stop` first disables the ISR producer, drains pending raw records, writes a STOP event, synchronizes, and closes the files. Do not remove the card until the logger is stopped and `sdcard unmount` has completed.

SD destructive tests and unmount are refused while the logger owns open files.

## Filesystem ownership and power-loss behavior

The SD service uses one statically allocated recursive mutex for all FatFs operations. The logger synchronizes decoded, raw, and event files every second. A sudden power loss can therefore lose or corrupt the most recent unsynchronized interval, but cannot be made completely power-fail-safe without a journaling filesystem or energy hold-up.

For intentional shutdown:

```text
log flush
log stop
sdcard unmount
```

Wait for `active:0 files:0` before removing power or the card.

## CAN receive coverage

The existing exact safety/control filters remain in place. An additional 32-bit standard-data mask accepts `0x680-0x6FF`, covering compact AMS, dynamic power, current-source diagnostics, and passive logger frames. Remote and extended frames are rejected by the range-filter mask. Unknown standard data frames outside configured filters never enter the ECU receive ISR.

Passive logger frames can populate observability fields and raw files, but they never participate in `ams_allows_torque()`. Torque authority remains based on the compact safety gate and dynamic power protocol.

## Values for a logger on the bus

`ECU_PI_BROADCAST=1` builds an ECU that also sends what it knows itself on the CAN bus, for a
logger that only listens (a Raspberry Pi, for example). It is off in every preset. To use it, set
`ECU_PI_BROADCAST=1` in `ci/ecu/presets/drive-60s.env` or `wheels-up-60s.env` and build as usual.

- 32 messages, 0x700 to 0x71F, with 193 values. `can/MESSAGES.md` lists them with their rates,
  `can/ams_ecu.dbc` decodes them. 0x6F2 to 0x6F4, otherwise only in the raw log, go out too.
- 555 messages a second, at most 7.5 % of the bus.
- They go out in the gap after a torque command and have the lowest priority. A lost one is not
  sent again, is no CAN error and sets no fault. `ecu_can_other` counts the lost and dropped ones.
- The fault bits of `ecu_faults` cover the time since the last message, so a short fault shows too.

## Values for a laptop

`der list`, `der get` and `der watch` (`Tools/live`) read about 90 values of the ECU by name: pedals, faults,
the torque after each step, inverter, limit, CAN errors, timing, free stack and firmware commit. They are
in `ECU/app/values_table.c`, and in every build. The way they are asked for is in `ECU/shared/values/values.h`,
request 0x7D0, reply 0x7D1. The AMS has its own table on 0x7D2 and 0x7D3.

- Read only. The ECU sends nothing unless a laptop asks.
- On the same messages: the last 128 rows of the event log (`der events`), the last crash (`der crash`), and in a
  bench build with `DER_BENCH_HOLDS=1` the held values (`der hold`, `der bench`). See `Tools/live/README.md`.
- Requests come in through FIFO1, whose overflow is no fault. One waits; more are dropped and counted
  (`live_dropped`), and so is what goes over 100 a second.
- At most one reply after each torque command, behind everything else of the car. After a late or repeated
  command there is none, since the next one can come at once. A lost reply is not sent again and is no CAN error.
- With `ECU_PI_BROADCAST` a reply takes the place of one broadcast message.

## Bench acceptance test

1. Insert the validated FAT32 card with power off.
2. Flash mutually compatible DER26-CAN-V4 ECU/AMS images and verify the runtime build/protocol identifiers before testing.
3. Confirm approximately 60 ohms between CANH and CANL on the complete two-node bus before power-up.
4. Power both controllers and run:

```text
log status
can
ams
```

5. Confirm `active:1`, `files:1`, increasing decoded/raw counts, zero drops, and zero write errors.
6. Add an event marker, run the CAN test, then close cleanly:

```text
log mark 1
log flush
log stop
sdcard unmount
```

7. On a computer, verify all four matching session files and decode `CAN###.BIN`.

A strong pass has increasing AMS compact/logger counts, changing AMS sequence values, no CAN bus-off, no logger drops, no SD write errors, and a clean STOP event.

## Offline AMS extraction

The decoder preserves every received frame in the main CSV and also creates four
long-form analysis files by default:

```bash
python Tools/logs/decode_can_log.py CAN000.BIN
```

- `CAN000_ams_cells.csv`: one row per cell sample with logger sequence, phase,
  measurement sequence, segment, zero-based index, one-based cell number, mV,
  and validity.
- `CAN000_ams_temps.csv`: one row per thermistor sample with snapshot context,
  sensor index, 0.1 C value, and validity.
- `CAN000_ams_snapshots.csv`: passive logger protocol/sequence/phase metadata.
- `CAN000_ams_apm.csv`: ADBMS2950 currents, voltages, health, conversion count,
  raw codes, conversion phase, and selected calibration profile.

The main `CAN000.csv` also includes `decoded_fields_json` for high-value compact,
cell, temperature, mask, snapshot, and APM frames. Use `--no-derived` when only
the one-row-per-frame CSV is needed.
