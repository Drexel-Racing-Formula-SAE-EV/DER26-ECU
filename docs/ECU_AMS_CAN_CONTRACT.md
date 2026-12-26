# DER26 ECU ↔ AMS CAN Contract — V4

Bytes, units and scaling of 0x680 to 0x68C are in `can/MESSAGES.md`, written from `can/messages.toml`
like the DBC file `can/ams_ecu.dbc`. This page has the rules for using them.

Current ECU source: v2.10.7. The interface remains the DER26-CAN-V4 contract; verify the paired AMS build advertises the matching protocol before vehicle testing.

DER26-CAN-V4 separates battery authority from observational telemetry. The ECU
may only grant battery-dependent torque when the compact AMS health contract
and required dynamic power bundle are fresh, coherent, and valid. Passive
logger/detail frames are recorded for diagnosis and can never create torque
authority.

## Bus contract

- Classical CAN 2.0.
- Vehicle target: **1 Mbit/s** (matches the AMS vehicle project, which
  rejects any other bitrate at compile time). The CM200 must be configured
  for the same bitrate.
- 500 kbit/s is retained as a bench/A-B option.
- Safety-correct validation/fallback mode: 250 kbit/s; detail service may
  degrade while protected deadlines must remain correct.
- STM32F767 CAN clock: 54 MHz from HSE/PLL.
- 18 TQ/bit, BS1=15, BS2=2, SJW=2 (sample point 88.9%).
- Prescaler 3 @1M, 6 @500k, 12 @250k.
- Standard 11-bit IDs for DER compact/detail traffic; third-party extended IDs
  retain their documented format.

### Four-segment LV bench

Pair the AMS `ecu-can-bench-60s-1m` image with the inhibited ECU bench build:

```bash
ECU_BUILD_PROFILE=0 ECU_AMS_SEGMENT_COUNT=4 ./ci/stm32/build_ecu_headless_gcc.sh
```

Use the ELF from the printed `build-ecu-bench-60s/1m.*` directory. The ECU
`ver` output should report `bench-60s-1m`, `inhibited:1`, `1000k`, and
`4 segments 60 cells 96 temps`. ECU `ams` should show the sequence advancing
with `stale:0` and `allow:0`. AMS `can diag` should show the ECU feedback count
advancing. The default ECU build continues to expect five segments.

## Protected AMS health frames

| ID | Meaning |
|---:|---|
| `0x680` | compact status, protocol/sequence, BMS/inhibit/validity flags |
| `0x681` | pack voltage/current and min/max cell |
| `0x682` | min/max/average temperature and fan command |
| `0x683` | cell/temp locations and usable counts |

The ECU validates format/DLC/RTR, protocol version, sequence progression,
physical plausibility, measurement validity, and freshness. Required compact
data stale or malformed => battery-dependent torque authority is false.

Freshness deadline: `AMS_COMPACT_STATUS_TIMEOUT_MS` = **1000 ms** for `0x680`,
`0x681` and `0x682`, per the AMS contract. Only a sequence-advancing `0x680`
refreshes the heartbeat; a repeated sequence does
not extend the deadline. `0x683` and legacy telemetry use the 1000-ms
`AMS_STALE_TIMEOUT_MS`. The ECU requires valid, sane health data with exactly
the configured cell and temperature counts. The 1000 ms heartbeat deadline
is separate from the health deadline. A skipped counter is only counted;
the same counter five times in a row is a stuck sender and blocks torque.

The final command check refreshes both AMS and CM200 ages under exclusion.
Speed, DC voltage, the two clamp temperatures and torque caps have separate
content generations. Identical samples refresh arrival timestamps. Changes,
invalid samples and discontinuities invalidate pending calculations.
The ECU CAN CLI counts rejected nonzero candidates and reports the last
reason and tick. Diagnostic feedback distinguishes enqueue from TX completion.
Only arbitration loss attributed to the owned diagnostic mailbox is excluded
from controller fault reporting. A simultaneous bus-off remains a fault.
Feedback bit 0 requires fresh compact telemetry and complete health coverage.
It does not indicate torque permission.

## Dynamic power authority protocol v2

| ID | Requirement | Meaning |
|---:|---|---|
| `0x684` | required | DCL / discharge power authority |
| `0x685` | required | CCL / charge-regeneration authority |
| `0x686` | required | SoH/resource data |
| `0x687` | required | feasibility envelope |
| `0x688` | ECU→AMS feature-gated control | mission request |
| `0x689` | advisory | strategy/resource state |
| `0x68A` | advisory | binding metadata |
| `0x68B` | advisory | current-source diagnostics |
| `0x68C` | optional, wheels-up | pack current every 20 ms: i16 0.1 A big-endian, valid flag, sequence, 4 zeros |

`0x684..0x687` retain ID-bound CRC, common modulo-16 counter, 90-ms maximum
bundle skew, 1000-ms maximum authority age, and two-consecutive-good-bundle
recovery qualification. Optional advisory corruption/absence cannot revoke an
otherwise valid scalar bundle.

The ECU torque clamp consumes only trusted compact/power authority. Final
ECU→CM200 positive-torque commit remains synchronous: the task uses a bounded
mailbox-opportunity wait, re-reads the newest AMS authority immediately before
commit, and never permits an unbounded stale positive-torque queue. Expiry/CAN
unavailability is fail-zero/fail-disabled and marks CM200 TX unhealthy.

## Passive V4 AMS detail stream

The passive logger/detail range is `0x690..0x6C0`:

- `0x690..0x69F`: system/fault/CAN/watchdog/link summaries
- `0x6A0`: cells, 3 per frame
- `0x6A1`: temperatures, 3 per frame
- `0x6A2..0x6AC`: masks and diagnostic detail
- `0x6AD`: coherent detail snapshot metadata
- `0x6AE..0x6B0`: ADBMS2950/APM data when enabled
- `0x6B1`: relocated legacy paged compatibility ID; vehicle V4 transmission is
  disabled by default
- `0x6B2`: estimator diagnostics, moved from historical `0x421`
- `0x6B3`: V4 AMS TX-scheduler/recovery diagnostics
- `0x6B4`: passive estimator RAW/AVG8/IIR voltage-product comparison
- `0x6B5..0x6C0`: five-segment DADEKF, SoP and fuse tuning records

Historical pre-V4 `0x069` and `0x421` may remain recognized by offline decoding
for old logs, but are not accepted as production vehicle V4 authority and are
not required by the live V4 filters.


### `0x6B4` estimator voltage-product comparison

`0x6B4` is passive experiment/diagnostic data only. Byte 0 identifies the active estimator; byte 1 carries RAW/AVG8/IIR validity and selected live estimator source; bytes 2-3 are signed AVG8-minus-RAW mV; bytes 4-5 are signed IIR-minus-RAW mV; bytes 6-7 carry the low 16 bits of the source measurement sequence. The ECU may log/decode this frame but it must not use it in `ams_allows_torque()` or any battery-authority decision.

### `0x6C1` cell information

Sent once a second. `ams` shows it and the SD log keeps it. Nothing may act on
it, and it does not count as a sign that the AMS is alive.

| Byte | Meaning |
|---:|---|
| 0 | bit 0: bytes 2-3 valid, 1: parallel check has a result, 2: parallel warning, 3: weakest cell valid, 4: weakest cell held from the last rest |
| 1 | sequence |
| 2 | cell-chip resets the AMS recognised, stops at 254 |
| 3 | times the AMS restarted the cell chain, stops at 254 |
| 4-5 | weakest cell charge, 0.1 %, big-endian |
| 6 | weakest cell: segment in the high four bits, cell in the low four, from 0 |
| 7 | first cell behind the parallel warning, same format |

Values that are not valid are sent as `0xFF`. An AMS older than this frame never
sends it. The ECU then shows "not sent" and logs -1, and also logs -1 once the
last frame is 3 s old. DER26-AMS holds the full description.

### `0x6C2` cell-chip reset

Sent at once after a cell chip reset, and again every second. Same rules as
`0x6C1`: `ams` shows it, the SD log keeps it, nothing may act on it.

| Byte | Meaning |
|---:|---|
| 0 | sequence: one step per quiet recovery, two per full restart |
| 1 | chips, bit 0 is segment 0. 0: none since power-up |
| 2 | bit 0: full restart, not quiet, 1: BMS_OK dropped, 2: finished |
| 3-4 | ms from the last valid voltage to done, big-endian, `0xFFFF` while it runs |
| 5 | quiet recoveries, stops at 254 |
| 6 | full restarts after a chip reset, stops at 254 |
| 7 | 0 |

During a quiet recovery BMS_OK stays high and the AMS power limit can be 0 A.
Torque is then 0 and ready-to-drive stays.

The same authority exclusion applies to `0x6B5..0x6C0`. ECU accepts these IDs
only for the bounded raw SD ring and offline decoder; no live AMS torque or
safety structure consumes their payloads.

### Snapshot coherence and gap accounting

`0x6AD` version 2 carries snapshot sequence, phase, phase count, and source
measurement sequence. Cell/temperature fragment tags include a 5-bit snapshot
sequence plus 3-bit phase/segment tag. ECU tracks:

- snapshot sequence gaps;
- incomplete snapshots;
- missing phases;
- missing cell/temperature fragments;
- duplicate fragments;
- out-of-order fragments.

These are logged for post-event interpretation. Detail loss has no torque-
authority consequence.

### `0x6B3` source TX-scheduler diagnostics

The ECU decodes source-side protected deadline misses, detail supersessions,
recovery discards, protected supersessions, TX suspend/latch state, bus-off, and
recovery-pending flags. This lets an SD log distinguish source-side intentional
detail degradation from ECU-side raw/logger loss.

## ECU→AMS diagnostic feedback — `0x6F0`

The ECU emits an observability-only standard data frame at 2 Hz:

| Byte(s) | Meaning |
|---:|---|
| 0 | feedback protocol version |
| 1 | last AMS protected sequence accepted |
| 2 | last AMS detail snapshot sequence observed |
| 3 | AMS fresh / authority valid / detail complete / raw-log-overflow flags; bit 4: the SD logger crashed (bench build `ECU_LOGGER_CONTAINED=1` only); bit 5: a hung side task was stopped |
| 4-5 | ECU RX/drop diagnostic summary |
| 6-7 | uptime/counter |

The AMS uses this only for diagnostics. It must never make BMS_OK, AIR,
balancing, charger, or battery-authority decisions from the feedback frame.

## ECU CAN RX behavior

The ECU owns CAN1 filter banks `0..13`; CAN2 begins at bank 14.

- **FIFO0 (protected):** banks 0-6 are 16-bit exact-ID lists holding only the
  protected AMS IDs `0x680..0x68B` and the CM200 broadcasts.
- **FIFO1 (passive detail):** bank 7 is a 16-bit mask accepting standard data
  frames `0x680..0x6FF`. It must stay 16-bit: bxCAN gives 32-bit filters
  priority over 16-bit ones, and at equal scale ID-list beats ID-mask, so this
  is what keeps `0x680..0x68B` in FIFO0 even though they match the range.
  Bank 8 lists `0x0A8` and `0x0AD` of the CM200, only for the raw log, and `0x7D0`, the
  requests of a laptop (`app/values_table.h`).

Remote frames are rejected in software even when a hardware filter should
already exclude them. Both RX ISRs parse in interrupt context (the AMS/CM200
parsers are bounded and allocation-free) and feed the raw SD logger ring.
FIFO0 drains up to 8 frames per entry; FIFO1 drains only 2, so a burst of
detail traffic delays protected frames by at most two detail parses (the RX1
vector re-enters while non-empty, and the lower-numbered RX0 vector wins
tail-chaining at equal priority).

The FIFOs are intentionally latest-biased rather than locked. A FIFO0 overrun
or receive failure sets `canbus_rx_fault`, which inhibits torque and RTD. It
clears automatically once 200 ms (`CANBUS_RX_FAULT_HOLD_MS`) pass with no newer
fault **and** at least one protected frame has been accepted since; lost data
is still caught independently by the AMS sequence/CRC/freshness checks and
CM200 staleness. FIFO1 overruns are counted only and never affect torque. RX
overruns alone no longer set `canbus_hw_fault`. All overruns, recoveries and
raw-logger drops are counted separately (`can` CLI command) so post-run analysis
can distinguish transport loss from application/source supersession.

## Arbitration invariant

For DER-owned frames, lower CAN-ID numerical value must mirror higher software
traffic priority. Compact/protected AMS traffic therefore precedes passive V4
detail. Historical `0x069` was retired specifically because its low numerical ID
let observational traffic outrank battery authority with bxCAN TXFP disabled.

Fixed CM200/charger identifiers are external constraints and are included in the
whole-vehicle response-time/load analysis rather than renumbered by DER code.

## Current-source diagnostic `0x68B`

The frame records source, quality, current-valid physical boundary, source epoch,
sample sequence and sample age. The ECU logs it but does not use source identity
to grant torque; validity remains owned by compact status and current/power
limits remain owned by the protected protocol.

## Staleness and fail-zero behavior

Loss of required compact or power authority causes battery-dependent torque
permission to become false. Detail can be stale, incomplete, or entirely absent
without creating or revoking authority. This separation is intentional: under
congestion, diagnostic temporal density degrades before safety/control behavior.

## Vehicle qualification boundary

Host/SIL checks V4 ID/clock contracts, filters, decoding, gap accounting,
CM200 bounded-commit behavior and logging. Final vehicle qualification still
requires target build/flash, physical 1-Mbit/s testing, exact charger/CM200
configuration, CANalyzer load/response-time measurement, full expected-node
traffic and fault injection.

## Paired 60S regression

Check out DER26-AMS on charging-gimmick alongside DER26-ECU on dev. Use the build and replay instructions in DER26-AMS/STM32-SIL/README.md. The ECU four-segment target is an inhibited bench configuration. The RAM-only test exercises simulated permission and packet generation independently of physical outputs.
