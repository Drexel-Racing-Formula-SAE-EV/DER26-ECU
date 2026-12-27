# der: values of the car on a laptop

A USB CAN adapter on the CAN connector, 1 Mbit/s. A CANable works with either of its firmwares.

```
python -m pip install python-can pyserial gs_usb        once
Tools\live\der live                                     Windows
Tools/live/der live                                     Linux, Mac
```

`der live` shows what is on the bus anyway, with the names and units of the log decoder. It sends
nothing. `der live torque pack` shows only names with one of these words.

| | |
|---|---|
| `--channel COM5` | the adapter, if it is not found by itself (`--interface slcan`, `gs_usb`, `socketcan`) |
| `--csv run.csv` | every value to a file: time, name, value |
| `--log CAN042.BIN` | plays a log of the ECU or the Pi instead, `--speed 10` faster, `--speed 0` at once |
| `--seconds 5` | stops by itself |

## Values by name

```
der list                                    all names of the boards that answer
der get ecu.faults ams.cell_min             once
der watch "ecu.torque*" ams.current         again and again, --csv run.csv saves every value
```

The boards send these only when asked, and none can be changed in a car. A name works without its board too, `*`
stands for anything, and `ecu` or `ams` alone for all of a board. The options are those above, and
`--every 0.5` leaves half a second between two rounds.

The ECU answers up to about 90 values a second, one after each torque command, and nothing while it sends
no torque commands. The AMS answers 30 a second. The first time with a new firmware the tool asks for the
names, which takes some 20 seconds, and keeps them in `~/.der`.

## Events, crashes and firmware

```
der who                                     firmware, commit and time since the start of both boards
der events                                  what happened, with its start, length and value, both boards in one list
der events --follow                         also each new one, --before: the last ones before the ECU's reset
der crash AMS.elf ECU.elf                   the last crash of each board, with the lines of the code
der bus                                     load, how often each message comes, late and missing ones. Only listens
```

The boards keep the last 128 (ECU) and 64 (AMS) starts and ends since they were switched on. The whole
list takes a few seconds from the ECU and about 15 from the AMS. Reading it changes nothing.

## Bench tests

```
DER_BENCH_HOLDS=1 bash ci/stm32/build_ecu_headless_gcc.sh           a build for the bench
der hold                                                            what it can hold
der hold ecu.coolant_in=60 ecu.coolant_out=62 --seconds 20
der bench Tools/live/bench/coolant_hot.toml --report result.txt     a written test
```

Such a build says `-holds` in `der who`. The driving builds do not compile with it. The ECU holds the
coolant temperatures and the pump, only while it is not ready to drive, the inverter is off and the motor
stands still. The AMS (`DER_BENCH_HOLDS=1 bash ci/stm32/build_release.sh wheels-up-60s`) holds the
fans, only while BMS_OK is low and the relays are open. A held temperature counts only when it is higher
than the real one and the sensor works, and hot cells always get their fans, so it can cause a fault but
not hide one. The board lets go by itself 2 s after the laptop stopped asking.

## More values

The tables are in `ECU/app/values_table.c`, and in `AMS/app/values_table.c` of the AMS repository: a new
value is one line there, and the tool needs no change.

The adapter acknowledges messages, as every node does, so one board alone on a bench works too.
