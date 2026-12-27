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

The boards send these only when asked, and none can be changed. A name works without its board too, `*`
stands for anything, and `ecu` or `ams` alone for all of a board. The options are those above, and
`--every 0.5` leaves half a second between two rounds.

The ECU answers up to about 90 values a second, one after each torque command, and nothing while it sends
no torque commands. The AMS answers 30 a second. The first time with a new firmware the tool asks for the
names, which takes some 20 seconds, and keeps them in `~/.der`.

The tables are in `ECU/app/values_table.c`, and in `AMS/app/values_table.c` of the AMS repository: a new
value is one line there, and the tool needs no change.

The adapter acknowledges messages, as every node does, so one board alone on a bench works too.
