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

The adapter acknowledges messages, as every node does, so one board alone on a bench works too.
