# Driving build for the 60S pack

`bash ci/stm32/build_release.sh drive-60s out` builds it. It is locked until every flag in `ci/stm32/presets/drive-60s.env` is 1. The build names the ones still at 0.

## What it is

| | `wheels-up-60s` | `drive-60s` |
| --- | --- | --- |
| Current limit | 50 A or the AMS limit, the lower one | 70 A or the AMS limit, the lower one |
| Torque | motoring only, 150 Nm at full pedal | same |
| Pedal or brake sensor mismatch | warning | cuts torque after 90 ms |
| Inverter echo, counter or timer mismatch | warning | fault |
| AMS, CAN or inverter feedback lost | ready-to-drive lost after 5 s | after 2 s |
| AMS healthy, but its limit is 0 A, missing or old | no torque, ready-to-drive stays | same |
| Coolant sensors | none, pump at full speed | same |
| BSPD input | inverting interface | same |

Torque goes to zero at once on any fault in both. Both presets have `ECU_TEST_RELAXED=1`, the version for testing and data logging: [TEST_RELAXED.md](TEST_RELAXED.md) lists what it changes.

## The current limiter

Pack current follows from torque, speed and bus voltage, so the limiter works torque out instead of climbing to the limit:

    torque limit = gain x 0.95 x current limit x bus voltage / motor speed

The gain is mechanical power per electrical power. It starts at 0.75, below the real value, so the first press after power-up is a little weak instead of over the limit. Measured current then corrects it. That current is late, so the limiter keeps the torque and speed of the last 160 ms (320 ms for the 100 ms average) and moves the gain only when none of them explains the measured current. The gain is kept when the pedal is lifted.

| Value | Setting | Why |
| --- | --- | --- |
| Held share of the limit | 95 % | the ECU trips above 100 % for 300 ms |
| Torque limit rise | 500 Nm/s | the 150 Nm ceiling in 0.3 s |
| Torque limit fall | at once | speed or the AMS limit can change within one cycle |
| Over the limit | 70 % of it | gets below the limit before the trip time |
| Over the limit, and no recent command explains it | -500 Nm/s | as before |
| Start gain | 0.75 | below the real one |
| Speed used | 60 ms ahead when speeding up | torque lags the command |

The trip is unchanged: 300 ms over the limit. A sample counts against the highest limit of the last 160 ms, because it can be older than a drop of the AMS limit.

`make limiter-sim` in `ECU/host_tests` runs the real tasks at 0 to 6000 rpm, 180 to 250 V, two efficiencies and 20 to 100 ms of current delay. The motor in it has a 60 ms lag, which is not measured on the car.

## Before the first drive

- Prove each flag in the preset. A wheels-up log is not proof for driving where the two builds differ.
- **Inverter restart time measured** (`ECU_INVERTER_RESTART_VALIDATED`). This build faults after ten wrong torque echoes in a row (100 ms), so an inverter that echoes 0 Nm for longer after an enable stops the car on the first press. The wheels-up build only warns. `python Tools/logs/inverter_restart.py CAN000.BIN` gives the count, median and maximum from a wheels-up log with many pedal presses. It counts from the inverter's own enabled bit, because the log does not hold the ECU's command.
- In the first log, check that `gain` in the `char` command settles between 0.75 and 0.95.
