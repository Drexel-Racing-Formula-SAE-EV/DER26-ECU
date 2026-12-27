# ECU_TEST_RELAXED

For the test and data-logging car, not for competition. Set to 1 in the
`wheels-up-60s` and `drive-60s` presets, 0 everywhere else. With 0 the firmware
behaves as before. `META###.TXT` has `test_relaxed=` and `EVT###.CSV` an
`ECU_TEST_RELAXED` row at the start of every log. The AMS has the same switch,
`AMS_TEST_RELAXED`, with its own row in `EVT###.CSV`.

## What changes

| Problem | Without the switch | With the switch |
|---|---|---|
| Ready-to-drive lost | Opens the shutdown circuit for 100 ms | Only cuts torque |
| AMS messages or CAN lost | Shutdown circuit opens after 2 s (wheels-up 5 s) | Only cuts torque. Ready-to-drive is lost after 5 s. At power-up Firmware_OK still waits for a healthy AMS |
| Inverter feedback lost | Latched after 2 s (wheels-up 5 s): HV off, ECU reset | Only cuts torque, ready-to-drive is lost after 5 s, drives again after a new start |
| Fault from the inverter, on CAN or on its fault pin | HV off, reset for a CAN fault | Torque 0 and ready-to-drive lost, HV stays on. Cleared once it was gone for 0.5 s |
| The fault stays for 2 s | | The inverter is switched off, for at least 5 s as before, and on again |
| Fourth inverter fault before 60 s passed without one | | As without the switch: HV off, ECU reset |
| Last fault message older than 1 s | Counts | Ignored |
| Inverter counter or power-on timer wrong (driving build) | Latched fault. A slow inverter restart triggers it | Warning, as in wheels-up |
| Torque echo wrong (driving build) | Latched fault | Fault if the inverter reports more torque than the last commands asked for. Less is only logged |
| Inverter lost for 50 ms or more, or torque stopped for 0.5 s with the pedal pressed | Pedal has to be lifted after some of them | No torque until the pedal has been lifted, always |
| Fault input during the start sound | Start again | Under 200 ms the start goes on, torque stays 0. The start ends only once the fault is cleared |
| Cell, temperature or current readings missing at the AMS | Only cuts torque, at once | Torque goes on as long as the AMS still sends a limit above 0 A, which it holds for 1 s. Without a current reading for 0.4 s torque is cut |
| Motor temperature outside -50 to 200 C (`wheels-up-60s` only) | No torque | Only logged, until the sensor is fixed. The coolant and inverter temperatures in the same message still count |
| Thermistors missing (of 24) | Torque cut below 16 | Below 12, the floor of the AMS |

## What does not change

IMD, BSPD and BMS_OK act at once and open the shutdown circuit. So do a stuck ECU
task, a task or CAN that did not start, and the watchdog. Pedal faults, the
brake/throttle cut, the pack current limiter and its trip, the pedal calibration and
the limits stay as they are.
