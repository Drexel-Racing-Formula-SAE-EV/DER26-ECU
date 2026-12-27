# Code Organization

Each source file sits next to its header, in the folder for its layer. The firmware is in `ECU/`, and the folders below are inside it. Includes use the path from `ECU/`, such as `#include "logic/torque/ecu_torque_clamp.h"`, so an include shows which layer it reaches into. DER26-AMS uses the same layers.

## Layers

| Folder | Job | May use |
| --- | --- | --- |
| `app/` | Decides when things run: tasks, app state, command line, logging, updates | everything |
| `logic/` | Decides what to do: numbers in, numbers out | `shared/log/`, `config/` |
| `drivers/` | Talks to one part each and reports what it sees | `board/`, `shared/`, `config/` |
| `board/` | Pins, clocks, startup, ST and FreeRTOS code | `shared/`, `config/` |
| `shared/` | Files kept identical in DER26-AMS and DER26-ECU | `config/` |
| `config/` | Build settings and limits | nothing |

`logic/` also stays free of ST and FreeRTOS headers, so it can run on a PC.

`ci/scripts/check_layers.py` checks these rules in CI. The few files that still break them are listed in `ci/scripts/layer_exceptions.txt`. Remove lines from that list as files get split. Don't add any.

## `app/`

- `app.c`, `app.h`: shared app state, startup and the safe-output function.
- `board.c`, `board.h`: creates every device the ECU uses, with its pins. The pedal calibration is in `config/settings.toml`.
- `cli.c`: serial terminal input and output.
- `cli/`: the terminal commands, one file per topic: `status`, `ams`, `drive`, `storage` and `cooling`. The list of all commands is in `tasks/cli_task.c`.
- `tasks/`: one file per FreeRTOS task: `apps`, `bse`, `bppc`, `rtd`, `canbus`, `can_rx`, `cool`, `dashboard`, `cli`, `error` and `acc`.
- `logging/`: the SD card log.
- `update/`: flashing the ECU, and flashing the AMS through the ECU.

## `logic/`

- `pedals/`: pedal events.
- `torque/`: the steps from pedal to inverter command (`torque_chain.c`), pack-current model and calibration, torque clamp, characterization limiter, residual monitor.
- `faults/`: safety checks and fault timing.
- `cooling/`: pump control.

## `drivers/`

- `cm200.c`: inverter messages.
- `canbus.c`: the CAN peripheral.
- `can_rx_queue.c`: received messages between the interrupt and `can_rx_task.c`.
- `ams_link/`: what the ECU receives from the AMS.
- `sensors/`: pedals and brakes (`poten`, `pressure_sensor`, `map`), coolant (`sensor`: one table row for each analog sensor, `flow_sensor`) and the IMU (`mpu6050`).
- `outputs/`: PWM and dashboard.
- `storage/`: SD card service and clock.

## `board/`

STM32CubeIDE and CubeMX own this folder. Open or import `ECU/board/` itself, not the repo root. The code folders above show up in the project as linked folders. `stm32f767.c` holds the peripheral handles and mutexes.

## `shared/`

- `boot/`: the bootloader, the image format and the update link.
- `hw/`: the tick used before FreeRTOS starts, and the macro for code in fast memory.
- `diag/`: what the board measures about itself while it runs: waits, late timers, call stack, supply, last events.
- `log/`: crash records, register check and run statistics. No ST or FreeRTOS headers, so `logic/` may use it.
- `values/`: named values that a laptop can read.
- `can/`: CAN messages, generated from `can/messages.toml`.

DER26-AMS holds the master copy of this folder, `can/`, some tools and a few tests. Change them there, merge, then run `ci/sync_shared.sh <DER26-AMS>` here. CI compares them with DER26-AMS main.
