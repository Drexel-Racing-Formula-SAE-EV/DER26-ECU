# DER26 ECU Firmware

STM32F767ZI + FreeRTOS firmware for the Drexel Electric Racing DER26 vehicle ECU.

**Newest release: r24**, preset `wheels-up-60s`. That is a wheels-off-the-ground build for the 60S pack. It is not a driving build. The [driving build](docs/ecu/DRIVING_BUILD_60S.md), preset `drive-60s`, is locked until its checks are proven.

The ECU acquires driver and vehicle inputs, supervises the AMS and CM200 inverter, generates a bounded torque request, controls supporting low-voltage functions such as coolant pumping, and records vehicle/CAN data to SD storage.

> Bench profiles intentionally inhibit propulsion authority. A vehicle-authority build requires explicit evidence gates for hardware interfaces, calibration, timing, CAN behavior, watchdog behavior, RTOS memory, and safe outputs.

Start with the [documentation index](docs/ecu/README.md).

## Repository map

```text
ECU/            the firmware
  app/            tasks, app state, serial command line, SD log, firmware updates
  logic/          the decisions: pedals, torque, faults, cooling
  drivers/        one file or folder per part: CM200, CAN, AMS link, sensors, outputs, storage
  config/         build settings and limits
  shared/         same files as in DER26-AMS: bootloader MCU helpers, crash and timing records
  board/          STM32CubeIDE project, pins and startup, plus ST, FreeRTOS and FatFs code
  host_tests/     tests that run on a PC, including the fault simulator
sim/            models/current_model, a second opinion on the pack-current math
Tools/          things you run by hand: flash/, logs/, and telemetry/ for the Raspberry Pi on the car
ci/             build scripts, release presets and repo checks
docs/           guides and contracts; old notes are in docs/ecu/history
```

See [Code organization](docs/ecu/CODE_ORGANIZATION.md) for a maintainer-oriented map.

## Where to look

| To change or check | Start in `ECU/` |
| --- | --- |
| Any limit, time or calibration number | `config/settings.toml`, then `python3 Tools/settings.py` |
| Pedal reading and torque request | `app/tasks/apps_task.c` |
| Brake sensors | `app/tasks/bse_task.c` |
| Ready-to-drive | `app/tasks/rtd_task.c` |
| Torque and current limits | `logic/torque/` |
| What each fault does | `logic/faults/ecu_fault_table.h` |
| When a fault is there, and `Firmware_OK` | `app/tasks/error_task.c`, `logic/faults/ecu_safety.c` |
| Inverter messages | `drivers/cm200.c`, sent from `app/tasks/canbus_task.c` |
| What the ECU knows about the AMS | `drivers/ams_link/ams.c`, `docs/ecu/ECU_AMS_CAN_CONTRACT.md` |
| Cooling | `app/tasks/cool_task.c`, `logic/cooling/cooling_control.c` |
| SD card log | `app/logging/ecu_data_logger.c`, decoder in `Tools/logs/decode_can_log.py` |
| Updating firmware over USB and CAN | `app/update/`, `shared/boot/`, `Tools/flash/derflash.py` |

## Control and safety boundary

The ECU does **not** implement low-level motor field/current control. The CM200 remains responsible for inverter/motor control and its internal protections. The ECU produces a bounded torque request only after the software authority chain is satisfied.

The high-level path is:

```text
APPS / brake / protected discretes
              |
              v
      driver-intent tasks
              |
              v
     candidate torque request
              |
              +------------------------+
              |                        |
              v                        v
        AMS power authority       CM200 capability/state
              |                        |
              +-----------+------------+
                          v
                 torque/current clamp
                          |
                 final commit-time checks
                          |
                          v
                    bxCAN mailbox
                          |
                          v
                        CM200
```

Nonzero torque must survive fresh/coherent AMS authority, CM200 state/capability, current-model constraints, discrete safety inputs, and final mailbox-commit checks. Loss of required authority removes nonzero torque permission.

Detailed contracts:

- [Torque-to-pack-current clamp](docs/ecu/ECU_TORQUE_TO_PACK_CURRENT_CLAMP.md)
- [AMS power protocol](docs/ecu/ECU_AMS_POWER_PROTOCOL_V2.md)
- [Torque removal and availability budget](docs/ecu/ECU_TORQUE_REMOVAL_AND_AVAILABILITY_BUDGET.md)
- [CM200 CAN contract and bring-up](docs/ecu/CM200_CAN_CONTRACT_AND_BRINGUP.md)
- [Safety model](docs/ecu/SAFETY_MODEL.md)

## Main application areas

### Driver and vehicle state

`ECU/app/tasks/` contains the APPS, brake, RTD, CAN, cooling, dashboard, CLI, and error-supervision tasks. Input plausibility and authority are kept separate from the final CAN command commit.

### Battery-power supervision

`ECU/logic/torque/` contains the pack-current model, calibration interface, torque clamp, and current-residual monitor. The ECU consumes canonical AMS power authority rather than branching on the AMS current-source implementation.

### CAN and inverter supervision

The ECU supervises required CM200 feedback, AMS status/power frames, CAN freshness, sequence/coherency, hardware mailbox ownership, and bus error state. It uses the dedicated bxCAN status/error (`CAN1_SCE`) interrupt path so bus-off/error notification handling is not dependent on unrelated RX traffic.

### Cooling

The cooling path acquires coolant temperature/flow/pressure inputs and drives the coolant pump. Manual bench control is available in inhibited validation profiles; automatic/vehicle use remains subject to validation gates.

### Logging

The SD logger records decoded ECU/AMS/CM200 state plus accepted raw CAN traffic without participating in torque authority. See [SD/CAN data logger](docs/ecu/ECU_SD_CAN_DATA_LOGGER.md).

## Build profiles

The source supports compile-time profiles in `ECU/config/ecu_config.h`. Bench-oriented profiles retain sensing, CAN, diagnostics, logging, and validation functionality while inhibiting propulsion outputs. Vehicle authority requires explicit evidence acknowledgements; those macros represent completed validation evidence, not substitutes for it.

See [Current source status](docs/ecu/STATUS.md) and [Safety model](docs/ecu/SAFETY_MODEL.md).

## Host validation

From the repository root:

```bash
cd ECU/host_tests
make CC=gcc ci
```

Useful focused targets include:

```bash
make CC=gcc unit
make CC=gcc drivers
make CC=gcc board-integration
make CC=gcc torque-clamp
make CC=gcc residual-monitor
make CC=gcc power-consumer
make CC=gcc system-sil
make CC=gcc stress
make CC=gcc asan
make CC=gcc ubsan
```

See [Validation strategy](docs/ecu/VALIDATION.md), `ECU/host_tests/README.md`, and `ECU/host_tests/docs/TEST_MATRIX.md`.

## Build and flash

Needs bash, Python 3 and `arm-none-eabi-gcc` (releases use 13.2.1). Commit first, because the image records its commit.

```bash
bash ci/ecu/build_release.sh wheels-up-60s out
```

To publish a release, tag a commit on `main` that passed CI: `git tag v1.0.0 && git push origin v1.0.0`. GitHub builds every preset and attaches the images, the CAN list and checksums to a release of that name.

Then, with HV off, the serial terminal closed and the USB cable in the ECU:

```bash
python -m pip install pyserial
python Tools/flash/derflash.py out/DER26-ECU-image.bin --port COM3
python Tools/flash/derflash.py --both out/AMS-image.bin out/DER26-ECU-image.bin --port COM3
python Tools/flash/derflash.py --status
python Tools/flash/derflash.py --rollback ecu
```

`--both` needs the cable in the ECU. It updates the AMS first, through the ECU firmware that already works, and stops if that fails. At the end it checks that each board runs its new image, and exits with an error if one doesn't.

New firmware must run healthy for 5 s to be kept. After that, three crashes in a row within 5 s of the start bring the previous firmware back (bootloader v4).

### ST-LINK and CubeIDE

- A new board needs the bootloader once: write `DER26-ECU-first-install.bin` to `0x08000000` with STM32CubeProgrammer. Without it nothing starts. A newer bootloader is installed the same way, which erases the update and crash logs. `derflash.py --status` shows the version on the board.
- After that, Run and Debug in CubeIDE and the `.elf` of a bootloader build write only the application and leave the bootloader alone.
- CubeIDE runs `python` after the link to write the image header into the `.elf`. If the build log shows that step failing, the bootloader refuses the image and restores the backup, or waits for USB.

## Target build

The checked-in `ECU/board/.project`, `ECU/board/.cproject`, `.ioc`, linker scripts, STM32 support, FreeRTOS, and FatFs integration are retained so the `board/` folder can be imported into STM32CubeIDE. CI also contains an ARM-GCC headless-build path for build reproducibility and firmware-size checks.

## Hardware and bring-up

- [Pin map](docs/ecu/PIN_MAP.md)
- [ECU hardware bring-up](docs/ecu/ECU_HARDWARE_BRINGUP.md)
- [BSPD interface and test plan](docs/ecu/BSPD_INTERFACE_AND_TEST_PLAN.md)
- [Current-model certification campaign](docs/ecu/ECU_CURRENT_MODEL_CERTIFICATION_CAMPAIGN.md)

## Contribution/maintenance notes

New code goes in the layer it belongs to. `ci/scripts/check_layers.py` fails if a file uses a layer it shouldn't. The rules are in [code organization](docs/ecu/CODE_ORGANIZATION.md).

Repository status, known target-validation gaps, and version notes are kept in maintained documents under `docs/` rather than accumulating one-off patch/review files at the repository root.

---

\* Next to Mahad's name in the code: Mahad abused TF out of AI.
