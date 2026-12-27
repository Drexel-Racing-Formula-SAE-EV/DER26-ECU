# Repository Layout

This is a standalone ECU firmware repository, not a vehicle monorepo.

```text
.
├── ECU/                           the firmware
│   ├── app/ logic/ drivers/ config/   project code, one folder per layer
│   ├── shared/                    files kept identical in DER26-AMS
│   ├── board/                     CubeIDE and CubeMX project, startup, linker scripts
│   │   ├── Core/                  CubeMX-generated source
│   │   ├── Drivers/               STM32 HAL/CMSIS vendor code
│   │   ├── Middlewares/           FreeRTOS and FatFs
│   │   └── FATFS/                 FatFs integration
│   └── host_tests/                tests that run on a PC, and source checks in tools/
├── sim/models/                    reference models that check the firmware's math
├── Tools/flash/  Tools/logs/      flashing and log decoding
├── ci/ecu/                        target build, release presets, size and structure lists
├── ci/scripts/                    repo checks and release packing, the same in DER26-AMS
├── docs/ecu/                        maintained engineering documentation
└── .github/workflows/             GitHub Actions CI
```

## Kept intentionally

- CubeIDE/CubeMX metadata required to reproduce the target project.
- Vendor middleware and generated support needed for the firmware build.
- Host tests and CI scripts because they are part of the software safety/maintenance case.
- Operational hardware/CAN/control documentation that matches current source.

## Excluded intentionally

- `Debug/` and other generated build directories;
- ELF/HEX/MAP/object/dependency/listing files;
- local IDE `.settings`, workspace metadata, and launch files;
- obsolete patch/review/validation snapshots superseded by maintained docs;
- temporary host-test build products;
- credentials/secrets.
