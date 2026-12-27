# Current Source Status

## Which build is on the board

`ver` on the command line and the logger's metadata file show the first 8 digits of the commit that was built. `00000000` means it was built in CubeIDE, not with `ci/stm32/build_ecu_headless_gcc.sh`. The version number (`VER_MAJOR` and so on in `app/app.h`) isn't raised for each change. What changed is in the [changelog](CHANGELOG.md) and the pull requests.

- CAN contract: `DER26-CAN-V4`
- Logger schema: `LOGGER3`

## Current software state

Implemented software includes:

- APPS/brake/discrete vehicle-state supervision;
- AMS power-authority consumer and coherent freshness handling;
- CM200 state/capability supervision;
- bounded torque-to-pack-current model and residual monitor;
- CAN TX mailbox ownership/commit tracking;
- dedicated CAN TX/RX0/SCE interrupt coverage;
- coolant sensing/pump control infrastructure;
- SD/FatFs service and decoded/raw-CAN logger;
- service CLI/dashboard interfaces;
- host unit/SIL/stress/sanitizer/static-analysis infrastructure;
- headless ARM-GCC CI build path.

## Deliberate qualification gaps

The repository should not be interpreted as proof that every vehicle-authority evidence gate is complete. Remaining target/system evidence includes, as applicable to the selected build/profile:

- target task stack and interrupt-stack margin;
- target WCET/scheduling jitter;
- physical CAN error/bus-off recovery validation;
- APPS/brake/discrete calibration evidence;
- CM200 configuration/timeout validation;
- pack-current model certification across the required operating region;
- current-residual calibration/acceptance evidence;
- coolant sensor/pump validation;
- watchdog and reset-fault behavior;
- safe-output electrical validation;
- HIL/dyno/vehicle qualification.

## Repository policy

Current design/qualification information belongs in maintained documents under `docs/`. One-off patch notes, obsolete release reports, IDE build outputs, and local debug metadata are intentionally not part of the active repository.
