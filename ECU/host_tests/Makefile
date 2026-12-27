CC ?= gcc
CLANG ?= clang
BUILD_DIR := build
ECU_ROOT := ..
REPO_ROOT := ../..
FIRMWARE_DIRS := $(addprefix $(ECU_ROOT)/,app logic drivers config shared board/Core board/stm32f767.c)

CFLAGS_COMMON := -std=c11 -g -O0 -Wall -Wextra -Werror -Wno-unused-parameter \
	-DECU_HOST_TEST=1 \
	-I$(ECU_ROOT) \
	-I$(ECU_ROOT)/board/Core/Inc

LDLIBS := -lm
# Bound Clang path exploration so analyzer runtime is deterministic in CI.
CLANG_ANALYZE_FLAGS := --analyze -Xanalyzer -analyzer-output=text \
	-Xanalyzer -analyzer-config -Xanalyzer max-nodes=50000
HOST_STUB_CFLAGS := -iquote . -iquote include -I. -Iinclude
STORAGE_CFLAGS := $(HOST_STUB_CFLAGS) \
	-I$(ECU_ROOT)/board/FATFS/App \
	-I$(ECU_ROOT)/board/FATFS/Target \
	-I$(ECU_ROOT)/board/Middlewares/Third_Party/FatFs/src

CORE_SRC := \
	$(ECU_ROOT)/drivers/ams_link/ams.c \
	$(ECU_ROOT)/drivers/ams_link/ams_power_consumer.c \
	$(ECU_ROOT)/drivers/cm200.c \
	$(ECU_ROOT)/logic/faults/ecu_safety.c

SRC := src/ecu_host_test_runner.c $(CORE_SRC)
BIN := $(BUILD_DIR)/ecu_host_tests
UNIT_SRC := unit/ecu_unit_test_runner.c $(CORE_SRC)
UNIT_BIN := $(BUILD_DIR)/ecu_unit_tests
SIL_SRC := system/ecu_system_sil_runner.c $(CORE_SRC)
SIL_BIN := $(BUILD_DIR)/ecu_system_sil_tests
PREVEHICLE_SIL_SRC := system/ecu_prevehicle_safety_sil.c $(CORE_SRC)
PREVEHICLE_SIL_BIN := $(BUILD_DIR)/ecu_prevehicle_safety_sil
POWER_CONSUMER_SRC := power/ams_power_consumer_test.c $(ECU_ROOT)/drivers/ams_link/ams_power_consumer.c
POWER_CONSUMER_BIN := $(BUILD_DIR)/ams_power_consumer_tests
POWER_INTEGRATION_SRC := power/ams_power_integration_test.c $(CORE_SRC)
POWER_INTEGRATION_BIN := $(BUILD_DIR)/ams_power_integration_tests
POWER_GOLDEN_SRC := power/ams_v036_golden_vector_test.c $(ECU_ROOT)/drivers/ams_link/ams_power_consumer.c
POWER_GOLDEN_BIN := $(BUILD_DIR)/ams_v036_golden_vector_tests
POWER_SOURCE_COMPAT_SRC := power/ams_source_compat_test.c \
	$(ECU_ROOT)/drivers/ams_link/ams_power_consumer.c
POWER_SOURCE_COMPAT_BIN := $(BUILD_DIR)/ams_source_compat_tests

POWER_MODEL_SRC := \
	$(ECU_ROOT)/logic/torque/ecu_pack_current_model.c \
	$(ECU_ROOT)/logic/torque/ecu_torque_clamp.c
TORQUE_CLAMP_SRC := power/torque_clamp_test.c $(POWER_MODEL_SRC)
TORQUE_CLAMP_BIN := $(BUILD_DIR)/torque_clamp_tests
REV7_INVARIANT_SRC := power/rev7_invariant_probe.c $(POWER_MODEL_SRC)
REV7_INVARIANT_BIN := $(BUILD_DIR)/rev7_invariant_probe
BUNDLE_AVAILABILITY_SRC := power/bundle_availability_probe.c \
	$(ECU_ROOT)/drivers/ams_link/ams_power_consumer.c
BUNDLE_AVAILABILITY_BIN := $(BUILD_DIR)/bundle_availability_probe
RESIDUAL_MONITOR_SRC := power/current_residual_monitor_test.c \
	$(ECU_ROOT)/logic/torque/ecu_current_residual_monitor.c
RESIDUAL_MONITOR_BIN := $(BUILD_DIR)/current_residual_monitor_tests
ELAPSED_TIMER_SRC := unit/elapsed_fault_timer_test.c
ELAPSED_TIMER_BIN := $(BUILD_DIR)/elapsed_fault_timer_tests

DRIVER_PROD_SRC := \
	$(ECU_ROOT)/drivers/sensors/map.c \
	$(ECU_ROOT)/drivers/sensors/poten.c \
	$(ECU_ROOT)/drivers/sensors/pressure_sensor.c \
	$(ECU_ROOT)/drivers/outputs/pwm.c \
	$(ECU_ROOT)/drivers/sensors/flow_sensor.c \
	$(ECU_ROOT)/logic/cooling/cooling_control.c \
	$(ECU_ROOT)/drivers/sensors/sensor.c \
	$(ECU_ROOT)/app/cli.c \
	$(ECU_ROOT)/drivers/outputs/dashboard.c \
	$(ECU_ROOT)/drivers/sensors/mpu6050.c \
	$(ECU_ROOT)/drivers/canbus.c
DRIVER_SRC := drivers/ecu_driver_test_runner.c support/fake_hal.c $(DRIVER_PROD_SRC)
DRIVER_BIN := $(BUILD_DIR)/ecu_driver_tests

BOARD_INTEGRATION_SRC := system/board_init_integration_test.c support/fake_hal.c \
	$(ECU_ROOT)/app/board.c $(DRIVER_PROD_SRC) $(CORE_SRC)
BOARD_INTEGRATION_BIN := $(BUILD_DIR)/board_init_integration_tests

SDCARD_SERVICE_SRC := storage/sdcard_service_test.c storage/fake_storage.c support/rtos_log_stub.c \
	$(ECU_ROOT)/drivers/storage/sdcard_service.c
SDCARD_SERVICE_BIN := $(BUILD_DIR)/sdcard_service_tests

FATFS_ROOT := $(ECU_ROOT)/board/Middlewares/Third_Party/FatFs/src
LOGGER_STORAGE_SRC := storage/logger_storage_test.c storage/sd_card_sim.c \
	$(ECU_ROOT)/app/logging/ecu_event_log.c $(ECU_ROOT)/shared/log/crash_log.c $(ECU_ROOT)/shared/log/reg_check.c \
	$(ECU_ROOT)/shared/log/run_stats.c $(ECU_ROOT)/app/logging/ecu_rtos_log.c $(ECU_ROOT)/drivers/can_rx_queue.c $(ECU_ROOT)/app/logging/log_feed.c $(ECU_ROOT)/app/logging/ecu_log_row.c \
	$(ECU_ROOT)/shared/diag/chip_supply.c \
	$(ECU_ROOT)/drivers/storage/sdcard_service.c \
	$(ECU_ROOT)/board/FATFS/Target/user_diskio_spi.c \
	$(ECU_ROOT)/board/FATFS/Target/user_diskio.c \
	$(ECU_ROOT)/drivers/ams_link/ams.c $(ECU_ROOT)/drivers/ams_link/ams_power_consumer.c \
	$(FATFS_ROOT)/ff.c $(FATFS_ROOT)/diskio.c $(FATFS_ROOT)/ff_gen_drv.c \
	$(FATFS_ROOT)/option/syscall.c
LOGGER_STORAGE_BIN := $(BUILD_DIR)/logger_storage_test

CALIBRATION_ARTIFACT_SRC := power/calibration_artifact_test.c \
	$(ECU_ROOT)/logic/torque/ecu_pack_current_calibration.c \
	$(ECU_ROOT)/logic/torque/ecu_pack_current_model.c
CALIBRATION_ARTIFACT_BIN := $(BUILD_DIR)/calibration_artifact_test

CROSS_STRESS_SRC := stress/ecu_cross_module_stress.c support/fake_hal.c \
	$(ECU_ROOT)/drivers/sensors/map.c \
	$(ECU_ROOT)/drivers/sensors/poten.c \
	$(ECU_ROOT)/drivers/sensors/pressure_sensor.c \
	$(ECU_ROOT)/drivers/outputs/pwm.c \
	$(ECU_ROOT)/drivers/sensors/flow_sensor.c \
	$(ECU_ROOT)/app/cli.c \
	$(ECU_ROOT)/drivers/canbus.c $(CORE_SRC)
CROSS_STRESS_BIN := $(BUILD_DIR)/ecu_cross_module_stress

CURRENT_MODEL_VECTOR_SRC := power/current_model_vector_dump.c \
	$(ECU_ROOT)/logic/torque/ecu_pack_current_model.c
CURRENT_MODEL_VECTOR_BIN := $(BUILD_DIR)/current_model_vector_dump
PYTHON ?= python3
AMS_ROOT ?=
AMS_COMPAT_CFLAGS := \
	-DSTM32F767xx -DUSE_HAL_DRIVER -DAMS_HOST_TEST=1 \
	-Wno-pointer-to-int-cast -Wno-int-to-pointer-cast \
	-I$(AMS_ROOT) \
	-I$(AMS_ROOT)/board/Core/Inc \
	-I$(AMS_ROOT)/board/Drivers/CMSIS/Include \
	-I$(AMS_ROOT)/board/Drivers/CMSIS/Device/ST/STM32F7xx/Include \
	-I$(AMS_ROOT)/board/Drivers/STM32F7xx_HAL_Driver/Inc \
	-I$(AMS_ROOT)/board/Drivers/STM32F7xx_HAL_Driver/Inc/Legacy \
	-I$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/include \
	-I$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 \
	-I$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1
LEGACY_AMS_GATE_FLAG := -DAMS_POWER_AUTHORITY_REQUIRED_FOR_TORQUE=0

.PHONY: can-messages-test help clean unit test drivers board-integration prevehicle-sil prevehicle-ci sdcard-service calibration-artifact cross-stress stress-system stress stress-long torque-clamp rev7-invariants bundle-availability residual-monitor elapsed-timer current-model-differential power-consumer power-integration power-golden power-source-compat system-sil asan ubsan analyze clang-analyze profile-gates static-allocation-gate residual-authority-gate current-model-evidence-gate host-test-manifest-gate task-contract-gate fault-path-gate sdcard-contract-gate data-logger-contract-gate data-logger-build-gate can-v4-contract-gate can-clock-contract-gate ci clang-ci make-build-dir list

help:
	@echo "Targets:"
	@echo "  make unit       Build and run focused ECU unit tests"
	@echo "  make test       Build and run ECU host regression tests"
	@echo "  make drivers    Run analog, PWM, flow, CLI, UART, IMU, and CAN driver tests"
	@echo "  make board-integration Run board_init wiring/integration tests with fake HAL"
	@echo "  make sdcard-service Run deterministic FatFs/SD service fault-injection tests"
	@echo "  make calibration-artifact Verify checked-in current calibration stays non-authoritative"
	@echo "  make torque-clamp Build and run torque/current clamp contract tests"
	@echo "  make rev7-invariants Run independent Revision 7 invariant probe"
	@echo "  make bundle-availability Enforce dropped-bundle outage budgets"
	@echo "  make residual-monitor Build and run pack-current residual monitor tests"
	@echo "  make elapsed-timer Build and run exact plausibility timing boundary tests"
	@echo "  make current-model-differential Run independent Python/C model vectors"
	@echo "  make power-consumer Run AMS power protocol v2 conformance tests"
	@echo "  make power-integration Run ECU AMS parser/torque-gate integration tests"
	@echo "  make power-golden Run AMS v0.3.6 producer-generated golden-vector test"
	@echo "  make power-source-compat AMS_ROOT=/path/to/AMS Compile the live AMS producer against the ECU consumer"
	@echo "  make system-sil Build and run ECU system SIL/fault-injection tests"
	@echo "  make prevehicle-sil Run authority/logger/CAN negative-authority SIL"
	@echo "  make prevehicle-ci Run full CI + sanitizers + long stress for pre-vehicle review"
	@echo "  make cross-stress Run 200k cross-module deterministic stress cycles"
	@echo "  make stress     Run extended system SIL plus cross-module stress"
	@echo "  make stress-long Run 250k system SIL fuzz and 2M cross-module cycles"
	@echo "  make asan       Run all host tests with AddressSanitizer + UBSan"
	@echo "  make ubsan      Run all host tests with UBSan only"
	@echo "  make analyze    Run GCC analyzer on host-testable ECU code"
	@echo "  make profile-gates Verify bench/vehicle build interlocks"
	@echo "  make static-allocation-gate Reject dynamic application RTOS objects"
	@echo "  make host-test-manifest-gate Require every firmware source file to declare coverage"
	@echo "  make task-contract-gate Verify all ten tasks are static and startup-gated"
	@echo "  make fault-path-gate Verify CPU faults force outputs safe before trapping"
	@echo "  make sdcard-contract-gate Verify SPI/FAT32/no-card static contracts"
	@echo "  make data-logger-contract-gate Verify logger ISR/filesystem/safety contracts"
	@echo "  make data-logger-build-gate Syntax-compile the production logger with host stubs"
	@echo "  make can-v4-contract-gate Verify DER26-CAN-V4 IDs/filter/commit/feedback contracts"
	@echo "  make can-clock-contract-gate Verify 1M/500k/250k HSE-derived CAN timing"
	@echo "  make derflash-test Run the USB update tool against a fake serial port"
	@echo "  make torque-chain Run torque_chain.c against the frozen code it came from"
	@echo "  make torque-compare OLD=<ECU folder> Compare every inverter message with another version"
	@echo "  make ci         Run unit, regression, power protocol, SIL, gates, and analyzer targets"
	@echo "  make kernel-test Run the real FreeRTOS kernel in the emulator (qemu-system-arm)"
	@echo "  make clean      Remove build outputs"

make-build-dir:
	mkdir -p $(BUILD_DIR)

unit: make-build-dir fast-current ams-cell-info characterization-limiter torque-path limiter-sim
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) $(UNIT_SRC) -o $(UNIT_BIN) $(LDLIBS)
	$(UNIT_BIN)
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) unit/pedal_event_test.c ../logic/pedals/ecu_pedal_event.c ../drivers/sensors/poten.c ../drivers/sensors/map.c ../logic/faults/ecu_safety.c -o build/pedal_event_test $(LDLIBS)
	build/pedal_event_test

drivers: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) $(DRIVER_SRC) -o $(DRIVER_BIN) $(LDLIBS)
	$(DRIVER_BIN)

board-integration: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) \
		$(BOARD_INTEGRATION_SRC) -o $(BOARD_INTEGRATION_BIN) $(LDLIBS)
	$(BOARD_INTEGRATION_BIN)
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) -DECU_COOLANT_FLOW_SENSOR_REQUIRED=0 \
		$(BOARD_INTEGRATION_SRC) -o $(BOARD_INTEGRATION_BIN)-no-flow $(LDLIBS)
	$(BOARD_INTEGRATION_BIN)-no-flow

sdcard-service: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(STORAGE_CFLAGS) $(SDCARD_SERVICE_SRC) \
		-o $(SDCARD_SERVICE_BIN) $(LDLIBS)
	$(SDCARD_SERVICE_BIN)

reg-check-test: make-build-dir
	$(CC) -std=c11 -Wall -Wextra -Werror -I$(ECU_ROOT) unit/reg_check_test.c $(ECU_ROOT)/shared/log/reg_check.c -o $(BUILD_DIR)/reg_check_test
	$(BUILD_DIR)/reg_check_test

i2c-bus-test: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) unit/i2c_bus_test.c -o $(BUILD_DIR)/i2c_bus_test
	$(BUILD_DIR)/i2c_bus_test

pin-log-test: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) unit/pin_log_test.c support/rtos_log_stub.c $(ECU_ROOT)/app/logging/ecu_pin_log.c -o $(BUILD_DIR)/pin_log_test
	$(BUILD_DIR)/pin_log_test

# Random CAN frames into the message readers of the receive interrupt, with both
# checkers. About 20 s.
CAN_FUZZ_SECONDS ?= 15
HAL_ROOT := $(ECU_ROOT)/board/Drivers
RTOS_ROOT := $(ECU_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source
CAN_FUZZ_SRC := unit/can_fuzz_test.c $(ECU_ROOT)/board/Core/Src/stm32f7xx_it.c \
	$(ECU_ROOT)/drivers/ams_link/ams.c $(ECU_ROOT)/drivers/ams_link/ams_power_consumer.c $(ECU_ROOT)/drivers/cm200.c \
	$(ECU_ROOT)/app/logging/ecu_event_log.c $(ECU_ROOT)/app/update/ecu_ams_link.c $(ECU_ROOT)/shared/boot/dfu_shared.c \
	$(ECU_ROOT)/shared/log/crash_log.c $(ECU_ROOT)/shared/log/reg_check.c $(ECU_ROOT)/shared/log/run_stats.c \
	$(ECU_ROOT)/app/values_table.c $(ECU_ROOT)/shared/values/values.c support/rtos_log_stub.c \
	$(ECU_ROOT)/app/tasks/can_rx_task.c $(ECU_ROOT)/drivers/can_rx_queue.c
can-fuzz-test: make-build-dir
	$(CC) -std=gnu11 -g -O1 -Wall -Wextra -Wno-unused-parameter -Wno-unused-function -Wno-missing-field-initializers \
		-Wno-pointer-to-int-cast -Wno-int-to-pointer-cast -fsanitize=address,undefined -fno-sanitize-recover=all \
		-fno-omit-frame-pointer -ffunction-sections -fdata-sections -DconfigUSE_NEWLIB_REENTRANT=0 -DUSE_HAL_DRIVER \
		-DSTM32F767xx -DECU_BUILD_PROFILE=0 -I$(ECU_ROOT) -I$(ECU_ROOT)/board/Core/Inc -I$(ECU_ROOT)/board/FATFS/App \
		-I$(ECU_ROOT)/board/FATFS/Target -I$(ECU_ROOT)/board/Middlewares/Third_Party/FatFs/src \
		-I$(HAL_ROOT)/STM32F7xx_HAL_Driver/Inc -I$(HAL_ROOT)/STM32F7xx_HAL_Driver/Inc/Legacy \
		-I$(HAL_ROOT)/CMSIS/Device/ST/STM32F7xx/Include -I$(HAL_ROOT)/CMSIS/Include -I$(RTOS_ROOT)/include \
		-I$(RTOS_ROOT)/CMSIS_RTOS_V2 -I$(RTOS_ROOT)/portable/GCC/ARM_CM7/r0p1 -include unit/can_fuzz_host.h \
		$(CAN_FUZZ_SRC) -Wl,--gc-sections -o $(BUILD_DIR)/can_fuzz_test $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(BUILD_DIR)/can_fuzz_test 1 $(CAN_FUZZ_SECONDS)

# can/messages.toml against the receiver of the ECU
can-messages-test: make-build-dir
	$(CC) $(CFLAGS_COMMON) -O2 unit/can_messages_test.c $(CORE_SRC) -o $(BUILD_DIR)/can_messages_test $(LDLIBS)
	$(BUILD_DIR)/can_messages_test

# Timeline, late cycles and mutex waits, and the tools that show them.
rtos-log-test: make-build-dir
	$(CC) -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -Iunit/rtos_log_include -I$(ECU_ROOT) \
		unit/rtos_log_test.c -o $(BUILD_DIR)/rtos_log_test
	$(BUILD_DIR)/rtos_log_test $(BUILD_DIR)/timeline.bin
	$(PYTHON) -B tools/test_timeline.py $(REPO_ROOT) $(BUILD_DIR)/timeline.bin

# The real FreeRTOS kernel on an emulated Cortex-M7. Needs qemu-system-arm and the ARM
# compiler, so it runs with the firmware build and not in `ci`.
.PHONY: kernel-test
kernel-test: make-build-dir
	bash kernel/run.sh $(BUILD_DIR)/kernel
	$(PYTHON) -B $(REPO_ROOT)/Tools/logs/timeline.py $(BUILD_DIR)/kernel/kernel_timeline.bin

# Crash record through a reset and a power-off.
ecu-crash-test: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) unit/ecu_crash_test.c \
		$(ECU_ROOT)/shared/log/crash_log.c -o $(BUILD_DIR)/ecu_crash_test $(LDLIBS)
	$(BUILD_DIR)/ecu_crash_test

# The real logger, FatFs and SD driver on a simulated card.
logger-storage-test: make-build-dir
	$(CC) $(CFLAGS_COMMON) -O2 -Wno-error -w $(LEGACY_AMS_GATE_FLAG) -DECU_HOST_TEST=1 \
		-Istorage/sdsim_include $(STORAGE_CFLAGS) -include storage/sdsim_include/main.h \
		-DCHIP_SUPPLY_HOST_TEST $(LOGGER_STORAGE_SRC) -o $(LOGGER_STORAGE_BIN) $(LDLIBS)
	$(LOGGER_STORAGE_BIN)
	$(CC) $(CFLAGS_COMMON) -O2 -Wno-error -w $(LEGACY_AMS_GATE_FLAG) -DECU_HOST_TEST=1 -DECU_CRASH_DUMP=1 \
		-Istorage/sdsim_include $(STORAGE_CFLAGS) -include storage/sdsim_include/main.h \
		-DCHIP_SUPPLY_HOST_TEST $(LOGGER_STORAGE_SRC) -o $(LOGGER_STORAGE_BIN)_dump $(LDLIBS)
	$(LOGGER_STORAGE_BIN)_dump

calibration-artifact: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(CALIBRATION_ARTIFACT_SRC) \
		-o $(CALIBRATION_ARTIFACT_BIN) $(LDLIBS)
	$(CALIBRATION_ARTIFACT_BIN)

torque-clamp: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(TORQUE_CLAMP_SRC) -o $(TORQUE_CLAMP_BIN) $(LDLIBS)
	$(TORQUE_CLAMP_BIN)

rev7-invariants: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(REV7_INVARIANT_SRC) -o $(REV7_INVARIANT_BIN) $(LDLIBS)
	$(REV7_INVARIANT_BIN)

bundle-availability: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(BUNDLE_AVAILABILITY_SRC) -o $(BUNDLE_AVAILABILITY_BIN) $(LDLIBS)
	$(BUNDLE_AVAILABILITY_BIN)

ams-why-decode: make-build-dir
	$(CC) $(CFLAGS_COMMON) power/ams_why_decode_test.c $(CORE_SRC) -o $(BUILD_DIR)/ams_why_decode_tests $(LDLIBS)
	$(BUILD_DIR)/ams_why_decode_tests

.PHONY: fault-rig
fault-rig: make-build-dir
	bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/ecu_rig
	python3 rig/run_rig.py $(BUILD_DIR)/ecu_rig 300
	RIG_BUILD=drive bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/ecu_rig_drive
	python3 rig/run_rig.py $(BUILD_DIR)/ecu_rig_drive 300 drive
	RIG_RELAXED=1 bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/ecu_rig_relaxed
	python3 rig/run_rig.py $(BUILD_DIR)/ecu_rig_relaxed 300 relaxed
	RIG_RELAXED=1 RIG_BUILD=drive bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/ecu_rig_drive_relaxed
	python3 rig/run_rig.py $(BUILD_DIR)/ecu_rig_drive_relaxed 300 drive relaxed

# Same inverter messages as another version: make torque-compare OLD=/tmp/old/ECU
.PHONY: torque-compare torque-compare-test
torque-compare:
	@test -n "$(OLD)" || (echo "ERROR: set OLD to the ECU folder of the old version"; exit 1)
	$(PYTHON) rig/compare_builds.py $(OLD) $(ECU_ROOT)
torque-compare-test:
	$(PYTHON) rig/compare_builds.py --self-test

# The log gives every torque cut the right name
.PHONY: torque-log
torque-log: make-build-dir
	bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/torque_log_wheels
	RIG_BUILD=drive bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/torque_log_drive
	$(PYTHON) rig/torque_log_test.py $(BUILD_DIR)/torque_log_wheels 90
	$(PYTHON) rig/torque_log_test.py $(BUILD_DIR)/torque_log_drive 90 drive

# The ECU's values for a logger on the bus: rates, values, and never in the way of a torque command
.PHONY: broadcast
broadcast: make-build-dir
	RIG_BROADCAST=1 bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/broadcast_wheels
	RIG_BROADCAST=1 RIG_BUILD=drive bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/broadcast_drive
	$(PYTHON) rig/broadcast_test.py $(BUILD_DIR)/broadcast_wheels
	$(PYTHON) rig/broadcast_test.py $(BUILD_DIR)/broadcast_drive

.PHONY: torque-path
torque-path: make-build-dir
	bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/torque_path_test torque_path_test.c
	$(BUILD_DIR)/torque_path_test

# torque_chain.c against the frozen code it came from, in the three vehicle profiles
VEHICLE_FLAGS := -DECU_BUILD_PROFILE=1 -DECU_BSPD_INTERFACE_3V3_VALIDATED=1 $(patsubst %,-DECU_%_VALIDATED=1,CM200_CAN_CONTRACT \
	AMS_POWER_CLAMP PINMAP APPS_CALIBRATION BSE_CALIBRATION DISCRETE_INPUTS AMS_PROTOCOL COOLING RTOS_MEMORY WCET CAN_LOAD WATCHDOG SAFE_OUTPUTS)
TORQUE_CHAIN_SRC := power/torque_chain_test.c $(ECU_ROOT)/logic/torque/torque_chain.c $(ECU_ROOT)/logic/torque/ecu_characterization_limiter.c \
	$(ECU_ROOT)/logic/pedals/ecu_pedal_event.c $(ECU_ROOT)/logic/faults/ecu_safety.c $(POWER_MODEL_SRC)
TORQUE_CHAIN_wheels := -DECU_AMS_SEGMENT_COUNT=4 -DECU_WHEELS_UP_60S=1 -DECU_WHEELS_UP_CHARACTERIZATION=1
TORQUE_CHAIN_drive := -DECU_AMS_SEGMENT_COUNT=4 -DECU_DRIVE_60S=1 -DECU_CURRENT_LIMITER_VALIDATED=1 -DECU_INVERTER_RESTART_VALIDATED=1
TORQUE_CHAIN_model := -DECU_CURRENT_MODEL_VALIDATED=1 -DECU_CURRENT_RESIDUAL_VALIDATED=1 \
	-DECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A=10u -DECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A=10u
TORQUE_CHAIN_RUNS ?= 2000000
.PHONY: torque-chain torque-chain-wheels torque-chain-drive torque-chain-model
torque-chain: torque-chain-wheels torque-chain-drive torque-chain-model
torque-chain-wheels torque-chain-drive torque-chain-model: torque-chain-%: make-build-dir
	$(CC) $(CFLAGS_COMMON) -O2 -Wno-unused-function $(VEHICLE_FLAGS) $(TORQUE_CHAIN_$*) $(TORQUE_CHAIN_SRC) -o $(BUILD_DIR)/torque_chain_test_$* $(LDLIBS)
	$(BUILD_DIR)/torque_chain_test_$* $(TORQUE_CHAIN_RUNS)

.PHONY: limiter-sim
limiter-sim: make-build-dir
	bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/limiter_sim limiter_sim.c
	$(BUILD_DIR)/limiter_sim check
	RIG_BUILD=drive bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/limiter_sim_drive limiter_sim.c
	$(BUILD_DIR)/limiter_sim_drive check

.PHONY: fast-current
fast-current: make-build-dir
	$(CC) $(CFLAGS_COMMON) power/fast_current_test.c $(CORE_SRC) -o $(BUILD_DIR)/fast_current_tests $(LDLIBS)
	$(BUILD_DIR)/fast_current_tests
	$(CC) $(CFLAGS_COMMON) power/rtd_hold_test.c $(ECU_ROOT)/logic/faults/ecu_safety.c -o $(BUILD_DIR)/rtd_hold_tests $(LDLIBS)
	$(BUILD_DIR)/rtd_hold_tests

.PHONY: ams-cell-info
ams-cell-info: make-build-dir
	$(CC) $(CFLAGS_COMMON) power/ams_cell_info_test.c $(CORE_SRC) -o $(BUILD_DIR)/ams_cell_info_tests $(LDLIBS)
	$(BUILD_DIR)/ams_cell_info_tests
	$(CC) $(CFLAGS_COMMON) power/ams_chip_reset_test.c $(CORE_SRC) -o $(BUILD_DIR)/ams_chip_reset_tests $(LDLIBS)
	$(BUILD_DIR)/ams_chip_reset_tests

characterization-limiter: make-build-dir
	$(CC) $(CFLAGS_COMMON) power/characterization_limiter_test.c $(ECU_ROOT)/logic/torque/ecu_characterization_limiter.c -o $(BUILD_DIR)/characterization_limiter_tests $(LDLIBS)
	$(BUILD_DIR)/characterization_limiter_tests

residual-monitor: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(RESIDUAL_MONITOR_SRC) -o $(RESIDUAL_MONITOR_BIN) $(LDLIBS)
	$(RESIDUAL_MONITOR_BIN)

elapsed-timer: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(ELAPSED_TIMER_SRC) -o $(ELAPSED_TIMER_BIN) $(LDLIBS)
	$(ELAPSED_TIMER_BIN)

ci: acc-task-test
.PHONY: acc-task-test
acc-task-test: make-build-dir
	$(CC) -Iinclude $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) unit/acc_task_test.c -o $(BUILD_DIR)/acc_task_test $(LDLIBS)
	$(BUILD_DIR)/acc_task_test

current-model-differential: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(CURRENT_MODEL_VECTOR_SRC) -o $(CURRENT_MODEL_VECTOR_BIN) $(LDLIBS)
	$(PYTHON) $(REPO_ROOT)/sim/models/current_model/differential_check.py $(CURRENT_MODEL_VECTOR_BIN)

power-consumer: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(POWER_CONSUMER_SRC) -o $(POWER_CONSUMER_BIN) $(LDLIBS)
	$(POWER_CONSUMER_BIN)

power-integration: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(POWER_INTEGRATION_SRC) -o $(POWER_INTEGRATION_BIN) $(LDLIBS)
	$(POWER_INTEGRATION_BIN)

power-golden: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(POWER_GOLDEN_SRC) -o $(POWER_GOLDEN_BIN) $(LDLIBS)
	$(POWER_GOLDEN_BIN)


power-source-compat: make-build-dir
	@test -n "$(AMS_ROOT)" || \
		(echo "ERROR: set AMS_ROOT to the AMS firmware directory"; exit 1)
	@test -f "$(AMS_ROOT)/logic/power_limit/ams_power_can.c" || \
		(echo "ERROR: AMS_ROOT does not contain logic/power_limit/ams_power_can.c"; exit 1)
	$(CC) $(AMS_COMPAT_CFLAGS) $(CFLAGS_COMMON) \
		$(POWER_SOURCE_COMPAT_SRC) \
		$(AMS_ROOT)/logic/power_limit/ams_power_can.c \
		-o $(POWER_SOURCE_COMPAT_BIN) $(LDLIBS)
	$(POWER_SOURCE_COMPAT_BIN)

WHEELS_SIL_SRC := system/wheels_up_sil.c $(CORE_SRC) \
	$(ECU_ROOT)/logic/torque/ecu_pack_current_calibration.c \
	$(ECU_ROOT)/logic/torque/ecu_pack_current_model.c \
	$(ECU_ROOT)/logic/torque/ecu_current_residual_monitor.c
.PHONY: ams-topology-test power-source-compat-60s wheels-up-sil-build
wheels-up-sil-build: make-build-dir
	$(CC) $(CFLAGS_COMMON) -DECU_AMS_SEGMENT_COUNT=4 $(WHEELS_SIL_SRC) \
		-o $(BUILD_DIR)/ecu_wheels_up_sil $(LDLIBS)

ifneq ($(filter wheels-up-stm32-sil,$(MAKECMDGOALS)),)
SIL_COMMON ?= ../../../DER26-AMS/sim/sil
include $(SIL_COMMON)/arm.mk
endif
.PHONY: wheels-up-stm32-sil
wheels-up-stm32-sil: make-build-dir
	$(SIL_CC) $(filter-out -O0,$(CFLAGS_COMMON)) $(SIL_ARM_FLAGS) -DECU_AMS_SEGMENT_COUNT=4 \
		$(WHEELS_SIL_SRC) "$(SIL_COMMON)/startup.c" $(SIL_LINK_FLAGS) \
		-Wl,-Map,"$(BUILD_DIR)/DER26-ECU-60S-WHEELS-UP-SIL.map" \
		-o "$(BUILD_DIR)/DER26-ECU-60S-WHEELS-UP-SIL.elf" $(LDLIBS)

ams-topology-test: make-build-dir
	$(CC) $(CFLAGS_COMMON) power/ams_topology_test.c $(CORE_SRC) -o $(BUILD_DIR)/ams_topology_75s $(LDLIBS)
	$(BUILD_DIR)/ams_topology_75s
	$(CC) $(CFLAGS_COMMON) -DECU_AMS_SEGMENT_COUNT=4 power/ams_topology_test.c $(CORE_SRC) -o $(BUILD_DIR)/ams_topology_60s $(LDLIBS)
	$(BUILD_DIR)/ams_topology_60s

power-source-compat-60s: CFLAGS_COMMON += -DECU_AMS_SEGMENT_COUNT=4
power-source-compat-60s: power-source-compat

test: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) $(SRC) -o $(BIN) $(LDLIBS)
	$(BIN)

system-sil: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) $(SIL_SRC) -o $(SIL_BIN) $(LDLIBS)
	$(SIL_BIN)

prevehicle-sil: make-build-dir
	$(CC) $(CFLAGS_COMMON) $(PREVEHICLE_SIL_SRC) -o $(PREVEHICLE_SIL_BIN) $(LDLIBS)
	$(PREVEHICLE_SIL_BIN)

cross-stress: make-build-dir
	$(CC) $(CFLAGS_COMMON) -O2 $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) \
		$(CROSS_STRESS_SRC) -o $(CROSS_STRESS_BIN) $(LDLIBS)
	$(CROSS_STRESS_BIN)

stress-system: CFLAGS_COMMON += -DECU_HOST_LONG_FUZZ_CYCLES=50000u
stress-system: system-sil

stress: stress-system cross-stress

stress-long: make-build-dir
	$(CC) $(CFLAGS_COMMON) -O2 -DECU_HOST_LONG_FUZZ_CYCLES=250000u \
		$(LEGACY_AMS_GATE_FLAG) $(SIL_SRC) -o $(SIL_BIN)-long $(LDLIBS)
	$(SIL_BIN)-long
	$(CC) $(CFLAGS_COMMON) -O2 -DECU_CROSS_STRESS_CYCLES=2000000u \
		$(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) $(CROSS_STRESS_SRC) \
		-o $(CROSS_STRESS_BIN)-long $(LDLIBS)
	$(CROSS_STRESS_BIN)-long

asan: make-build-dir
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(POWER_CONSUMER_SRC) -o $(POWER_CONSUMER_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(POWER_CONSUMER_BIN)-asan
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) -fsanitize=address,undefined -fno-omit-frame-pointer $(UNIT_SRC) -o $(UNIT_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(UNIT_BIN)-asan
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) -fsanitize=address,undefined -fno-omit-frame-pointer $(SRC) -o $(BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(BIN)-asan
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) -fsanitize=address,undefined -fno-omit-frame-pointer $(SIL_SRC) -o $(SIL_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(SIL_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(POWER_INTEGRATION_SRC) -o $(POWER_INTEGRATION_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(POWER_INTEGRATION_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(POWER_GOLDEN_SRC) -o $(POWER_GOLDEN_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(POWER_GOLDEN_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(TORQUE_CLAMP_SRC) -o $(TORQUE_CLAMP_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(TORQUE_CLAMP_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(REV7_INVARIANT_SRC) -o $(REV7_INVARIANT_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(REV7_INVARIANT_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(BUNDLE_AVAILABILITY_SRC) -o $(BUNDLE_AVAILABILITY_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(BUNDLE_AVAILABILITY_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(RESIDUAL_MONITOR_SRC) -o $(RESIDUAL_MONITOR_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(RESIDUAL_MONITOR_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(ELAPSED_TIMER_SRC) -o $(ELAPSED_TIMER_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(ELAPSED_TIMER_BIN)-asan

	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) -fsanitize=address,undefined -fno-omit-frame-pointer $(DRIVER_SRC) -o $(DRIVER_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(DRIVER_BIN)-asan
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) -fsanitize=address,undefined -fno-omit-frame-pointer $(BOARD_INTEGRATION_SRC) -o $(BOARD_INTEGRATION_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(BOARD_INTEGRATION_BIN)-asan
	$(CC) $(CFLAGS_COMMON) $(STORAGE_CFLAGS) -fsanitize=address,undefined -fno-omit-frame-pointer $(SDCARD_SERVICE_SRC) -o $(SDCARD_SERVICE_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(SDCARD_SERVICE_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -fsanitize=address,undefined -fno-omit-frame-pointer $(CALIBRATION_ARTIFACT_SRC) -o $(CALIBRATION_ARTIFACT_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(CALIBRATION_ARTIFACT_BIN)-asan
	$(CC) $(CFLAGS_COMMON) -O1 -DECU_CROSS_STRESS_CYCLES=25000u $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) -fsanitize=address,undefined -fno-omit-frame-pointer $(CROSS_STRESS_SRC) -o $(CROSS_STRESS_BIN)-asan $(LDLIBS)
	ASAN_OPTIONS=detect_leaks=0 $(CROSS_STRESS_BIN)-asan

ubsan: make-build-dir
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(POWER_CONSUMER_SRC) -o $(POWER_CONSUMER_BIN)-ubsan $(LDLIBS)
	$(POWER_CONSUMER_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) -fsanitize=undefined -fno-omit-frame-pointer $(UNIT_SRC) -o $(UNIT_BIN)-ubsan $(LDLIBS)
	$(UNIT_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) -fsanitize=undefined -fno-omit-frame-pointer $(SRC) -o $(BIN)-ubsan $(LDLIBS)
	$(BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) -fsanitize=undefined -fno-omit-frame-pointer $(SIL_SRC) -o $(SIL_BIN)-ubsan $(LDLIBS)
	$(SIL_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(POWER_INTEGRATION_SRC) -o $(POWER_INTEGRATION_BIN)-ubsan $(LDLIBS)
	$(POWER_INTEGRATION_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(POWER_GOLDEN_SRC) -o $(POWER_GOLDEN_BIN)-ubsan $(LDLIBS)
	$(POWER_GOLDEN_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(TORQUE_CLAMP_SRC) -o $(TORQUE_CLAMP_BIN)-ubsan $(LDLIBS)
	$(TORQUE_CLAMP_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(REV7_INVARIANT_SRC) -o $(REV7_INVARIANT_BIN)-ubsan $(LDLIBS)
	$(REV7_INVARIANT_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(BUNDLE_AVAILABILITY_SRC) -o $(BUNDLE_AVAILABILITY_BIN)-ubsan $(LDLIBS)
	$(BUNDLE_AVAILABILITY_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(RESIDUAL_MONITOR_SRC) -o $(RESIDUAL_MONITOR_BIN)-ubsan $(LDLIBS)
	$(RESIDUAL_MONITOR_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(ELAPSED_TIMER_SRC) -o $(ELAPSED_TIMER_BIN)-ubsan $(LDLIBS)
	$(ELAPSED_TIMER_BIN)-ubsan

	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) -fsanitize=undefined -fno-omit-frame-pointer $(DRIVER_SRC) -o $(DRIVER_BIN)-ubsan $(LDLIBS)
	$(DRIVER_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) -fsanitize=undefined -fno-omit-frame-pointer $(BOARD_INTEGRATION_SRC) -o $(BOARD_INTEGRATION_BIN)-ubsan $(LDLIBS)
	$(BOARD_INTEGRATION_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) $(STORAGE_CFLAGS) -fsanitize=undefined -fno-omit-frame-pointer $(SDCARD_SERVICE_SRC) -o $(SDCARD_SERVICE_BIN)-ubsan $(LDLIBS)
	$(SDCARD_SERVICE_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -fsanitize=undefined -fno-omit-frame-pointer $(CALIBRATION_ARTIFACT_SRC) -o $(CALIBRATION_ARTIFACT_BIN)-ubsan $(LDLIBS)
	$(CALIBRATION_ARTIFACT_BIN)-ubsan
	$(CC) $(CFLAGS_COMMON) -O1 -DECU_CROSS_STRESS_CYCLES=25000u $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) -fsanitize=undefined -fno-omit-frame-pointer $(CROSS_STRESS_SRC) -o $(CROSS_STRESS_BIN)-ubsan $(LDLIBS)
	$(CROSS_STRESS_BIN)-ubsan

analyze: make-build-dir
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(POWER_CONSUMER_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(BUNDLE_AVAILABILITY_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(UNIT_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(SIL_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(PREVEHICLE_SIL_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(POWER_INTEGRATION_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(POWER_GOLDEN_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(ELAPSED_TIMER_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(REV7_INVARIANT_SRC)
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) -fanalyzer -fsyntax-only $(DRIVER_SRC)
	$(CC) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) -fanalyzer -fsyntax-only $(BOARD_INTEGRATION_SRC)
	$(CC) $(CFLAGS_COMMON) $(STORAGE_CFLAGS) -fanalyzer -fsyntax-only $(SDCARD_SERVICE_SRC)
	$(CC) $(CFLAGS_COMMON) -fanalyzer -fsyntax-only $(CALIBRATION_ARTIFACT_SRC)

DRIVE_60S := -DECU_BUILD_PROFILE=1 -DECU_DRIVE_60S=1 -DECU_AMS_SEGMENT_COUNT=4
DRIVE_60S_GATES := ECU_PINMAP_VALIDATED ECU_APPS_CALIBRATION_VALIDATED ECU_BSE_CALIBRATION_VALIDATED \
	ECU_DISCRETE_INPUTS_VALIDATED ECU_AMS_PROTOCOL_VALIDATED ECU_CURRENT_LIMITER_VALIDATED ECU_INVERTER_RESTART_VALIDATED ECU_COOLING_VALIDATED \
	ECU_RTOS_MEMORY_VALIDATED ECU_WCET_VALIDATED ECU_CAN_LOAD_VALIDATED ECU_WATCHDOG_VALIDATED ECU_SAFE_OUTPUTS_VALIDATED

profile-gates:
	$(CC) $(CFLAGS_COMMON) -DECU_BUILD_PROFILE=0 -fsyntax-only $(CORE_SRC)
	$(CC) $(CFLAGS_COMMON) -DECU_BUILD_PROFILE=2 -fsyntax-only $(CORE_SRC)
	@grep -Eq '^#define ECU_BSPD_INTERFACE_3V3_VALIDATED[[:space:]]+1' ../config/ecu_config.h || \
		(echo "ERROR: corrected BSPD 3.3 V interface evidence is not recorded in this hardware-revision package"; exit 1)
	@echo "PASS corrected BSPD interface is recorded as validated for this package"
	@err=$$(mktemp); \
	if $(CC) $(CFLAGS_COMMON) -DECU_BUILD_PROFILE=1 -fsyntax-only $(CORE_SRC) >/dev/null 2>$$err; then \
		echo "ERROR: vehicle profile compiled without CM200 contract acknowledgement"; rm -f $$err; exit 1; \
	elif ! grep -q "Vehicle profile requires validated CM200" $$err; then \
		echo "ERROR: vehicle profile failed for an unexpected reason"; cat $$err; rm -f $$err; exit 1; \
	else \
		echo "PASS vehicle profile is locked without CM200 contract acknowledgement"; rm -f $$err; \
	fi
	@err=$$(mktemp); \
	if $(CC) $(CFLAGS_COMMON) -DECU_BUILD_PROFILE=1 -DECU_BSPD_INTERFACE_3V3_VALIDATED=1 \
		-DECU_CM200_CAN_CONTRACT_VALIDATED=1 -fsyntax-only $(CORE_SRC) >/dev/null 2>$$err; then \
		echo "ERROR: vehicle profile compiled without AMS power-clamp validation evidence"; rm -f $$err; exit 1; \
	elif ! grep -q "Vehicle profile requires validation evidence for the conservative AMS DCL/CCL torque clamp" $$err; then \
		echo "ERROR: vehicle profile failed for an unexpected reason"; cat $$err; rm -f $$err; exit 1; \
	else \
		echo "PASS vehicle profile is locked without AMS power-clamp validation evidence"; rm -f $$err; \
	fi
	@err=$$(mktemp); \
	if $(CC) $(CFLAGS_COMMON) -DECU_BUILD_PROFILE=1 -DECU_BSPD_INTERFACE_3V3_VALIDATED=1 \
		-DECU_CM200_CAN_CONTRACT_VALIDATED=1 -DECU_AMS_POWER_CLAMP_VALIDATED=1 \
		-fsyntax-only $(CORE_SRC) >/dev/null 2>$$err; then \
		echo "ERROR: vehicle profile compiled without complete subsystem release evidence"; rm -f $$err; exit 1; \
	elif ! grep -Fq "Vehicle release evidence missing for " $$err; then \
		echo "ERROR: vehicle profile failed for an unexpected reason"; cat $$err; rm -f $$err; exit 1; \
	else \
		echo "PASS vehicle profile is locked without complete subsystem evidence"; rm -f $$err; \
	fi
	@err=$$(mktemp); \
	if $(CC) $(CFLAGS_COMMON) -DECU_BUILD_PROFILE=1 -DECU_BSPD_INTERFACE_3V3_VALIDATED=1 \
		-DECU_CM200_CAN_CONTRACT_VALIDATED=1 -DECU_AMS_POWER_CLAMP_VALIDATED=1 \
		-DECU_PINMAP_VALIDATED=1 -DECU_APPS_CALIBRATION_VALIDATED=1 \
		-DECU_BSE_CALIBRATION_VALIDATED=1 -DECU_DISCRETE_INPUTS_VALIDATED=1 \
		-DECU_AMS_PROTOCOL_VALIDATED=1 -DECU_CURRENT_MODEL_VALIDATED=1 \
		-DECU_CURRENT_RESIDUAL_VALIDATED=1 -DECU_COOLING_VALIDATED=1 \
		-DECU_RTOS_MEMORY_VALIDATED=1 -DECU_WCET_VALIDATED=1 \
		-DECU_CAN_LOAD_VALIDATED=1 -DECU_WATCHDOG_VALIDATED=1 \
		-DECU_SAFE_OUTPUTS_VALIDATED=1 \
		-DECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A=10u \
		-DECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A=10u \
		-fsyntax-only $(CORE_SRC) >/dev/null 2>$$err; then \
		echo "PASS fully acknowledged vehicle profile parses after cooling implementation"; rm -f $$err; \
	else \
		echo "ERROR: fully acknowledged vehicle profile failed"; cat $$err; rm -f $$err; exit 1; \
	fi
	@err=$$(mktemp); \
	if $(CC) $(CFLAGS_COMMON) $(DRIVE_60S) -DECU_BSPD_INTERFACE_3V3_VALIDATED=0 -fsyntax-only $(CORE_SRC) >/dev/null 2>$$err; then \
		echo "ERROR: the driving build compiled without evidence"; rm -f $$err; exit 1; \
	fi; \
	for gate in "BSPD-OK" "CM200 broadcast" "DCL/CCL torque clamp" $(DRIVE_60S_GATES); do \
		grep -q "$$gate" $$err || { echo "ERROR: the driving build does not ask for $$gate"; rm -f $$err; exit 1; }; \
	done; echo "PASS driving build is locked and names all 16 open flags"; rm -f $$err
	$(CC) $(CFLAGS_COMMON) $(DRIVE_60S) $(DRIVE_60S_GATES:%=-D%=1) -DECU_CM200_CAN_CONTRACT_VALIDATED=1 \
		-DECU_AMS_POWER_CLAMP_VALIDATED=1 -fsyntax-only $(CORE_SRC)
	@! $(CC) $(CFLAGS_COMMON) $(DRIVE_60S) $(DRIVE_60S_GATES:%=-D%=1) -DECU_CM200_CAN_CONTRACT_VALIDATED=1 \
		-DECU_AMS_POWER_CLAMP_VALIDATED=1 -DECU_APPS_MISMATCH_WARN_ONLY=1 -fsyntax-only $(CORE_SRC) 2>/dev/null || \
		(echo "ERROR: the driving build accepts a pedal mismatch warning"; exit 1)

clang-analyze: make-build-dir
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(POWER_CONSUMER_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(BUNDLE_AVAILABILITY_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(UNIT_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(SIL_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(PREVEHICLE_SIL_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(POWER_INTEGRATION_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(POWER_GOLDEN_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(TORQUE_CLAMP_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(RESIDUAL_MONITOR_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(ELAPSED_TIMER_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(REV7_INVARIANT_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) $(CLANG_ANALYZE_FLAGS) $(DRIVER_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(HOST_STUB_CFLAGS) $(LEGACY_AMS_GATE_FLAG) $(CLANG_ANALYZE_FLAGS) $(BOARD_INTEGRATION_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(STORAGE_CFLAGS) $(CLANG_ANALYZE_FLAGS) $(SDCARD_SERVICE_SRC)
	$(CLANG) $(CFLAGS_COMMON) $(CLANG_ANALYZE_FLAGS) $(CALIBRATION_ARTIFACT_SRC)

residual-authority-gate:
	bash tools/check_residual_authority_gate.sh $(ECU_ROOT)

current-model-evidence-gate:
	bash tools/check_current_model_evidence_gate.sh $(ECU_ROOT)

host-test-manifest-gate:
	$(PYTHON) tools/check_host_test_manifest.py $(ECU_ROOT)

task-contract-gate:
	$(PYTHON) tools/check_task_contract.py $(ECU_ROOT)

fault-path-gate:
	$(PYTHON) tools/check_fault_path_gate.py $(ECU_ROOT)

sdcard-contract-gate:
	$(PYTHON) tools/check_sdcard_contract.py $(ECU_ROOT)

data-logger-contract-gate:
	$(PYTHON) tools/check_data_logger_contract.py $(ECU_ROOT)

data-logger-build-gate:
	$(CC) $(CFLAGS_COMMON) $(LEGACY_AMS_GATE_FLAG) $(STORAGE_CFLAGS) \
		-Istorage/sdsim_include -include storage/sdsim_include/main.h -include include/cmsis_os.h -fsyntax-only \
		$(ECU_ROOT)/app/logging/ecu_data_logger.c $(ECU_ROOT)/app/logging/ecu_log_row.c

can-v4-contract-gate:
	$(PYTHON) tools/check_can_v4_contract.py $(ECU_ROOT)

can-clock-contract-gate:
	$(PYTHON) tools/check_can_clock_contract.py $(ECU_ROOT)
	$(PYTHON) -m py_compile $(REPO_ROOT)/Tools/logs/decode_can_log.py
	$(PYTHON) tools/test_can_log_decoder.py $(REPO_ROOT)
	$(PYTHON) -B tools/test_log_tools.py $(REPO_ROOT)
	$(PYTHON) -B tools/test_plot_signals.py $(REPO_ROOT)
	$(PYTHON) -B tools/test_fault_snapshot.py $(REPO_ROOT)
	$(PYTHON) -B tools/test_telemetry.py $(REPO_ROOT)
	$(PYTHON) tools/test_inverter_restart.py $(REPO_ROOT)
	$(PYTHON) tools/test_torque_step_lag.py $(REPO_ROOT)

# The laptop tool, Tools/live
.PHONY: der-live-test
der-live-test:
	$(PYTHON) -B tools/test_der_live.py $(REPO_ROOT)
	$(PYTHON) -B tools/test_der_ask.py $(REPO_ROOT)

# The table of named values that a laptop can read, shared/values
.PHONY: values-test
values-test: | make-build-dir
	$(CC) -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I$(ECU_ROOT) \
		unit/values_test.c $(ECU_ROOT)/shared/values/values.c -o $(BUILD_DIR)/values_test
	$(BUILD_DIR)/values_test
	$(CC) -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I$(ECU_ROOT) -DDER_BENCH_HOLDS=1 \
		unit/values_test.c $(ECU_ROOT)/shared/values/values.c -o $(BUILD_DIR)/values_test_bench
	$(BUILD_DIR)/values_test_bench

# The ECU's own table, asked for as fast as possible in the simulated car
.PHONY: values-rig-test
values-rig-test: | make-build-dir
	RIG_BUILD=drive RIG_RELAXED=1 bash rig/build.sh $(ECU_ROOT) $(BUILD_DIR)/values_drive
	$(PYTHON) rig/values_test.py $(BUILD_DIR)/values_drive

.PHONY: derflash-test
derflash-test:
	$(PYTHON) $(REPO_ROOT)/Tools/flash/test_derflash.py

static-allocation-gate:
	@! grep -R -n -E 'xTaskCreate\(' $(ECU_ROOT)/app/tasks $(ECU_ROOT)/app/cli $(ECU_ROOT)/app/app.c || \
		(echo "ERROR: dynamic task creation found"; exit 1)
	@! grep -R -n -E 'xQueueCreate\(' $(FIRMWARE_DIRS) || \
		(echo "ERROR: dynamic queue creation found"; exit 1)
	@! grep -R -n -E 'osMutexNew\(NULL\)' $(FIRMWARE_DIRS) || \
		(echo "ERROR: mutex without static control-block attributes found"; exit 1)
	@test $$(grep -R -h -E 'xTaskCreateStatic\(' $(ECU_ROOT)/app/tasks/*.c $(ECU_ROOT)/app/cli/*.c | wc -l) -eq 11 || \
		(echo "ERROR: expected 11 statically created application tasks"; exit 1)
	@grep -q 'configSUPPORT_DYNAMIC_ALLOCATION[[:space:]]*0' $(ECU_ROOT)/board/Core/Inc/FreeRTOSConfig.h || \
		(echo "ERROR: FreeRTOS dynamic allocation remains enabled"; exit 1)
	@echo "PASS ECU application RTOS objects are statically allocated"

ci: can-messages-test can-fuzz-test torque-chain torque-log broadcast torque-compare-test torque-clamp rev7-invariants bundle-availability residual-monitor elapsed-timer current-model-differential calibration-artifact unit test drivers board-integration sdcard-service logger-storage-test ecu-crash-test rtos-log-test pin-log-test reg-check-test i2c-bus-test power-consumer power-integration power-golden system-sil prevehicle-sil cross-stress profile-gates static-allocation-gate host-test-manifest-gate task-contract-gate fault-path-gate sdcard-contract-gate data-logger-contract-gate data-logger-build-gate can-v4-contract-gate can-clock-contract-gate residual-authority-gate current-model-evidence-gate derflash-test der-live-test values-test values-rig-test analyze

clang-ci: torque-clamp rev7-invariants bundle-availability residual-monitor elapsed-timer current-model-differential calibration-artifact unit test drivers board-integration sdcard-service logger-storage-test ecu-crash-test rtos-log-test reg-check-test i2c-bus-test power-consumer power-integration power-golden system-sil prevehicle-sil cross-stress profile-gates static-allocation-gate host-test-manifest-gate task-contract-gate fault-path-gate sdcard-contract-gate data-logger-contract-gate data-logger-build-gate can-v4-contract-gate can-clock-contract-gate residual-authority-gate current-model-evidence-gate derflash-test clang-analyze

prevehicle-ci: ci asan ubsan stress-long
	@echo "PASS ECU pre-vehicle CI, sanitizers and long stress"

list:
	@grep -R -E '^static void test_' src unit system drivers storage power stress | sed -E 's/^.*static void (test_[^(]+).*/\1/' | sort

clean:
	rm -rf $(BUILD_DIR)
