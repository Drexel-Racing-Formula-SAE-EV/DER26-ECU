/*
 * ecu_sd_command.h - the card commands of the command line, done by the logger.
 * Author: Mahad Faisal* (2026)
 */
#ifndef ECU_SD_COMMAND_H
#define ECU_SD_COMMAND_H
#include <stdint.h>

#include "drivers/storage/sdcard_service.h"

/* Command line only: the logger does it, and this waits for the result. number: how many
 * times, for the soak test. passed and diag may be NULL. */
typedef enum
{
    LOGGER_SD_STATUS, LOGGER_SD_INIT, LOGGER_SD_MOUNT, LOGGER_SD_UNMOUNT, LOGGER_SD_TEST, LOGGER_SD_SOAK
} logger_sd_t;
FRESULT ecu_data_logger_sd(logger_sd_t command, uint32_t number, uint32_t *passed, sdcard_diag_t *diag);
#endif
