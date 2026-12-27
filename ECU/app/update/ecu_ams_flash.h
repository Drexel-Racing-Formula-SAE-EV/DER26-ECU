/* ecu_ams_flash.h - update the AMS over CAN from the ECU CLI. Author: Mahad Faisal* (2026) */
#ifndef ECU_AMS_FLASH_H
#define ECU_AMS_FLASH_H
#include <stdbool.h>
#include "app/app.h"

typedef enum
{
    ECU_AMS_FLASH_STORED = 0, /* image held in ECU flash (ST-LINK) */
    ECU_AMS_FLASH_RESCUE,     /* same, for an AMS whose application is stuck */
    ECU_AMS_FLASH_ROLLBACK,   /* previous AMS firmware */
    ECU_AMS_FLASH_USB         /* image streamed by Tools/flash/derflash.py */
} ecu_ams_flash_mode_t;

int ecu_ams_image_print(cli_t *cli);
/* False, with the reason, when `ams flash` needs a deliberate `yes`: the image
 * stored in the ECU can be older than what the AMS already runs. */
bool ecu_ams_flash_agreed(cli_t *cli, bool yes);
/* True, with a message, when the car is in a state that forbids updating. */
bool ecu_update_refused(app_data_t *data);
/* An update ends in a reset: do not leave files open on the SD card. */
void ecu_update_close_log(cli_t *cli);
/* Returns only if the update could not start. Otherwise takes over the ECU
 * (outputs safe, scheduler stopped, CAN private) and ends in an ECU reset. */
int ecu_ams_flash(app_data_t *data, ecu_ams_flash_mode_t mode);
#endif
