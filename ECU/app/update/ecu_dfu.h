/* ecu_dfu.h - ECU side of its own USB bootloader (ECU_USB_BOOT=1). Author: Mahad Faisal* (2026) */
#ifndef ECU_DFU_H
#define ECU_DFU_H
#include "app/app.h"

#ifndef ECU_USB_BOOT
#define ECU_USB_BOOT 0
#endif
/* CRC and version of the running image, for the SD log. */
void ecu_dfu_image_text(char *out, size_t size);
/* Supervisor task: confirm a healthy new image once. */
void ecu_dfu_poll(app_data_t *data);
/* `dfu`, `dfu id` */
int ecu_dfu_cmd(app_data_t *data, int argc, char *argv[]);
#endif
