/* ecu_ams_link.h - AMS firmware status and AMS CLI through the ECU (CAN). */
#ifndef ECU_AMS_LINK_H
#define ECU_AMS_LINK_H
#include <stdbool.h>
#include "app.h"

/* CAN RX interrupt. True when the frame belonged to this link. */
bool ecu_ams_link_rx_isr(uint32_t id, uint8_t dlc, const uint8_t data[8], uint32_t now_ms);
/* CAN task, after the torque command: at most one frame per call. */
void ecu_ams_link_tx_poll(canbus_t *canbus);
/* CLI task: payload CRC of the firmware the AMS runs; false when unknown. */
bool ecu_ams_running_crc(uint32_t *crc);
/* CLI task: `ams fw`. */
void ecu_ams_fw_print(cli_t *cli);
/* CLI task: run one AMS command and print its output. */
int ecu_ams_cli(cli_t *cli, const char *line);
#endif
