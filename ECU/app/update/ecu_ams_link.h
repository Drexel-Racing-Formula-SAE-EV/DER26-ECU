/* ecu_ams_link.h - AMS firmware status and AMS CLI through the ECU (CAN).
 * Author: Mahad Faisal* (2026) */
#ifndef ECU_AMS_LINK_H
#define ECU_AMS_LINK_H
#include <stdbool.h>
#include "app/app.h"

/* CAN RX interrupt. True when the frame belonged to this link. */
bool ecu_ams_link_rx_isr(uint32_t id, uint8_t dlc, const uint8_t data[8], uint32_t now_ms);
rtos_queue_t ecu_ams_link_queue(void);     /* text of the AMS that waits for the CLI, bytes */
/* CAN task, after the torque command: at most one frame per call. */
void ecu_ams_link_tx_poll(canbus_t *canbus);
/* CLI task: payload CRC of the firmware the AMS runs; false when unknown. */
bool ecu_ams_running_crc(uint32_t *crc);
/* CRC, CAN contract and bootloader version the AMS reports, for the SD log.
 * False, with text "unknown", until the AMS has been heard. */
bool ecu_ams_fw_text(char *out, size_t size, uint32_t *crc);
/* True when the AMS reports a CAN contract other than the ECU's. */
bool ecu_ams_contract_mismatch(unsigned *ams_contract);
/* CLI task: `ams fw`. */
void ecu_ams_fw_print(cli_t *cli);
/* CLI task: run one AMS command and print its output. */
int ecu_ams_cli(cli_t *cli, const char *line);
#endif
