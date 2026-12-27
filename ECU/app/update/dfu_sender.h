/* dfu_sender.h - hardware-independent CAN side of an AMS update. Author: Mahad Faisal* (2026) */
#ifndef DFU_SENDER_H
#define DFU_SENDER_H
#include "shared/boot/dfu_shared.h"

typedef struct
{
    /* True once the frame was acknowledged on the bus. */
    bool (*send)(uint32_t id, const uint8_t data[8]);
    /* Next DFU reply or AMS heartbeat; false on timeout. */
    bool (*receive)(uint32_t *id, uint8_t data[8], uint32_t timeout_ms);
    uint32_t (*now_ms)(void);
    void (*progress)(const char *stage, uint32_t percent);
} dfu_sender_io_t;

/* Get the AMS into its bootloader: ask the application, then the application's
 * interrupt (works when its tasks are stuck), then wait for a power cycle. */
dfu_result_t dfu_sender_enter(const dfu_sender_io_t *io, uint32_t heartbeat_id,
                              bool rescue, uint8_t reply[8]);
/* One command and its reply. */
dfu_result_t dfu_sender_command(const dfu_sender_io_t *io, const uint8_t cmd[8],
                                uint32_t timeout_ms, uint32_t tries, uint8_t reply[8]);
/* One 224-byte block, resending only the frames that got lost. */
dfu_result_t dfu_sender_block(const dfu_sender_io_t *io, uint32_t block,
                              const uint8_t *data, uint8_t reply[8]);
/* `image` is a complete slot image (header + payload), already checked. */
dfu_result_t dfu_sender_run(const dfu_sender_io_t *io, const uint8_t *image,
                            uint32_t heartbeat_id, bool rescue);
/* Run the previous firmware again; *crc gets its payload CRC. */
dfu_result_t dfu_sender_rollback(const dfu_sender_io_t *io, uint32_t heartbeat_id,
                                 uint32_t *crc);
#endif
