/*
 * SD card on an SPI bus for the host tests: SDHC, block commands, real CRC7 and
 * CRC16. The tests run the real SD driver, FatFs and data logger against it.
 * Author: Mahad Faisal* (2026)
 */
#ifndef ECU_HOST_SD_CARD_SIM_H
#define ECU_HOST_SD_CARD_SIM_H
#include <stdbool.h>
#include <stdint.h>

#ifndef SD_SIM_BLOCKS
#define SD_SIM_BLOCKS 131072u /* 64 MB */
#endif

typedef struct
{
    bool absent;            /* nothing answers */
    bool busy;              /* holds the line low, as a card that never gets ready */
    bool no_crc_command;    /* old card: CMD59 is not known */
    uint32_t refuse_from;   /* write number (from 1) that fails ... */
    uint32_t refuse_count;  /* ... and how many tries in a row; 0 is never */
    uint32_t flip_write;    /* damage one bit of this write on the way to the card */
    uint32_t flip_read;     /* damage one bit of this read on the way to the ECU */
    uint32_t writes, reads; /* blocks tried so far */
    uint32_t crc_errors;    /* commands and blocks the card refused for their CRC */
    bool crc_on;
} sd_sim_t;

extern sd_sim_t sd_sim;
extern uint32_t sd_sim_ms;
extern uint8_t sd_sim_blocks[SD_SIM_BLOCKS][512];

void sd_sim_reset(void);
#endif
