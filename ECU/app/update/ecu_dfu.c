/* ecu_dfu.c - see ecu_dfu.h and dfu_shared.h. Author: Mahad Faisal* (2026) */
#include <stdio.h>
#include <string.h>
#include "app/update/ecu_dfu.h"
#include "shared/boot/dfu_shared.h"
#include "app/update/ecu_ams_flash.h"

#if ECU_USB_BOOT
/* Healthy = supervisor running this long with every task heartbeat good. Car
 * faults are deliberately not part of it: a pedal must not roll back firmware. */
#define ECU_DFU_HEALTHY_MS 5000u

static void confirm_image(void)
{
    volatile uint32_t *const confirm = (volatile uint32_t *)(DFU_APP_SLOT + DFU_CONFIRM_OFFSET);
    if(*confirm == 0u)
    {
        return;
    }
    /* One word, once per update (about 16 us of flash stall). */
    __disable_irq();
#if ECU_LOGGER_CONTAINED
    const uint32_t regions = MPU->CTRL;     /* the flash is read-only in them */
    MPU->CTRL = 0u;
    __DSB();
    __ISB();
#endif
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_OPERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
                FLASH_SR_PGPERR | FLASH_SR_ERSERR;
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
    *confirm = 0u;
    __DSB();
    while((FLASH->SR & FLASH_SR_BSY) != 0u) { }
    FLASH->CR = FLASH_CR_LOCK;
    SCB_InvalidateDCache_by_Addr((uint32_t *)(DFU_APP_SLOT + DFU_CONFIRM_OFFSET), 32);
#if ECU_LOGGER_CONTAINED
    MPU->CTRL = regions;
    __DSB();
    __ISB();
#endif
    __enable_irq();
}
#endif

void ecu_dfu_image_text(char *out, size_t size)
{
#if ECU_USB_BOOT
    const dfu_header_t *const h = (const dfu_header_t *)DFU_APP_SLOT;
    (void)snprintf(out, size, "crc=%08lX version=%.35s",
                   (unsigned long)h->payload_crc, h->version);
#else
    (void)snprintf(out, size, "no bootloader");
#endif
}

void ecu_dfu_poll(app_data_t *data)
{
#if ECU_USB_BOOT
    static bool s_done;
#if !ECU_ENABLE_IWDG
    IWDG->KR = 0xAAAAu; /* started by the bootloader for a new image */
#endif
    static bool s_healthy_marked;
    if(!s_healthy_marked && (HAL_GetTick() >= DFU_EARLY_CRASH_MS))
    {
        dfu_mark_healthy();
        SCB_CleanDCache_by_Addr((uint32_t *)DFU_REQUEST_ADDR, 32);
        s_healthy_marked = true;
    }
    if(data->startup_fault || data->can_start_pending || data->task_heartbeat_fault)
    {
        return;
    }
    if(!s_done && (HAL_GetTick() >= ECU_DFU_HEALTHY_MS))
    {
        confirm_image();
        s_done = true;
    }
#else
    (void)data;
#endif
}

int ecu_dfu_cmd(app_data_t *data, int argc, char *argv[])
{
    cli_t *const cli = &data->board.cli;
    static char line[160];
#if ECU_USB_BOOT
    const dfu_header_t *const h = (const dfu_header_t *)DFU_APP_SLOT;
    if((argc == 2) && !strcmp(argv[1], "id"))
    {
        const dfu_log_entry_t *const last = dfu_log_last((const uint8_t *)DFU_LOG_BASE, NULL);
        snprintf(line, sizeof(line), "DFU-ID board:2 boot:%u crc:%08lX confirmed:%u version:%.35s",
                 (unsigned)dfu_running_boot_version(), (unsigned long)h->payload_crc,
                 (unsigned)(*(const uint32_t *)(DFU_APP_SLOT + DFU_CONFIRM_OFFSET) == 0u),
                 h->version);
        cli_printline(cli, line);
        snprintf(line, sizeof(line), "last update: %s",
                 dfu_event_str((last != NULL) ? last->event : 0u));
        cli_printline(cli, line);
        return 0;
    }
    if(argc == 1)
    {
        if(ecu_update_refused(data))
        {
            return 1;
        }
        ecu_update_close_log(cli);
        if(ecu_update_refused(data))
        {
            return 1;
        }
        cli_printline(cli, "DFU-ENTER: outputs off, restarting into the bootloader (60 s)");
        (void)cli_flush(cli);
        vTaskSuspendAll();
        ecu_force_safe_outputs();
        __disable_irq();
        volatile uint32_t *const request = (volatile uint32_t *)DFU_REQUEST_ADDR;
        request[0] = DFU_REQUEST_MAGIC;
        request[1] = ~DFU_REQUEST_MAGIC;
        SCB_CleanDCache_by_Addr((uint32_t *)DFU_REQUEST_ADDR, 32);
        __DSB();
        NVIC_SystemReset();
    }
#else
    if((argc == 2) && !strcmp(argv[1], "id"))
    {
        snprintf(line, sizeof(line), "DFU-ID board:2 boot:0 crc:00000000 confirmed:1 version:no bootloader");
        cli_printline(cli, line);
        return 0;
    }
    if(argc == 1)
    {
        cli_printline(cli, "No USB bootloader in this build: install DER26-ECU-first-install.bin once by ST-LINK.");
        return 1;
    }
#endif
    cli_printline(cli, "Usage: dfu | dfu id");
    return 1;
}
