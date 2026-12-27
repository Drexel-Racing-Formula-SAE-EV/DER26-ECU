/*
 * logger_board.c - what the real SD logger needs of the board, for the tests on the
 * emulated Cortex-M7. Author: Mahad Faisal* (2026)
 */
#include <stdio.h>
#include <string.h>

#include "kernel_test.h"

#include "app/app.h"
#include "app/logging/ecu_reg_table.h"
#include "app/logging/log_feed.h"
#include "app/logging/logger_guard.h"
#include "shared/diag/chip_supply.h"
#include "shared/diag/late_timer.h"
#include "drivers/storage/sdcard_service.h"
#include "fatfs.h"
#include "logger_board.h"
#include "storage/sd_card_sim.h"

app_data_t app;
CAN_TypeDef kernel_test_can1;

/* ---------------------------------------------- what the logger needs of the board */
SPI_HandleTypeDef hspi6 LOGGER_OWN;
static __attribute__((section(".sd_card"))) SPI_TypeDef spi_registers;
void MX_SPI6_Init(void) { hspi6.Instance = &spi_registers; }
uint8_t retUSER;
char USERPath[4];
void MX_FATFS_Init(void)
{
    (void)FATFS_UnLinkDriver(USERPath);
    retUSER = FATFS_LinkDriver(&USER_Driver, USERPath);
}
#if ECU_LOGGER_CONTAINED
uint32_t read_fattime(void) { return (1u << 21u) | (1u << 16u); }
DWORD get_fattime(void) { return log_feed_fattime(); }
#else
DWORD get_fattime(void) { return (1u << 21u) | (1u << 16u); }
#endif

uint32_t __real_xTaskIncrementTick(void);
volatile uint32_t tick_cycles;
static volatile uint32_t ticks;
uint32_t __wrap_xTaskIncrementTick(void) { ticks++; return __real_xTaskIncrementTick(); }
/* Before the scheduler from the cycle counter, which the logger may not read. */
uint32_t HAL_GetTick(void) { return (ticks != 0u) ? ticks : (DWT->CYCCNT / (SystemCoreClock / 1000u)); }
void HAL_Delay(uint32_t ms)
{
    const uint32_t start = HAL_GetTick();
    while((HAL_GetTick() - start) <= ms) {}
}

void ecu_dfu_image_text(char *out, size_t size) { (void)snprintf(out, size, "ecu"); }
bool ecu_ams_fw_text(char *out, size_t size, uint32_t *crc)
{
    (void)snprintf(out, size, "ams");
    if(crc != NULL) *crc = 1u;
    return true;
}
uint8_t ecu_brownout_code(void) { return 4u; }
void ecu_reg_check_poll(uint32_t now, reg_report_t report) { (void)now; (void)report; }
bool ecu_crash_last(crash_record_t *out, bool *is_new) { memset(out, 0, sizeof(*out)); *is_new = false; return false; }
bool ecu_crash_last_calls(crash_calls_t *out) { memset(out, 0, sizeof(*out)); return false; }
void ecu_crash_text(const crash_record_t *r, char *out, size_t size) { (void)r; (void)size; out[0] = '\0'; }
void ecu_crash_calls_text(const crash_calls_t *c, char *out, size_t size) { (void)c; (void)size; out[0] = '\0'; }
void *_sbrk(int size) { (void)size; return (void *)-1; }
chip_supply_t chip_supply_get(void) { return (chip_supply_t){.valid = true}; }
rtos_queue_t ecu_ams_link_queue(void) { return (rtos_queue_t){0}; }
TaskHandle_t late_timer_suspect(void) { return NULL; }
void late_timer_save(const late_place_t *place, TaskHandle_t task) { (void)place; (void)task; }

void __real_SysTick_Handler(void);
__attribute__((weak)) void test_every_ms(void) {}
void __wrap_SysTick_Handler(void)
{
    tick_cycles = DWT->CYCCNT;
    __real_SysTick_Handler();
    test_every_ms();
}

void logger_board_new_card(void)
{
    static uint8_t work[4096];
    sd_sim_reset();
    MX_SPI6_Init();
    sdcard_service_init();
    CHECK(sdcard_service_card_init() == FR_OK);
    CHECK(f_mkfs(USERPath, FM_ANY, 0u, work, sizeof(work)) == FR_OK);
    USER_SPI_force_not_ready();
    sdcard_service_init();
}
void logger_board_start(void) { ticks = HAL_GetTick(); }
