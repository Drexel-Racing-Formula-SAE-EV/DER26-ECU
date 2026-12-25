/*
 * ecu_crash_test.c
 * Author: Mahad Faisal* (2026)
 *
 * A crash resets at once, the third one within a minute waits for the watchdog, and
 * the record is still there after a power-off.
 */
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app/app.h"

/* The parts of the CPU that ecu_crash.c uses. */
typedef struct { uint32_t CFSR, HFSR, BFAR, MMFAR; } host_scb_t;
static host_scb_t host_scb;
#undef SCB
#define SCB (&host_scb)
#define SCB_CFSR_BFARVALID_Msk 0x8000u
#define SCB_CFSR_MMARVALID_Msk 0x80u
#define SCB_CFSR_MSTKERR_Msk 0x10u
#define SCB_CFSR_STKERR_Msk 0x1000u
#define RCC_CSR_BORRSTF 0x02000000u
#define RCC_CSR_PORRSTF 0x08000000u
#define RCC_CSR_SFTRSTF 0x10000000u
#define RCC_CSR_IWDGRSTF 0x20000000u
#define RAMDTCM_BASE 0x20000000u
#define __DSB() ((void)0)
#define SCB_CleanDCache_by_Addr(p, n) ((void)(p), (void)(n))
#define __get_PSP() 0u
#define taskSCHEDULER_NOT_STARTED 1
static int xTaskGetSchedulerState(void) { return 2; }
static const char *pcTaskGetName(void *task) { (void)task; return "CAN, task"; }
static jmp_buf out;
static int safe;
#define NVIC_SystemReset() longjmp(out, 1)
static uint32_t uptime;
static uint32_t irq_off;
#define __disable_irq() do { irq_off++; } while(0)

#include "../../app/logging/ecu_crash.c"

app_data_t app;
uint32_t HAL_GetTick(void)
{
    /* The third crash ends in an endless loop: leave from the last call before it. */
    return uptime;
}
void ecu_force_safe_outputs(void) { safe++; }

static unsigned failures;
#define CHECK(x) do { if(!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); failures++; } } while(0)

static uint8_t mem[CRASH_LOG_SIZE];
static unsigned erases;
static const uint8_t *mem_map(uint32_t a) { return &mem[a - CRASH_LOG_BASE]; }
static bool mem_erase(uint32_t a, uint32_t n)
{
    (void)a; (void)n; erases++; memset(mem, 0xFF, sizeof(mem)); return true;
}
static bool mem_program(uint32_t a, const uint32_t *w, uint32_t n)
{
    memcpy(&mem[a - CRASH_LOG_BASE], w, n * 4u); return true;
}
static const crash_flash_t flash = { mem_map, mem_erase, mem_program };
uint32_t crash_image_crc(void) { return 0xCAFEF00Du; }
const crash_flash_t *crash_flash(void) { return &flash; }

int main(void)
{
    crash_record_t r;
    bool is_new = true;
    memset(mem, 0xFF, sizeof(mem));

    /* First power-up: random RAM, no crash. */
    memset(&ram, 0xA5, sizeof(ram));
    ecu_crash_start(RCC_CSR_PORRSTF, &flash);
    CHECK(!ecu_crash_last(&r, &is_new) && !is_new);
    CHECK(ram.boot == 1u);

    /* An assert in a task. */
    uptime = 61000u;
    ecu_crash_alive(0u, false, uptime);
    host_scb.CFSR = 0u;
    if(setjmp(out) == 0) { ecu_crash_assert(321u); CHECK(false); }
    CHECK(safe == 1 && irq_off == 1u);
    ecu_crash_start(RCC_CSR_SFTRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && is_new);
    CHECK(r.kind == CRASH_PANIC && r.reason == ECU_CRASH_ASSERT && r.detail == 321u);
    CHECK(r.boot == 1u && r.uptime_ms == 61000u && r.firmware_crc == 0xCAFEF00Du && r.pc != 0u);
    CHECK(r.sequence == 1u && r.board == CRASH_BOARD_ECU && strcmp(r.task, "CAN, task") == 0);
    char text[256];
    ecu_crash_text(&r, text, sizeof(text));
    CHECK(strchr(text, ',') == NULL && strstr(text, "task=CAN__task") != NULL);
    puts(text);

    /* Power off and on: RAM is gone, the record is not, and it is not new. */
    memset(&ram, 0x5A, sizeof(ram));
    ecu_crash_start(RCC_CSR_PORRSTF | RCC_CSR_BORRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && !is_new && r.detail == 321u);
    CHECK(crash_log_read(&flash, 0u, &r) && !crash_log_read(&flash, 1u, &r));
    puts("PASS a crash is read back after a power-off");

    /* A bus fault with its address, seconds after a quick power cut that kept RAM. */
    uptime = 5000u;
    host_scb.CFSR = 0x8200u; host_scb.BFAR = 0x40000001u;
    if(setjmp(out) == 0) { ecu_crash_exception(ECU_CRASH_BUS_FAULT, 0xFFFFFFFDu, 0u); CHECK(false); }
    ecu_crash_start(RCC_CSR_PORRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && is_new && r.reason == ECU_CRASH_BUS_FAULT);
    CHECK(r.detail == 0x40000001u && r.cfsr == 0x8200u && r.pc == 0u && r.sequence == 2u);

    /* Watchdog: which task stopped. */
    ecu_crash_alive(ECU_TASK_CAN | ECU_TASK_RTD, false, 7000u);
    ecu_crash_start(RCC_CSR_IWDGRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && is_new && r.kind == CRASH_WATCHDOG);
    CHECK(r.reason == ECU_WATCHDOG_TASK_STUCK && r.stuck_tasks == (ECU_TASK_CAN | ECU_TASK_RTD));
    CHECK(r.uptime_ms == 7000u && r.sequence == 3u);
    ecu_crash_alive(0u, false, 9000u);
    ecu_crash_start(RCC_CSR_IWDGRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && is_new && r.reason == ECU_WATCHDOG_ERROR_TASK);
    /* A damaged RAM record is not used. */
    ram.alive_ms ^= 1u;
    ecu_crash_start(RCC_CSR_IWDGRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && !is_new && r.sequence == 4u);
    /* A normal restart is no crash. */
    ecu_crash_start(RCC_CSR_SFTRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && !is_new);
    puts("PASS a watchdog reset names the task that stopped");

    /* And the place it was in, unless the refreshes went on after that. */
    const late_place_t place = { .pc = 0x08031234u, .lr = 0x08030001u, .sp = 0x20001000u };
    ecu_crash_alive(ECU_TASK_CAN, false, 7000u);
    CHECK(late_timer_suspect() == app.canbus_task);
    late_timer_save(&place, NULL);
    ecu_crash_start(RCC_CSR_IWDGRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && is_new && r.pc == place.pc && r.lr == place.lr);
    late_timer_save(&place, NULL);
    late_timer_save(NULL, NULL);
    ecu_crash_start(RCC_CSR_IWDGRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && is_new && r.pc == 0u);
    late_timer_save(&place, NULL);
    ecu_crash_start(RCC_CSR_SFTRSTF, &flash);      /* another kind of reset drops it */
    ecu_crash_start(RCC_CSR_IWDGRSTF, &flash);
    CHECK(ecu_crash_last(&r, &is_new) && is_new && r.pc == 0u);
    puts("PASS a watchdog reset names the place");

    /* The first two crashes within a minute reset, the third does not. */
    crash_times_t t = {0};
    CHECK(crash_may_reset(&t, 10000u) && crash_may_reset(&t, 10000u) && !crash_may_reset(&t, 10000u));
    CHECK(crash_may_reset(&t, 61000u));
    CHECK(erases == 0u);
    puts("PASS three crashes within a minute wait for the watchdog");
    if(failures != 0u) { printf("%u failures\n", failures); return 1; }
    puts("PASS ECU crash record");
    return 0;
}
