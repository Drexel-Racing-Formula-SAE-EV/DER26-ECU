/*
 * logger_guard_kernel_test.c - crashes of the contained SD logger (ECU_LOGGER_CONTAINED=1)
 * on the real kernel with memory protection: the real logger, FatFs and SD driver on a
 * simulated card. Tasks with the priority and period of the pedal, CAN and error tasks run
 * next to it and may never be late. Author: Mahad Faisal* (2026)
 */
#include <stdio.h>
#include <string.h>

#include "kernel_test.h"

#include "app/app.h"
#include "app/logging/ecu_data_logger.h"
#include "app/logging/ecu_event_log.h"
#include "app/logging/ecu_rtos_log.h"
#include "app/logging/ecu_sd_command.h"
#include "app/logging/ecu_reg_table.h"
#include "app/logging/log_feed.h"
#include "app/logging/logger_guard.h"
#include "drivers/chip_supply.h"
#include "drivers/late_timer.h"
#include "drivers/storage/sdcard_service.h"
#include "fatfs.h"
#include "storage/sd_card_sim.h"
#include "event_groups.h"
#include "queue.h"
#include "semphr.h"
#include "stream_buffer.h"
#include "timers.h"
#include "mpu_prototypes.h"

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
uint32_t read_fattime(void) { return (1u << 21u) | (1u << 16u); }
DWORD get_fattime(void) { return log_feed_fattime(); }

uint32_t __real_xTaskIncrementTick(void);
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

/* ---------------------------------------------- the tasks that may not notice */
#define STACK 768u
#define TASK(name) static StaticTask_t name##_tcb; static StackType_t name##_stack[STACK]; static TaskHandle_t name
#define START(name, priority) name = xTaskCreateStatic(name##_fn, #name, STACK, NULL, (priority) | portPRIVILEGE_BIT, name##_stack, &name##_tcb)
TASK(pedal); TASK(can); TASK(error); TASK(judge);
static StaticSemaphore_t safety_lock_memory;
static SemaphoreHandle_t safety_lock;
static volatile uint32_t runs[3], late[3], worst_us[3];
static volatile uint32_t tick_cycles;

static void on_time(uint32_t n, uint32_t period, TickType_t *last)
{
    if(xTaskPeriodicDelay(last, period) > 1) late[n]++;
    /* From the start of the tick to here. */
    const uint32_t us = (DWT->CYCCNT - tick_cycles) / (SystemCoreClock / 1000000u);
    if(us > worst_us[n]) worst_us[n] = us;
    runs[n]++;
}
static void pedal_fn(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;
    for(;;)
    {
        on_time(0u, 10u, &last);
        (void)xSemaphoreTake(safety_lock, portMAX_DELAY);
        (void)xSemaphoreGive(safety_lock);
    }
}
static void can_fn(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;
    for(;;)
    {
        const uint8_t data[8] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u};
        on_time(1u, 5u, &last);
        taskENTER_CRITICAL();
        ecu_data_logger_can_rx_isr(0x100u, true, false, 8u, data, true, false, true);
        taskEXIT_CRITICAL();
    }
}
static void error_fn(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;
    for(;;)
    {
        on_time(2u, 10u, &last);
        ecu_event_log_sample(&app, 0u, HAL_GetTick());
        logger_guard_poll(HAL_GetTick());
    }
}

/* ---------------------------------------------- what the logger does wrong */
typedef enum { NOTHING, BAD_WRITE, STACK_OVERFLOW, NULL_WRITE, KERNEL_DATA, ASK_KERNEL,
               IN_THE_KERNEL,
               BENCH /* + logger_crash_t, by the command of the board */ } bad_t;
static volatile bad_t bad;
static volatile uint32_t fault_number;      /* do it while so many faults have been */
static LOGGER_OWN volatile uint32_t asked, refused;
static uint32_t victim;

static uint32_t faults(void) { logger_guard_fault_t f; return logger_guard_fault(&f) ? f.faults : 0u; }

static __attribute__((noinline)) uint32_t eat_stack(uint32_t depth)
{
    volatile uint32_t block[64];
    block[0] = depth;
    return eat_stack(depth + 1u) + block[0];
}

HAL_StatusTypeDef __real_HAL_SPI_Transmit(SPI_HandleTypeDef *spi, const uint8_t *data, uint16_t size, uint32_t timeout);
/* In the middle of a write of the card. */
HAL_StatusTypeDef __wrap_HAL_SPI_Transmit(SPI_HandleTypeDef *spi, const uint8_t *data, uint16_t size, uint32_t timeout)
{
    if((bad != NOTHING) && (bad < BENCH) && (faults() == fault_number) && ((__get_CONTROL() & 1u) != 0u))
    {
        if(bad != ASK_KERNEL) (void)__real_HAL_SPI_Transmit(spi, data, size / 2u, timeout);
        switch(bad)
        {
        case BAD_WRITE:   victim = 1u; break;
        case STACK_OVERFLOW: (void)eat_stack(0u); break;
        case NULL_WRITE:  *(volatile uint32_t *)0u = 1u; break;
        case KERNEL_DATA: ((volatile StaticTask_t *)&pedal_tcb)->pxDummy1 = NULL; break;
        case ASK_KERNEL:
            if(asked != 0u) break;
            /* Every number of the kernel's pool, and the tasks and the lock themselves. */
            for(uintptr_t i = 0u; i <= (configPROTECTED_KERNEL_OBJECT_POOL_SIZE + 2u); i++)
            {
                /* 0 and 1 are the logger itself, the only one it may suspend. */
                if(i > 1u) MPU_vTaskSuspend((TaskHandle_t)i);
                if(MPU_xQueueSemaphoreTake((QueueHandle_t)i, 0u) != pdPASS) refused++;
                asked++;
            }
            MPU_vTaskSuspend(pedal); MPU_vTaskSuspend(can); MPU_vTaskSuspend(error);
            if(MPU_xQueueSemaphoreTake((QueueHandle_t)safety_lock, 0u) != pdPASS) refused++;
            asked++;
            break;
        case IN_THE_KERNEL:
        case NOTHING:
        default: break;
        }
    }
    return __real_HAL_SPI_Transmit(spi, data, size, timeout);
}

/* ---------------------------------------------- the handlers of today */
static volatile uint32_t today, expected;
static __attribute__((used)) void today_c(uint32_t *frame)
{
    today++;
    if(expected == 0u) kernel_test_fail("today's fault handler", (int)frame[6], "not expected here");
    if(expected == 2u)
    {
        /* Inside a kernel call of the logger: the board would restart now. */
        CHECK((__get_CONTROL() & 1u) == 0u);
        CHECK(strcmp(pcTaskGetName(NULL), "SD logger") == 0);
        print("PASS contained logger\n");
        finish(0);
    }
    expected = 0u;
    SCB->CFSR = SCB->CFSR;
    frame[6] += 2u;     /* behind the bad store */
}
#define TODAY(name) __attribute__((naked)) void name(void) \
    { __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n b today_c\n"); }
TODAY(ecu_mem_manage_fault)
TODAY(ecu_bus_fault)
TODAY(ecu_usage_fault)

static __attribute__((noinline)) void bad_store(void)
{
    __asm volatile("movs r0, #0\n movt r0, #0x0010\n .inst.n 0x6000\n" ::: "r0", "memory"); /* in the flash: read-only */
}
void test_irq_low(void) { bad_store(); }

/* ---------------------------------------------- the judge, below all but the logger */
static void wait_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
static bool logging(void)
{
    ecu_data_logger_diag_t d;
    ecu_data_logger_get_diag(&d);
    return d.active && d.files_open && ((HAL_GetTick() - d.last_sync_tick) < 2500u) && (d.decoded_rows > 5u);
}
static uint32_t session(void) { ecu_data_logger_diag_t d; ecu_data_logger_get_diag(&d); return d.session_index; }

static void nobody_noticed(const char *what, uint32_t ms)
{
    static uint32_t before[3], at;
    static const uint32_t period[3] = {10u, 5u, 10u};
    static const char *const name[3] = {"  pedal, start after the tick at most us ", "  CAN,   start after the tick at most us ",
                                        "  error, start after the tick at most us "};
    if(what != NULL) { print(what); print("\n"); }
    for(uint32_t i = 0u; i < 3u; i++) { before[i] = runs[i]; worst_us[i] = 0u; }
    at = HAL_GetTick();
    wait_ms(ms);
    const uint32_t time = HAL_GetTick() - at;
    for(uint32_t i = 0u; i < 3u; i++)
    {
        const uint32_t n = runs[i] - before[i];
        CHECK((n >= (time / period[i]) - 1u) && (n <= (time / period[i]) + 1u));
        CHECK(late[i] == 0u);
        if(what != NULL) print_number(name[i], worst_us[i]);
        CHECK(worst_us[i] < 250u);      /* 7,800 instructions */
    }
}

static void one_crash(const char *what, bad_t which, uint32_t address)
{
    const uint32_t old_session = session();
    logger_guard_fault_t f;
    CHECK(logging());
    fault_number = faults();
    if(which >= BENCH) CHECK(ecu_data_logger_crash((logger_crash_t)(which - BENCH)));
    bad = which;
    nobody_noticed(what, 4000u);
    CHECK(logger_guard_fault(&f));
    CHECK(f.faults == (fault_number + 1u));
    CHECK((address == 0xFFFFFFFFu) || (f.address == address));
    CHECK(strcmp(f.task, "SD logger") == 0);
    bad = NOTHING;
    CHECK(today == 0u);
    if(!logger_guard_off())
    {
        CHECK(session() == (old_session + 1u));
        CHECK(logging());
    }
}

static void read_card(uint32_t sessions)
{
    /* The logger is off, its memory and card are free. */
    static char text[64 * 1024];
    static FIL file;
    sd_sim_reset();     /* the card may still wait for the rest of a block */
    MX_SPI6_Init();
    sdcard_service_init();
    CHECK(sdcard_service_card_init() == FR_OK);
    CHECK(sdcard_service_mount() == FR_OK);
    for(uint32_t s = 0u; s < sessions; s++)
    {
        char name[13];
        UINT n = 0u;
        uint32_t rows = 0u;
        (void)snprintf(name, sizeof(name), "ECU%03lu.CSV", (unsigned long)s);
        CHECK(f_open(&file, name, FA_READ) == FR_OK);
        CHECK(f_read(&file, text, sizeof(text) - 1u, &n) == FR_OK);
        text[n] = '\0';
        for(char *p = strchr(text, '\n'); (p != NULL) && (strchr(p + 1, '\n') != NULL); p = strchr(p + 1, '\n'))
        {
            unsigned long ms = 0u, row = 0u;
            CHECK((sscanf(p + 1, "%lu,%lu,", &ms, &row) == 2) && (row == rows));
            rows++;
        }
        CHECK(rows > 5u);
        (void)f_close(&file);
        (void)snprintf(name, sizeof(name), "EVT%03lu.CSV", (unsigned long)s);
        CHECK(f_open(&file, name, FA_READ) == FR_OK);
        CHECK(f_read(&file, text, sizeof(text) - 1u, &n) == FR_OK);
        text[n] = '\0';
        CHECK((s == 0u) == (strstr(text, "LOGGER_CRASH") == NULL));
        (void)f_close(&file);
    }
}

static void judge_fn(void *arg)
{
    (void)arg;
    wait_ms(4000u);
    CHECK(logging() && (faults() == 0u));
    nobody_noticed("no crash", 3000u);
    /* The crash record finds where a waiting task is, also with this kernel port. */
    extern uint8_t __privileged_functions_start__[], __privileged_functions_end__[];
    late_place_t place;
    CHECK(late_timer_waiting(error, &place) && (place.sp > (uint32_t)error_stack) &&
          (place.sp <= (uint32_t)&error_stack[STACK]) && (place.pc >= (uint32_t)__privileged_functions_start__) &&
          (place.pc < (uint32_t)__privileged_functions_end__));

    /* What it may not ask the kernel for: refused, and no crash. */
    fault_number = 0u;
    bad = ASK_KERNEL;
    nobody_noticed("suspend the safety tasks, take their lock", 2000u);
    bad = NOTHING;
    CHECK((asked == (configPROTECTED_KERNEL_OBJECT_POOL_SIZE + 4u)) && (refused == asked));
    CHECK((faults() == 0u) && logging());
    CHECK((eTaskGetState(pedal) != eSuspended) && (eTaskGetState(can) != eSuspended) && (eTaskGetState(error) != eSuspended));

    /* A bad write of another task and of an interrupt: today's handler, also with a logger. */
    expected = 1u; bad_store(); CHECK((today == 1u) && (expected == 0u));
    expected = 1u; NVIC->STIR = 30u; __DSB(); __ISB(); wait_ms(1u); CHECK((today == 2u) && (expected == 0u));
    today = 0u;
    CHECK(faults() == 0u);

#if LOGGER_GUARD_RESTARTS > 3
    /* Many restarts do not use up the kernel's pool. */
    for(uint32_t i = 0u; i < LOGGER_GUARD_RESTARTS; i++) one_crash(NULL, BAD_WRITE, (uint32_t)&victim);
    CHECK(logging());
    print("PASS many restarts of the contained logger\n");
    finish(0);
#endif
#if LOGGER_TEST_PART == 1
    one_crash("write to the memory of another task", BAD_WRITE, (uint32_t)&victim);
    CHECK(victim == 0u);
    one_crash("log crash fwok", (bad_t)(BENCH + LOGGER_CRASH_FIRMWARE_OK), (uint32_t)&GPIOA->BSRR);
    one_crash("log crash mtren", (bad_t)(BENCH + LOGGER_CRASH_MTR_EN), (uint32_t)&GPIOF->BSRR);
    CHECK(!logger_guard_off());
    one_crash("stack overflow, the fourth crash: it stays off", STACK_OVERFLOW, 0xFFFFFFFFu);
    CHECK(logger_guard_off());
    nobody_noticed("logger off", 1000u);
    CHECK(ecu_data_logger_sd(LOGGER_SD_STATUS, 0u, NULL, NULL) == FR_NOT_ENABLED);
    read_card(4u);
    print("PASS contained logger\n");
    finish(0);
#else
    app.apps_task = pedal;
    app.board.stm32f767.adc3_mutex = safety_lock;
    CHECK(ecu_data_logger_crash(LOGGER_CRASH_SUSPEND));
    nobody_noticed("log crash suspend", 3000u);
    CHECK((faults() == 0u) && logging() && (eTaskGetState(pedal) != eSuspended));
    one_crash("log crash stack", (bad_t)(BENCH + LOGGER_CRASH_STACK), 0xFFFFFFFFu);
    one_crash("write to the kernel's memory of the pedal task", KERNEL_DATA, (uint32_t)&pedal_tcb);
    one_crash("log crash delete", (bad_t)(BENCH + LOGGER_CRASH_DELETE), 0xFFFFFFFFu);
    CHECK(eTaskGetState(pedal) != eDeleted);
    /* A fault inside a kernel call of the logger is one of the kernel. */
    print("inside a kernel call\n");
    expected = 2u;
    extern volatile bool kernel_test_break_logger;
    kernel_test_break_logger = true;
    wait_ms(1000u);
    CHECK(!"no fault");
#endif
}

/* The tick, and a kernel call of the logger that goes wrong. */
volatile bool kernel_test_break_logger;
void __real_vTaskDelay(TickType_t time);
void __wrap_vTaskDelay(TickType_t time)
{
    if(kernel_test_break_logger && (strcmp(pcTaskGetName(NULL), "SD logger") == 0)) bad_store();
    __real_vTaskDelay(time);
}
void __real_SysTick_Handler(void);
void __wrap_SysTick_Handler(void) { tick_cycles = DWT->CYCCNT; __real_SysTick_Handler(); }

void run_tests(void)
{
    static uint8_t work[4096];
    logger_guard_load();
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
    sd_sim_reset();
    MX_SPI6_Init();
    sdcard_service_init();
    CHECK(sdcard_service_card_init() == FR_OK);
    CHECK(f_mkfs(USERPath, FM_ANY, 0u, work, sizeof(work)) == FR_OK);
    USER_SPI_force_not_ready();
    sdcard_service_init();
    ecu_data_logger_init();
    safety_lock = xSemaphoreCreateMutexStatic(&safety_lock_memory);
    START(pedal, APPS_PRIO); START(can, CAN_PRIO); START(error, ERR_PRIO); START(judge, COOL_PRIO);
    CHECK(ecu_data_logger_task_start(&app) != NULL);
    ticks = HAL_GetTick();
    NVIC_SetPriority(30, 6u); NVIC_EnableIRQ(30);
}
