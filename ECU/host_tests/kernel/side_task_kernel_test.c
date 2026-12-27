/*
 * side_task_kernel_test.c - app/tasks/side_task_guard.c on the real kernel: an endless loop
 * in every side task, and the longest normal work of the command line and the logger, which
 * may not be stopped. Author: Mahad Faisal* (2026)
 */
#include <stdio.h>
#include <string.h>

#include "kernel_test.h"

#include "app/app.h"
#include "app/logging/ecu_data_logger.h"
#include "app/logging/ecu_event_log.h"
#include "app/logging/ecu_sd_command.h"
#include "app/tasks/side_task_guard.h"
#include "drivers/task_time.h"
#include "logger_board.h"
#include "queue.h"
#include "semphr.h"
#include "storage/sd_card_sim.h"
#include "user_diskio_spi.h"

extern app_data_t app;
#define STACK 1024u
#define TASK(name) static StaticTask_t name##_tcb; static StackType_t name##_stack[STACK]; static TaskHandle_t name
#define START(name, priority) name = xTaskCreateStatic(name##_fn, #name, STACK, NULL, (priority), name##_stack, &name##_tcb)

/* ---------------------------------------------- the car */
TASK(error); TASK(can); TASK(pedal); TASK(brake); TASK(cooling);
enum { ERR, CAN, PEDAL, BRAKE, CAR_TASKS };
static volatile uint32_t late[CAR_TASKS], runs[CAR_TASKS];
static volatile uint32_t cooling_ms, cooling_gap, cooling_works_ms;

static void cycle(uint32_t n, uint32_t period, TickType_t *last)
{
    if(xTaskPeriodicDelay(last, period) > 1) late[n]++;
    runs[n]++;
    work_ms(1u / period);
}
static void error_fn(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;
    for(;;)
    {
        cycle(ERR, 10u, &last);
        side_task_guard_poll(&app, HAL_GetTick());
        ecu_event_log_sample(&app, 0u, HAL_GetTick());
    }
}
static void can_fn(void *arg) { TickType_t last = xTaskGetTickCount(); (void)arg; for(;;) cycle(CAN, 5u, &last); }
static void pedal_fn(void *arg) { TickType_t last = xTaskGetTickCount(); (void)arg; for(;;) cycle(PEDAL, 10u, &last); }
static void brake_fn(void *arg) { TickType_t last = xTaskGetTickCount(); (void)arg; for(;;) cycle(BRAKE, 10u, &last); }
static void cooling_fn(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;
    cooling_ms = HAL_GetTick();
    for(;;)
    {
        const uint32_t now = HAL_GetTick();
        if((now - cooling_ms) > cooling_gap) cooling_gap = now - cooling_ms;
        cooling_ms = now;
        const uint32_t busy = cooling_works_ms;     /* a car task may work as long as it wants */
        while((HAL_GetTick() - now) < busy) {}
        (void)xTaskPeriodicDelay(&last, 1000u / COOL_FREQ);
    }
}

/* ---------------------------------------------- the side tasks */
TASK(cli_side); TASK(acc_side); TASK(dash_side);
static volatile int hangs = -1;     /* side_task_t */
static void hang(int who) { while(hangs == who) {} }

/* The UART of the command line sends 11 bytes per ms. */
static UART_HandleTypeDef uart;
static const uint8_t *sending;
static volatile uint32_t left, sent, sent_sum, text_sum, text_bytes;
static volatile bool uart_dead;
static uint32_t sum(uint32_t before, uint8_t byte) { return (before * 31u) + byte; }
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *u, const uint8_t *data, uint16_t size)
{
    (void)u;
    if(left != 0u) return HAL_BUSY;
    sending = data;
    left = size;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *u) { (void)u; left = 0u; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u, const uint8_t *data, uint16_t size, uint32_t timeout)
{
    (void)u; (void)data; (void)size; (void)timeout;
    CHECK(!"waits for every byte");
    return HAL_ERROR;
}
void test_every_ms(void)
{
    for(uint32_t i = 0u; (i < 11u) && (left != 0u) && !uart_dead; i++)
    {
        sent_sum = sum(sent_sum, *sending++);
        sent++;
        if(--left == 0u) { cli_tx_done_isr(&app.board.cli); break; }
    }
}

static volatile uint32_t lines_wanted, line_result;
static volatile logger_sd_t sd_wanted = LOGGER_SD_STATUS;
static volatile FRESULT sd_result;
static void cli_side_fn(void *arg)
{
    (void)arg;
    for(;;)
    {
        hang(SIDE_TASK_CLI);
        for(uint32_t i = 0u; lines_wanted != 0u; i++, lines_wanted--)
        {
            char line[200];
            const int n = snprintf(line, sizeof(line), "%lu %.*s", (unsigned long)i, (int)(i % 120u),
                "abcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyz");
            line_result |= (uint32_t)cli_printline(&app.board.cli, line);
            for(int k = 0; k < n; k++) text_sum = sum(text_sum, (uint8_t)line[k]);
            text_sum = sum(sum(text_sum, '\r'), '\n');
            text_bytes += (uint32_t)n + 2u;
        }
        if(sd_wanted != LOGGER_SD_STATUS)
        {
            sd_result = ecu_data_logger_sd(sd_wanted, 100u, NULL, NULL);
            sd_wanted = LOGGER_SD_STATUS;
        }
        vTaskDelay(20u);
    }
}
static void acc_side_fn(void *arg) { (void)arg; for(;;) { hang(SIDE_TASK_ACC); work_ms(5u); vTaskDelay(195u); } }
static void dash_side_fn(void *arg) { (void)arg; for(;;) { hang(SIDE_TASK_DASHBOARD); work_ms(10u); vTaskDelay(190u); } }

/* The logger hangs where it writes to the card. */
HAL_StatusTypeDef __real_HAL_SPI_Transmit(SPI_HandleTypeDef *spi, const uint8_t *data, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef __wrap_HAL_SPI_Transmit(SPI_HandleTypeDef *spi, const uint8_t *data, uint16_t size, uint32_t timeout)
{
    if(xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) hang(SIDE_TASK_LOGGER);
    return __real_HAL_SPI_Transmit(spi, data, size, timeout);
}
void __real_vTaskDelay(TickType_t time);
void __wrap_vTaskDelay(TickType_t time)
{
    if(xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) HAL_Delay(time);
    else __real_vTaskDelay(time);
}

/* ---------------------------------------------- the judge, above all but the car */
TASK(judge);
static uint32_t most_ms[SIDE_TASKS];    /* processor time of one second */
static void watch(uint32_t ms)
{
    const TaskHandle_t task[SIDE_TASKS] = {cli_side, acc_side, dash_side, app.logger_task};
    static uint32_t cycles[SIDE_TASKS][10];
    static uint32_t n;
    for(uint32_t end = HAL_GetTick() + ms; (int32_t)(end - HAL_GetTick()) > 0; n++)
    {
        for(uint32_t i = 0u; i < SIDE_TASKS; i++)
        {
            task_time_t t = {0};
            (void)task_time_get(task[i], &t);
            const uint32_t used = (t.cycles - cycles[i][n % 10u]) / (SystemCoreClock / 1000u);
            cycles[i][n % 10u] = t.cycles;
            if((n >= 10u) && (used > most_ms[i])) most_ms[i] = used;
        }
        vTaskDelay(100u);
    }
}
static void normal(const char *what, uint32_t who)
{
    print("  "); print(what);
    print_number(": most ms of a second ", most_ms[who]);
    CHECK(app.side_tasks_stopped == 0u);
    memset(most_ms, 0, sizeof(most_ms));
}
static void on_time(void) { for(uint32_t i = 0u; i < CAR_TASKS; i++) CHECK((late[i] == 0u) && (runs[i] > 100u)); }
static uint32_t session(void) { ecu_data_logger_diag_t d; ecu_data_logger_get_diag(&d); return d.active ? d.session_index : 9999u; }

static void judge_fn(void *arg)
{
    (void)arg;
    watch(5000u);
    CHECK(session() == 0u);
    normal("logging", SIDE_TASK_LOGGER);

    lines_wanted = 600u;
    watch(6000u);
    CHECK((lines_wanted == 0u) && (line_result == HAL_OK));
    CHECK((sent == text_bytes) && (sent_sum == text_sum));      /* every byte, in order */
    normal("600 lines of output", SIDE_TASK_CLI);
    uart_dead = true; lines_wanted = 60u; watch(4000u);
    CHECK((lines_wanted == 0u) && (line_result == HAL_TIMEOUT));
    uart_dead = false;
    normal("output that does not go out", SIDE_TASK_CLI);

    /* The longest work with the card. Each session takes longer to open, the last one about
     * 1.5 s, because the search for a free number starts at 0. */
    for(uint32_t i = 1u; i <= 40u; i++)
    {
        CHECK(ecu_data_logger_request_new_session());
        watch(1500u);
        for(uint32_t k = 0u; (k < 10u) && (session() != i); k++) watch(100u);
        CHECK(session() == i);
    }
    normal("40 sessions on the card", SIDE_TASK_LOGGER);
    (void)ecu_data_logger_request_stop(); watch(500u);
    sd_wanted = LOGGER_SD_SOAK;
    for(uint32_t i = 0u; (i < 300u) && (sd_wanted != LOGGER_SD_STATUS); i++) watch(100u);
    CHECK((sd_wanted == LOGGER_SD_STATUS) && (sd_result == FR_OK));
    normal("sdcard soak 100", SIDE_TASK_LOGGER);
    sd_sim.busy = true;
    CHECK(ecu_data_logger_request_new_session()); watch(8000u);
    sd_wanted = LOGGER_SD_INIT; watch(5000u);
    normal("a card that never gets ready", SIDE_TASK_LOGGER);
    sd_sim.busy = false; sd_sim.absent = true; sd_wanted = LOGGER_SD_INIT; watch(5000u);
    normal("no card", SIDE_TASK_LOGGER);
    sd_sim_reset(); CHECK(ecu_data_logger_request_new_session()); watch(6000u);
    CHECK(session() != 9999u);

    print_number("  cooling: longest time between two runs so far, ms ", cooling_gap);
    CHECK(cooling_gap <= 210u);

    /* The scheduler stopped for three seconds, as by an update. */
    vTaskSuspendAll(); HAL_Delay(3000u); (void)xTaskResumeAll();
    CHECK(late[ERR] == 0u);
    vTaskDelay(20u);
    memset((void *)late, 0, sizeof(late));
    watch(2000u);
    normal("after the scheduler was stopped", SIDE_TASK_CLI);

    on_time();

    /* A task of the car is never stopped. */
    cooling_works_ms = 1500u; watch(2500u); cooling_works_ms = 0u; watch(2500u);
    CHECK((app.side_tasks_stopped == 0u) && (eTaskGetState(cooling) != eSuspended));
    cooling_gap = 0u;

    static const char *const name[SIDE_TASKS] = {"command line", "accelerometer", "dashboard", "logger"};
    const TaskHandle_t task[SIDE_TASKS] = {cli_side, acc_side, dash_side, app.logger_task};
    uint8_t stopped = 0u;
    for(uint32_t i = 0u; i < SIDE_TASKS; i++)
    {
        const uint32_t start = HAL_GetTick();
        hangs = (int)i;
        while((app.side_tasks_stopped == stopped) && ((HAL_GetTick() - start) < 3000u)) vTaskDelay(1u);
        const uint32_t took = HAL_GetTick() - start;
        stopped |= (uint8_t)(1u << i);
        CHECK(app.side_tasks_stopped == stopped);
        CHECK(eTaskGetState(task[i]) == eSuspended);
        CHECK(took < 1300u);
        vTaskDelay(500u);
        print("  endless loop in the "); print(name[i]); print_number(": stopped after ms ", took);
        print_number("    longest time between two runs of cooling, ms ", cooling_gap);
        CHECK(cooling_gap <= 210u);
        on_time();
        cooling_gap = 0u;
        vTaskDelay(1000u);
        CHECK((app.side_tasks_stopped == stopped) && (cooling_gap <= 210u));
    }
    CHECK(ecu_data_logger_sd(LOGGER_SD_STATUS, 0u, NULL, NULL) == FR_NOT_ENABLED);
    ecu_event_row_t row;
    bool found = false;
    while(ecu_event_log_next(&row)) { found |= !strcmp(ecu_event_name(row.id), "SIDE_TASK_STOPPED") && ((row.value & 8) != 0); ecu_event_log_done(); }
    CHECK(found);
    print("PASS hung side tasks are stopped, normal work is not\n");
    finish(0);
}

void run_tests(void)
{
    logger_board_new_card();
    ecu_data_logger_init();
    cli_device_init(&app.board.cli, &uart);
    START(error, ERR_PRIO); START(can, CAN_PRIO); START(pedal, APPS_PRIO); START(brake, BPPC_PRIO); START(cooling, COOL_PRIO);
    START(cli_side, CLI_PRIO); START(acc_side, ACC_PRIO); START(dash_side, DASH_PRIO); START(judge, BSE_PRIO);
    app.cli_task = cli_side; app.acc_task = acc_side; app.dashboard_task = dash_side;
    app.logger_task = ecu_data_logger_task_start(&app);
    CHECK(app.logger_task != NULL);
    logger_board_start();
}
