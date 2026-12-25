/* acc_task_test.c - the accelerometer task always sleeps between two reads, also when
 * each read takes its full time-out. Author: Mahad Faisal* (2026) */
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "cmsis_os.h"
#include "task.h"

/* What the host headers leave out. */
typedef int32_t osStatus_t;
enum { osOK = 0, osErrorParameter = -4 };
uint32_t osKernelGetTickCount(void);
osStatus_t osDelayUntil(uint32_t ticks);
#define xTaskCreateStatic(fn, name, words, arg, prio, stack, tcb) ((void)(fn), (void)(stack), (void)(tcb), (TaskHandle_t)NULL)
#define vTaskDelete(task) ((void)(task))
#include "app/tasks/acc_task.c"

app_data_t app;
static jmp_buf stop;
static uint32_t now, reads, slept, shortest_sleep, first_read, last_read;
static bool bad;

uint32_t osKernelGetTickCount(void) { return now; }

/* As the real one: no wait when the time has passed. */
osStatus_t osDelayUntil(uint32_t ticks)
{
    const uint32_t wait = ticks - now;
    if((wait != 0u) && ((wait >> 31u) == 0u)) { slept += wait; now = ticks; return osOK; }
    return osErrorParameter;
}
void osDelay(uint32_t ticks) { slept += ticks; now += ticks; }

int mpu6050_read(mpu6050_t *dev)
{
    (void)dev;
    if(reads == 0u) first_read = now;
    else if(slept < shortest_sleep) shortest_sleep = slept;
    if(++reads > 20u) { last_read = now; longjmp(stop, 1); }
    slept = 0u;
    now += bad ? 200u : 1u;
    return bad ? 1 : 0;
}
/* The bus repair, in versions that have it: 0.4 s at worst. */
bool i2c2_bus_free(I2C_HandleTypeDef *hi2c);
bool i2c2_bus_free(I2C_HandleTypeDef *hi2c) { (void)hi2c; return true; }
void board_accelerometer_init(board_t *dev);
void board_accelerometer_init(board_t *dev) { (void)dev; now += 400u; }

static void run(bool is_bad)
{
    bad = is_bad;
    now = 0xFFFFF000u; /* over the end of the counter */
    reads = slept = 0u;
    shortest_sleep = UINT32_MAX;
    if(setjmp(stop) == 0) acc_task_fn(&app);
}

int main(void)
{
    int failed = 0;
    run(false);
    if((last_read - first_read) != (20u * 200u) || app.acc_fault) { puts("FAIL a good sensor is read every 200 ms"); failed = 1; }
    run(true);
    if((shortest_sleep < 1000u) || !app.acc_fault) { printf("FAIL slept only %u ms after a bad read\n", (unsigned)shortest_sleep); failed = 1; }
    if((COOL_PRIO <= CLI_PRIO) || (COOL_PRIO <= ACC_PRIO) || (COOL_PRIO <= DASH_PRIO)) { puts("FAIL cooling is not above the side tasks"); failed = 1; }
    if(failed == 0) puts("PASS accelerometer task: 200 ms when good, at least 1 s of sleep after a bad read");
    return failed;
}
