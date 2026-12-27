/* acc_task_test.c - the accelerometer task logs every sample of the sensor once, at the time
 * it was measured, and always sleeps after a failure. Author: Mahad Faisal* (2026) */
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "cmsis_os.h"
#include "shared/diag/task_wait.h"

#define xTaskCreateStatic(fn, name, words, arg, prio, stack, tcb) ((void)(fn), (void)(stack), (void)(tcb), (TaskHandle_t)NULL)
#define vTaskDelete(task) ((void)(task))
#define HAL_GetTick test_tick
static uint32_t now;
static uint32_t test_tick(void) { return now; }
#include "app/tasks/acc_task.c"

#define START_MS 0xFFFFF000u    /* over the end of the counter */

app_data_t app;
static jmp_buf stop;
static uint32_t failed;
#define CHECK(x) do { if(!(x)) { printf("FAIL %s: line %d: %s\n", test, __LINE__, #x); failed++; } } while(0)

/* The sensor: a sample every sample_us, numbered in x. */
static uint32_t sample_us, fifo_since_ms, taken, extra_bytes, starts, setups, freed;
static bool sensor_on, dead, stopped, always_odd;
static uint32_t late_at_ms, late_ms;    /* one long wait of the task */
/* The log. */
static uint32_t samples, last_ms, first_number, last_number, lost, worst_ms, uneven, frames;
static uint32_t shortest_sleep, end_ms;

static uint32_t measured_us(void) { return (now - fifo_since_ms) * 1000u; }
static uint32_t made(void) { return (sensor_on && !stopped) ? (measured_us() / sample_us) : 0u; }

int mpu6050_fifo_start(mpu6050_t *dev)
{
    (void)dev;
    if(dead) { now += 50u; return HAL_TIMEOUT; }
    fifo_since_ms = now;
    taken = extra_bytes = 0u;
    sensor_on = true;
    starts++;
    return HAL_OK;
}
int mpu6050_fifo_count(mpu6050_t *dev, uint16_t *bytes)
{
    (void)dev;
    if(dead) { now += 50u; return HAL_TIMEOUT; }
    const uint32_t n = ((made() - taken) * MPU6050_SAMPLE_BYTES) + extra_bytes + (always_odd ? 3u : 0u);
    *bytes = (uint16_t)((n > MPU6050_FIFO_BYTES) ? MPU6050_FIFO_BYTES : n);
    return HAL_OK;
}
int mpu6050_fifo_read(mpu6050_t *dev)
{
    if(dead) { now += 50u; return HAL_TIMEOUT; }
    taken++;
    /* The number of the sample in two of the values. */
    dev->x_acc = (float)(taken % 1000u) / 1000.0f;
    dev->x_gyro = (float)(taken / 1000u) / 10.0f;
    static uint32_t reads;
    now += 1u + (reads++ & 1u);  /* 1.5 ms */
    return HAL_OK;
}

void ecu_data_logger_own(uint32_t id, const uint8_t data[8], uint32_t ms)
{
    static uint32_t thousandths;
    frames++;
    if(id == CAN_ID_ECU_ACCELERATION)
    {
        can_ecu_acceleration_t a;
        can_ecu_acceleration_unpack(data, &a);
        thousandths = (uint32_t)a.x;
        return;
    }
    can_ecu_rotation_t r;
    can_ecu_rotation_unpack(data, &r);
    const uint32_t number = ((uint32_t)r.x * 1000u) + thousandths;
    const uint32_t real_ms = fifo_since_ms + ((number * sample_us) / 1000u);
    const int32_t off = (int32_t)(ms - real_ms);
    const uint32_t size = (uint32_t)((off < 0) ? -off : off);
    if(size > worst_ms) worst_ms = size;
    if(samples == 0u) first_number = number;
    else
    {
        if(number != (last_number + 1u)) lost++;
        if((ms - last_ms) != MPU6050_SAMPLE_MS) uneven++;
    }
    last_number = number;
    last_ms = ms;
    samples++;
}

static void step(void)
{
    if((int32_t)(now - end_ms) >= 0) longjmp(stop, 1);
}
TickType_t xTaskGetTickCount(void) { return now; }
/* As the real one: no wait when the time has passed. */
TickType_t task_wait_next(TickType_t *last, TickType_t period)
{
    const uint32_t wait = *last + period - now;
    *last += period;
    if((wait != 0u) && ((wait >> 31u) == 0u)) now = *last;
    if((late_ms != 0u) && ((int32_t)(now - late_at_ms) >= 0)) { now += late_ms; late_ms = 0u; }
    step();
    return 1u;
}
void osDelay(uint32_t ticks)
{
    if(ticks < shortest_sleep) shortest_sleep = ticks;
    now += ticks;
    step();
}
bool i2c2_bus_free(I2C_HandleTypeDef *hi2c) { (void)hi2c; freed++; return dead; }
void board_accelerometer_init(board_t *dev) { (void)dev; setups++; now += dead ? 400u : 2u; }

static void run(uint32_t ms)
{
    memset(&app, 0, sizeof(app));
    now = START_MS;
    end_ms = now + ms;
    sensor_on = false;
    samples = lost = uneven = worst_ms = frames = starts = setups = freed = 0u;
    shortest_sleep = UINT32_MAX;
    if(setjmp(stop) == 0) acc_task_fn(&app);
}

int main(void)
{
    const char *test = "exact clock";
    sample_us = 10000u;
    run(20000u);
    CHECK((samples >= 1990u) && (samples <= 2000u) && (frames == (2u * samples)));
    CHECK((first_number == 1u) && (lost == 0u) && (uneven == 0u) && (worst_ms <= 10u));
    CHECK(!app.acc_fault && (starts == 1u) && (setups == 0u));

    test = "sensor clock 5 % off";
    for(sample_us = 9500u; sample_us <= 10500u; sample_us += 1000u)
    {
        run(20000u);
        CHECK((lost == 0u) && (worst_ms <= 21u) && (uneven < (samples / 15u)));
        CHECK(!app.acc_fault && (starts == 1u));
    }
    sample_us = 10000u;

    test = "task 300 ms late";
    late_at_ms = START_MS + 1000u; late_ms = 300u;
    run(5000u);
    CHECK((lost == 0u) && (worst_ms <= 10u) && (starts == 1u) && !app.acc_fault);

    test = "task 1 s late: the FIFO is full";
    late_at_ms = START_MS + 1000u; late_ms = 1000u;
    run(5000u);
    CHECK((starts == 2u) && (setups == 0u) && !app.acc_fault && (samples > 350u) && (worst_ms <= 10u));

    test = "a count that is never whole";
    always_odd = true;
    run(5000u);
    CHECK((samples == 0u) && app.acc_fault && (setups > 0u));
    always_odd = false;

    test = "sensor asleep";
    stopped = true;
    run(5000u);
    CHECK(app.acc_fault && (setups >= 3u) && (shortest_sleep >= 1000u));
    stopped = false;

    test = "no answer";
    dead = true;
    run(20000u);
    CHECK(app.acc_fault && (samples == 0u) && (shortest_sleep >= 1000u) && (app.acc_bus_freed == freed) && (freed > 5u));
    dead = false;

    test = "priorities";
    CHECK((COOL_PRIO > CLI_PRIO) && (COOL_PRIO > ACC_PRIO) && (COOL_PRIO > DASH_PRIO));
    if(failed == 0u) puts("PASS accelerometer task: every sample once, at its time; 1 s of sleep after a failure");
    return (failed == 0u) ? 0 : 1;
}
