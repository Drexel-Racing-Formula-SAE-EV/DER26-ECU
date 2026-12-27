/* can_fuzz_test.c - random CAN frames into the ECU message readers, built with
 * the address and undefined-behaviour checkers. Real code: the receive
 * interrupt, the receive task with all its readers (AMS, inverter, AMS serial link, event log,
 * raw log), and the event log rows made from what they read. The random numbers
 * start from a fixed seed, so a failure repeats: can_fuzz_test [seed] [seconds]
 * Author: Mahad Faisal* (2026) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "app/logging/ecu_data_logger.c"
#include "app/logging/ecu_event_log.h"
#include "app/tasks/can_rx_task.h"
#include "app/update/ecu_ams_link.h"
#include "drivers/can_rx_queue.h"
#include "app/values_table.h"
#include "shared/boot/dfu_shared.h"

#define CHECK(x) do { if(!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s (seed %u, frame %lu)\n", __FILE__, __LINE__, #x, seed, frames); exit(1); \
} } while(0)

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan);

app_data_t app;
uint32_t SystemCoreClock = 216000000u;
static CAN_HandleTypeDef hcan;
static CAN_TypeDef regs;
static uint32_t tick;
static unsigned seed = 1u;
static unsigned long frames;
static uint32_t waiting;
static bool fail_next;

uint32_t osKernelGetTickCount(void) { return tick; }
uint32_t HAL_GetTick(void) { return tick; }
void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}
chip_supply_t chip_supply_get(void) { return (chip_supply_t){0}; }
bool stm32f767_cycle_counter_available(void) { return false; }
uint32_t stm32f767_cycle_counter_read(void) { return 0u; }
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *can, uint32_t fifo)
{ (void)can; (void)fifo; return waiting; }

static uint32_t rnd(uint32_t n)
{
    static uint64_t s;
    if(s == 0u) s = 0x9E3779B97F4A7C15u * (seed + 1u);
    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
    return (uint32_t)(s >> 32) % n;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo, CAN_RxHeaderTypeDef *header,
                                       uint8_t data[])
{
    static const uint8_t edge[] = {0u, 1u, 0x7Fu, 0x80u, 0xFEu, 0xFFu};
    static uint8_t count;
    CHECK((can == &hcan) && (fifo <= CAN_RX_FIFO1) && (waiting != 0u));
    waiting--;
    frames++;
    if(fail_next || (rnd(500u) == 0u)) { fail_next = false; return HAL_ERROR; }
    memset(header, 0, sizeof(*header));
    header->RTR = (rnd(20u) == 0u) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    header->IDE = (rnd(20u) == 0u) ? CAN_ID_EXT : CAN_ID_STD;
    switch(rnd(4u)) /* mostly where the readers have messages */
    {
        case 0u: header->StdId = 0x0A0u + rnd(0x30u); break;
        case 1u: header->StdId = 0x680u + rnd(0x80u); break;
        case 2u: header->StdId = (rnd(2u) != 0u) ? DFU_CAN_ID_FW : DFU_CAN_ID_CLI_OUT; break;
        default: header->StdId = (rnd(4u) == 0u) ? DER_ID_TO_ECU : rnd(0x800u); break;
    }
    const bool record = (header->StdId == DER_ID_TO_ECU) && (rnd(2u) != 0u);
    header->ExtId = rnd(0x20000000u);
    header->DLC = (rnd(4u) != 0u) ? 8u : rnd(9u);
    for(unsigned i = 0u; i < 8u; i++)
    {
        const uint32_t kind = rnd(4u);
        data[i] = (uint8_t)((kind == 0u) ? edge[rnd(sizeof(edge))] : (kind == 1u) ? rnd(16u) : rnd(256u));
    }
    if(record)
    {
        data[0] = (uint8_t)(DER_OP_RECORD + rnd(2u));
        data[4] = data[1];
        data[5] = data[6] = data[7] = 0u;
        return HAL_OK;
    }
    if(rnd(3u) == 0u) data[0] = count++; /* messages in several parts */
    if((header->StdId >= 0x6D0u) && (header->StdId < 0x6E0u)) /* more of the AMS crash frames */
    {
        static uint8_t sequence;
        if(rnd(400u) == 0u) sequence++;
        header->StdId = 0x6C5u;
        data[0] = (uint8_t)((rnd(256u) & 0xF0u) | (data[0] & 0x0Fu));
        data[1] = sequence;
    }
    return HAL_OK;
}

/* Room for the messages that the car needs, order, ages, and what is lost when the task
 * does not run at all. */
static void test_queue(void)
{
    can_rx_frame_t f = {0};
    for(uint32_t round = 0u; round < 5u; round++)
    {
        const uint32_t start = can_rx_written(), lost = can_rx_queue_lost();
        CHECK(can_rx_taken() == start);
        for(uint32_t i = 0u; i < CAN_RX_QUEUE_LENGTH; i++)
        {
            f.tick = i;
            f.needed = false;
            const bool passive = can_rx_put_isr(&f);
            CHECK(passive == ((can_rx_written() - start - (passive ? 1u : 0u)) < (CAN_RX_QUEUE_LENGTH - CAN_RX_QUEUE_RESERVED)));
            f.needed = true;
            CHECK(passive || can_rx_put_isr(&f) || ((can_rx_written() - start) == CAN_RX_QUEUE_LENGTH));
        }
        CHECK(((can_rx_written() - start) == CAN_RX_QUEUE_LENGTH) && !can_rx_put_isr(&f));
        CHECK((can_rx_queue_lost() > lost) && (can_rx_queue_most() == CAN_RX_QUEUE_LENGTH));
        for(uint32_t i = 0u; i < CAN_RX_QUEUE_LENGTH; i++) CHECK(can_rx_take(&f) && (f.tick == i));
        CHECK(!can_rx_take(&f));
    }
}

/* A receive fault may clear only by messages that came after it. */
static void test_fault_mark(void)
{
    canbus_t *const canbus = &app.board.canbus;
    can_rx_frame_t f = {.id = CM200_FAULTS_CAN_ID, .tick = tick, .length = 8u, .is_standard = true, .needed = true};
    CHECK(can_rx_put_isr(&f) && can_rx_put_isr(&f));
    waiting = 1u;
    fail_next = true;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
    CHECK(app.canbus_rx_fault && (app.can_rx_fault_accept_mark == canbus->rx0_accepted_count));
    can_rx_drain(&app);
    CHECK(app.can_rx_fault_accept_mark == canbus->rx0_accepted_count);
    CHECK(can_rx_put_isr(&f));
    can_rx_drain(&app);
    CHECK((app.can_rx_fault_accept_mark + 1u) == canbus->rx0_accepted_count);
    app.canbus_rx_fault = false;
}

/* The last crash of the ECU, for a laptop that asks. */
uint32_t ecu_crash_run(void) { return 3u; }
bool ecu_crash_last(crash_record_t *out, bool *is_new)
{
    *out = (crash_record_t){ .sequence = 5u, .kind = CRASH_PANIC };
    *is_new = true;
    return true;
}
bool ecu_crash_last_calls(crash_calls_t *out)
{
    *out = (crash_calls_t){ .sequence = 5u, .count = 1u };
    return true;
}

static void random_frames(uint32_t burst)
{
    for(; burst != 0u; burst--)
    {
        tick += rnd(20u);
        waiting = rnd(4u);
        if(rnd(2u) != 0u) HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
        else HAL_CAN_RxFifo1MsgPendingCallback(&hcan);
        if(rnd(8u) != 0u) can_rx_drain(&app);   /* sometimes the task comes late */
    }
}

/* What the CAN task answers to the requests among them. */
static uint32_t replies;
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task) { CHECK(task != NULL); return 100u; }
HAL_StatusTypeDef canbus_send_after_torque(canbus_t *dev, const canbus_packet_t *packet, bool quiet)
{
    (void)dev;
    CHECK(quiet && (packet->id == DER_ID_FROM_ECU) && ((packet->data[0] & 0x80u) != 0u) && (packet->data[3] <= DER_READ_ONLY));
    replies++;
    return HAL_OK;
}

/* `ams ...` on the ECU's serial port: frames arrive while it waits. */
static uint32_t lines;
int cli_printline(cli_t *cli, char *line)
{
    (void)cli;
    CHECK(strnlen(line, 200u) < 200u);
    lines++;
    return 0;
}
osStatus_t osDelay(uint32_t ms)
{
    tick += ms;
    random_frames(rnd(rnd(20u) == 0u ? 20000u : 20u));
    app.board.cli.msg_pending = rnd(100u) == 0u;
    return osOK;
}

int main(int argc, char **argv)
{
    if(argc > 1) seed = (unsigned)strtoul(argv[1], NULL, 0);
    const double seconds = (argc > 2) ? atof(argv[2]) : 0.0;
    canbus_t *const canbus = &app.board.canbus;
    hcan.Instance = &regs;
    canbus->hcan = &hcan;
    canbus->after.limit = 1u;
    app.apps_task = app.canbus_task = (TaskHandle_t)&hcan;
    for(uint32_t i = 0u; i < ecu_values.count; i++)
    {
        const der_value_t *const v = &ecu_values.table[i];
        CHECK((v->name[0] != 0) && (v->name[DER_NAME_CHARS] == 0) && (v->unit[DER_UNIT_CHARS] == 0));
        for(uint32_t k = 0u; k < i; k++) CHECK(strcmp(v->name, ecu_values.table[k].name) != 0);
    }
    ecu_event_log_init();
    g_logger.capture_active = true;
    wanted.raw_enabled = true;
    test_queue();
    test_fault_mark();
    const clock_t start = clock();
    uint32_t rows = 0u, crashes = 0u;
    while((frames < 1000000ul) || (((double)(clock() - start) / CLOCKS_PER_SEC) < seconds))
    {
        random_frames(rnd(100u) + 1u);
        ecu_values_answer(canbus, tick, rnd(4u) != 0u);
        if(rnd(500u) == 0u)
        {
            app.board.cli.msg_pending = false;
            (void)ecu_ams_cli(&app.board.cli, "why");
            char text[128];
            (void)ecu_ams_fw_text(text, sizeof(text), NULL);
        }
        CHECK(ring_used() < LOGGER_RAW_RING_CAPACITY);
        g_logger.raw_tail = (rnd(2u) != 0u) ? raw_ring.head : g_logger.raw_tail;
        ecu_event_log_sample(&app, rnd(16u), tick);
        ecu_event_row_t row;
        while(ecu_event_log_next(&row))
        {
            char text[96];
            ecu_event_detail(&row, text, sizeof(text));
            CHECK(memchr(text, 0, sizeof(text)) != NULL);
            CHECK(ecu_event_name(row.id) != NULL);
            ecu_event_log_done();
            rows++;
        }
        crash_record_t crash;
        crash_calls_t calls;
        crashes = ecu_event_log_ams_crash(&crash, &calls);
        for(uint8_t page = 0u; page < 8u; page++) (void)ecu_event_log_supply(page, tick);
        (void)ecu_ams_register_name(ecu_event_log_ams_register());
    }
    CHECK((canbus->rx_accepted_count > 10000u) && (canbus->rx_malformed_count > 1000u) && (rows > 100u) &&
          (crashes > 10u) && (lines > 100u) &&
          (replies > 1000u) && (ecu_values.dropped > 100u));
    printf("PASS CAN fuzz: %lu random frames, seed %u, %.0f s; %lu accepted, %lu refused, %u event rows, %u AMS crash records, %u lines from the AMS, %u replies to a laptop\n",
           frames, seed, (double)(clock() - start) / CLOCKS_PER_SEC, (unsigned long)canbus->rx_accepted_count,
           (unsigned long)canbus->rx_malformed_count, (unsigned)rows, (unsigned)crashes, (unsigned)lines, (unsigned)replies);
    return 0;
}
