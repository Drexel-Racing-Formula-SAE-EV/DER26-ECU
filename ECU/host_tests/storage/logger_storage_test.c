/*
 * logger_storage_test.c
 *
 * The real data logger, FatFs and SD driver against the simulated card. Fails one
 * block write at every position in turn: every file must be logging again within
 * 6 s, and a damaged block must never end up in a file.
 * Author: Mahad Faisal* (2026)
 */
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "storage/sd_card_sim.h"
/* The run ends only where the logger waits for its next pass, not inside the SD driver. */
void next_pass(uint32_t ms);
#include "cmsis_os.h"
#define osDelay next_pass
#include "../../app/logging/ecu_data_logger.c"
#undef osDelay
#include "app/logging/ecu_rtos_log.h"
#include "shared/diag/fpu_flags.h"
#include "drivers/task_time.h"

app_data_t app;
SPI_HandleTypeDef hspi6;
uint8_t retUSER;
char USERPath[4];
void MX_FATFS_Init(void)
{
    FATFS_UnLinkDriver(USERPath);
    retUSER = FATFS_LinkDriver(&USER_Driver, USERPath);
}
DWORD get_fattime(void) { return (1u << 21u) | (1u << 16u); }

static unsigned failures;
#define CHECK(x, ...) do { if(!(x)) { printf("FAIL %s:%d %s: ", __FILE__, __LINE__, #x); \
    printf(__VA_ARGS__); puts(""); if(++failures > 20u) exit(1); } } while(0)

#define IMAGE_BLOCKS 2048u /* boot sector, FAT and root directory */
static uint8_t image[IMAGE_BLOCKS][512];
static jmp_buf stop;
static uint32_t end_ms, pull_ms, plug_ms;
static uint32_t good_ms, longest_gap_ms;
static bool events, commands;
static bool at_ms(uint32_t ms) { return (sd_sim_ms >= ms) && (sd_sim_ms < (ms + 20u)); }

void ecu_dfu_image_text(char *out, size_t size) { (void)snprintf(out, size, "ecu"); }
bool ecu_ams_fw_text(char *out, size_t size, uint32_t *crc)
{
    (void)snprintf(out, size, "ams");
    if(crc != NULL) *crc = 1u;
    return true;
}
TaskHandle_t xTaskCreateStatic(void (*fn)(void *), const char *name, uint32_t depth,
                              void *arg, UBaseType_t prio, StackType_t *stack, StaticTask_t *tcb)
{
    (void)fn; (void)name; (void)depth; (void)arg; (void)prio; (void)stack;
    return tcb;
}

/* The registers themselves are in unit/reg_check_test.c. */
uint8_t ecu_brownout_code(void) { return 4u; }
static bool register_flip;
chip_supply_t chip_supply_get(void)
{
    return (chip_supply_t){ .valid = true, .supply_mv = 3287u, .temp_deci_c = 365,
                            .dips = (sd_sim_ms >= 5000u) ? 1u : 0u };
}
void ecu_reg_check_poll(uint32_t now, reg_report_t report)
{
    if(register_flip && now >= 6000u) { register_flip = false; report(NULL, 15u, "SPI6_CR1", 0x344u, 0x345u); }
}

/* The crash this run starts with, and what the AMS sends about its own. */
static bool with_crash;
static const crash_record_t ecu_crash = { .sequence = 7u, .board = CRASH_BOARD_ECU,
    .kind = CRASH_PANIC, .reason = 1u, .boot = 3u, .uptime_ms = 61234u, .pc = 0x08034D0Au,
    .lr = 0x08034CF9u, .cfsr = 0x8200u, .firmware_crc = 0x11223344u, .task = "CAN task" };
static const crash_record_t ams_crash = { .sequence = 0x1234u, .board = CRASH_BOARD_AMS,
    .kind = CRASH_WATCHDOG, .reason = 5u, .boot = 9u, .uptime_ms = 4711u, .stuck_tasks = 0x10u,
    .firmware_crc = 0xAABBCCDDu };
bool ecu_crash_last(crash_record_t *out, bool *is_new)
{
    *out = ecu_crash;
    *is_new = with_crash;
    return with_crash;
}
void ecu_crash_text(const crash_record_t *r, char *out, size_t size)
{
    (void)snprintf(out, size, "number=%lu pc=0x%08lX", (unsigned long)r->sequence, (unsigned long)r->pc);
}

static const crash_calls_t ecu_calls = { .sequence = 7u, .kind = CRASH_CALLS, .count = 2u,
    .address = { 0x08034D0Au, 0x00000120u } };
static const crash_calls_t ams_calls = { .sequence = 0x1234u, .kind = CRASH_CALLS, .count = 3u,
    .address = { 0x08034D0Au, 0x00000120u, 0x08030000u } };
bool ecu_crash_last_calls(crash_calls_t *out) { *out = ecu_calls; return true; }
void ecu_crash_calls_text(const crash_calls_t *c, char *out, size_t size)
{
    (void)snprintf(out, size, "number=%lu count=%u last=0x%08lX", (unsigned long)c->sequence, c->count,
                   (unsigned long)c->address[c->count - 1u]);
}

host_can_t host_can1 = { .ESR = (3u << 24u) | (17u << 16u) };
uint32_t SystemCoreClock = 216000000u;
TaskHandle_t xTaskGetIdleTaskHandle(void) { return NULL; }
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task) { (void)task; return 77u; }
uint8_t fpu_flags_take(const void *task) { return (task == app.apps_task) ? RUN_FPU_DIVIDE : 0u; }
bool task_time_get(const void *task, task_time_t *out)
{
    /* The APPS task runs a tenth of the time. */
    *out = (task_time_t){ .cycles = (uint32_t)(sd_sim_ms * 21600ull), .longest = 216000u };
    return (task != NULL) && (task == app.apps_task);
}
static bool all_logging(void)
{
    return g_logger.diag.active && !g_logger.file_failed && g_logger.decoded_open &&
           g_logger.raw_open && g_logger.event_open;
}

static bool running;
void osDelay(uint32_t ms)
{
    const uint8_t data[8] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u};
    sd_sim_ms += ms;
    if(!running) return;
    ecu_data_logger_can_rx(0x100u, true, false, 8u, data, true, false, true, HAL_GetTick());
    if(commands)
    {
        /* What the command line asks for, one after the other. */
        if(at_ms(3000u)) ecu_data_logger_mark(77u);
        if(at_ms(4000u)) (void)ecu_data_logger_request_stop();
        if(at_ms(5000u)) { wanted.sd_command = LOGGER_SD_SOAK; wanted.sd_number = 3u; wanted.sd_count++; }
        if(at_ms(7000u)) (void)ecu_data_logger_request_new_session();
        if(at_ms(8000u)) ecu_data_logger_set_raw(false);
    }
    if(events)
    {
        /* Two AMS frames as the AMS sends them, and an IMD fault for 400 ms. */
        const uint8_t why[8] = {0xBBu, 0x01u, 0x01u, 0x10u, 0x81u, 0x12u, 14u, 9u};
        const uint8_t quiet[8] = {0xC9u};
        const uint8_t noise[8] = {0x12u, 5u, 255u, 0u, 2u, 4u, 7u, (4u << 5u) | 13u};
        const bool blocked = (sd_sim_ms >= 4000u) && (sd_sim_ms < 6500u);
        ecu_data_logger_can_rx(0x6C3u, true, false, 8u, blocked ? why : quiet, true, false, true, HAL_GetTick());
        if((sd_sim_ms / 1000u) != ((sd_sim_ms - ms) / 1000u))
        {
            ecu_data_logger_can_rx(0x6C4u, true, false, 8u, noise, true, false, true, HAL_GetTick());
            if(sd_sim_ms < 9000u) can_errors_note(&app.can_errors, 1u);
            const uint8_t chip3[8] = {0x02u, 1u, 0x13u, 0x88u, 0xFFu, 0xCEu, 0x0Cu, 0x80u};
            const uint8_t cpu[8] = {0x04u, 0x21u, 0x0Cu, 0xDAu, 0x01u, 0x9Cu, 0u, (sd_sim_ms >= 6000u) ? 3u : 0u};
            ecu_data_logger_can_rx(0x6C6u, true, false, 8u, chip3, true, false, true, HAL_GetTick());
            ecu_data_logger_can_rx(0x6C6u, true, false, 8u, cpu, true, false, true, HAL_GetTick());
            uint8_t part[8];
            crash_frame_encode(&ams_crash, (uint8_t)((sd_sim_ms / 1000u) % CRASH_FRAME_PARTS), 0u, part);
            ecu_data_logger_can_rx(0x6C5u, true, false, 8u, part, true, false, true, HAL_GetTick());
            crash_calls_encode(&ams_calls, (uint8_t)((sd_sim_ms / 1000u) % CRASH_CALLS_PARTS), 0u, part);
            ecu_data_logger_can_rx(0x6C5u, true, false, 8u, part, true, false, true, HAL_GetTick());
        }
        app.imd_fail = (sd_sim_ms >= 5000u) && (sd_sim_ms < 5400u);
        app.canbus_fault = (sd_sim_ms >= 7000u) && (sd_sim_ms < 9500u);
        ecu_event_log_sample(&app, 0u, sd_sim_ms);
    }
    if(pull_ms != 0u) sd_sim.absent = (sd_sim_ms >= pull_ms) && (sd_sim_ms < plug_ms);
    if(all_logging() && (g_logger.diag.last_good_tick != 0u) &&
       ((uint32_t)(sd_sim_ms - g_logger.diag.last_good_tick) < 1500u))
    {
        if((good_ms != 0u) && ((sd_sim_ms - good_ms) > longest_gap_ms))
        {
            longest_gap_ms = sd_sim_ms - good_ms;
        }
        good_ms = sd_sim_ms;
    }
}
void next_pass(uint32_t ms)
{
    osDelay(ms);
    if(sd_sim_ms >= end_ms) longjmp(stop, 1);
}

static void run(uint32_t ms)
{
    sd_sim_ms = 0u;
    good_ms = longest_gap_ms = 0u;
    end_ms = ms;
    USER_SPI_force_not_ready();
    sdcard_service_init();
    ecu_data_logger_init();
    g_logger.diag.auto_start = true;
    running = true;
    if(setjmp(stop) == 0) logger_task_fn(&app);
    running = false;
}

/* The scheduler's numbers. A timeline waits in RAM at the start of every run. */
static timeline_t line;
static bool line_waits;
const timeline_t *timeline_frozen(void) { return line_waits ? &line : NULL; }
void timeline_release(void) { line_waits = false; }
void timeline_add(uint32_t what, uint32_t who, uint32_t more) { (void)what; (void)who; (void)more; }
bool timeline_freeze(timeline_reason_t reason, uint8_t who) { (void)reason; (void)who; return false; }
timeline_irq_t timeline_irq_time(void)
{
    /* 5 % of the time, 4,000 a second. */
    return (timeline_irq_t){ .cycles = (uint32_t)(sd_sim_ms * 10800ull), .longest = 21600u, .count = sd_sim_ms * 4u };
}
TickType_t xTaskGetTickCount(void) { return sd_sim_ms; }
void task_wait_count(TickType_t *last, TickType_t period) { (void)last; (void)period; }
bool task_wait_get(TaskHandle_t task, task_wait_t *out)
{
    *out = (task_wait_t){ .late = 3u, .skipped = 70000u, .longest_job = 216000u };
    return (task != NULL) && (task == app.bse_task);
}
lock_wait_t lock_wait_read(const lock_wait_t *lock) { return *lock; }
rtos_queue_t ecu_ams_link_queue(void) { return (rtos_queue_t){0}; }

#if ECU_CRASH_DUMP
/* A crash dump waits in RAM at the start of every run of this build. */
static uint8_t dump_data[20004];
static bool dump_waits;
const uint8_t *crash_dump_waiting(uint32_t *size)
{
    *size = sizeof(dump_data);
    return dump_waits ? dump_data : NULL;
}
void crash_dump_done(void) { dump_waits = false; }
#endif

static void new_card(void)
{
    line_waits = true;
#if ECU_CRASH_DUMP
    dump_waits = true;
#endif
    sd_sim_reset();
    memcpy(sd_sim_blocks, image, sizeof(image));
}

/* Every line of every closed or synced file must be whole and in order. */
static unsigned read_back(unsigned *gaps)
{
    unsigned rows = 0u;
    *gaps = 0u;
    CHECK(sdcard_service_card_init() == FR_OK, "card init");
    CHECK(sdcard_service_mount() == FR_OK, "mount");
    for(unsigned session = 0u; session < 20u; session++)
    {
        static char text[400000];
        FIL f;
        UINT n = 0u;
        char name[13];
        (void)snprintf(name, sizeof(name), "ECU%03u.CSV", session);
        if(f_open(&f, name, FA_READ) != FR_OK) break;
        CHECK(f_read(&f, text, sizeof(text) - 1u, &n) == FR_OK, "%s", name);
        (void)f_close(&f);
        text[n] = '\0';
        unsigned long last = 0u, row = 0u, expect = 0u;
        for(char *p = strchr(text, '\n'); (p != NULL) && (p[1] != '\0'); p = strchr(p + 1, '\n'))
        {
            unsigned long ms;
            if(strchr(p + 1, '\n') == NULL) break; /* cut off by the end of the run */
            CHECK(sscanf(p + 1, "%lu,%lu,", &ms, &row) == 2, "%s row %lu", name, expect);
            CHECK(ms > last, "%s time", name);
            last = ms;
            expect++;
            rows++;
        }
        (void)snprintf(name, sizeof(name), "EVT%03u.CSV", session);
        CHECK(f_open(&f, name, FA_READ) == FR_OK, "%s", name);
        CHECK(f_read(&f, text, sizeof(text) - 1u, &n) == FR_OK, "%s", name);
        (void)f_close(&f);
        text[n] = '\0';
        if(strstr(text, "LOG_GAP") != NULL) (*gaps)++;
    }
    return rows;
}

/* A frame of the ECU's own keeps the time that it belongs to, and goes nowhere without a session. */
static void test_own_frame(void)
{
    const uint8_t data[8] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u};
    ecu_data_logger_init();
    ecu_data_logger_own(0x706u, data, 1234u);
    CHECK(raw_ring.head == 0u, "logged without a session");
    g_logger.capture_active = true;
    ecu_data_logger_own(0x706u, data, 1234u);
    const logger_raw_record_t *const r = &raw_ring.records[0];
    CHECK((raw_ring.head == 1u) && (r->timestamp_ms == 1234u) && (r->id == 0x706u) && (r->dlc == 8u) &&
          (r->flags == 1u) && (memcmp(r->data, data, 8u) == 0), "at %lu ms", (unsigned long)r->timestamp_ms);
}

int main(void)
{
    test_own_frame();
    static uint8_t work[4096];
    unsigned gaps;
    app.reset_cause = 0x04000000u;

    /* An empty card, kept to start every run from. */
    for(size_t i = 0u; i < sizeof(line); i++) ((uint8_t *)&line)[i] = (uint8_t)((i * 5u) ^ (i >> 8u));
    line.uptime_ms = 4242u;
    static uint32_t handle[2];
    app.bse_task = (TaskHandle_t)&handle[0];
    app.cool_task = (TaskHandle_t)&handle[1];
    app.adc3_wait = (lock_wait_t){ .longest = 648000u, .waited = app.bse_task,
        .held = app.cool_task, .waits = 200u, .timeouts = 2u };
    app.board.canbus.tx_replaced_count = 5u;
    sd_sim_reset();
    sdcard_service_init();
    CHECK(sdcard_service_card_init() == FR_OK, "%s", "card init");
    CHECK(f_mkfs(USERPath, FM_ANY, 0u, work, sizeof(work)) == FR_OK, "%s", "mkfs");
    memcpy(image, sd_sim_blocks, sizeof(image));
#if ECU_CRASH_DUMP
    for(size_t i = 0u; i < sizeof(dump_data); i++) dump_data[i] = (uint8_t)((i * 7u) ^ (i >> 8u));
#endif

    /* Nothing wrong. */
    const uint32_t length = 12000u;
    new_card(); run(length);
    const uint32_t writes = sd_sim.writes, reads = sd_sim.reads;
    CHECK(all_logging() && (longest_gap_ms < 100u), "gap %u ms", (unsigned)longest_gap_ms);
    CHECK(sd_sim.crc_on && (sd_sim.crc_errors == 0u), "%u CRC errors", (unsigned)sd_sim.crc_errors);
    CHECK((read_back(&gaps) > 100u) && (gaps == 0u), "%u gaps", gaps);
    printf("PASS a good card: %u blocks written, %u read, checksums on\n",
           (unsigned)writes, (unsigned)reads);

    /* One try fails: the retry repairs it and nobody notices. */
    for(uint32_t n = 1u; n <= writes; n++)
    {
        new_card(); sd_sim.refuse_from = n; sd_sim.refuse_count = 1u;
        run(length);
        CHECK(all_logging() && (longest_gap_ms < 100u) && (g_logger.diag.write_errors == 0u),
              "write %u, gap %u ms", (unsigned)n, (unsigned)longest_gap_ms);
    }
    puts("PASS a failed block is written again without a gap, at every position");

    /* All four tries fail: a new session, and all files log again within 6 s. */
    uint32_t worst = 0u;
    for(uint32_t n = 1u; n <= writes; n++)
    {
        new_card(); sd_sim.refuse_from = n; sd_sim.refuse_count = 4u;
        run(length + 8000u);
        CHECK(all_logging(), "write %u, not logging, error %u", (unsigned)n,
              (unsigned)g_logger.diag.last_error);
        CHECK(longest_gap_ms <= 6000u, "write %u, gap %u ms", (unsigned)n, (unsigned)longest_gap_ms);
        CHECK(sd_sim_ms - good_ms < 100u, "write %u", (unsigned)n);
        const bool running = g_logger.diag.auto_stop_count != 0u;
        CHECK(read_back(&gaps) > 100u, "write %u", (unsigned)n);
        if(running) CHECK(gaps == 1u, "write %u, %u gaps", (unsigned)n, gaps);
        if(longest_gap_ms > worst) worst = longest_gap_ms;
    }
    printf("PASS after a failed write at every position all files log again, longest gap %u ms\n",
           (unsigned)worst);

    /* The card fails for a long time, then works again. */
    new_card(); sd_sim.refuse_from = 60u; sd_sim.refuse_count = 200u;
    run(120000u);
    CHECK(all_logging() && (g_logger.diag.auto_stop_count >= 1u), "restarts %u",
          (unsigned)g_logger.diag.auto_stop_count);
    printf("PASS the logger keeps trying: %u sessions lost, then logging\n",
           (unsigned)g_logger.diag.auto_stop_count);

    /* Card pulled for 30 s. */
    new_card(); pull_ms = 6000u; plug_ms = 36000u;
    run(50000u);
    pull_ms = 0u;
    CHECK(all_logging() && (longest_gap_ms < 38000u), "gap %u ms", (unsigned)longest_gap_ms);
    (void)read_back(&gaps);
    CHECK(gaps == 1u, "%u gaps", gaps);
    puts("PASS a card pulled for 30 s logs again after it is back");

    /* One damaged bit on the wires, either way, at every position. */
    for(uint32_t n = 1u; n < writes; n++) /* the last one may fall behind the end */
    {
        new_card(); sd_sim.flip_write = n; run(length);
        CHECK(all_logging() && (longest_gap_ms < 100u) && (sd_sim.crc_errors == 1u),
              "write %u", (unsigned)n);
        (void)read_back(&gaps);
    }
    for(uint32_t n = 1u; n <= reads; n++)
    {
        new_card(); sd_sim.flip_read = n; run(length);
        CHECK(all_logging() && (longest_gap_ms < 100u), "read %u", (unsigned)n);
    }
    puts("PASS a damaged block is noticed by its checksum and sent again");

    /* An old card without CMD59 works as before. */
    new_card(); sd_sim.no_crc_command = true; run(length);
    CHECK(all_logging() && !sd_sim.crc_on && (longest_gap_ms < 100u), "gap %u ms",
          (unsigned)longest_gap_ms);
    puts("PASS a card without checksums still logs");

    /* The logger also does the card commands of the command line. */
    commands = true;
    new_card(); run(9000u);
    commands = false;
    CHECK(g_logger.sd_seen == wanted.sd_count && g_logger.sd_result == FR_OK && g_logger.sd_passed == 3u &&
          g_logger.sd_diag.write_pass == 3u && g_logger.sd_diag.mounted, "%u passed", (unsigned)g_logger.sd_passed);
    CHECK(g_logger.diag.active && g_logger.diag.session_index == 1u && !g_logger.file_failed, "%u",
          (unsigned)g_logger.diag.session_index);
    CHECK(g_logger.raw_tail == raw_ring.head && raw_ring.dropped == 0u, "%u", (unsigned)raw_ring.dropped);
    CHECK(sdcard_service_card_init() == FR_OK && sdcard_service_mount() == FR_OK, "%s", "mount");
    static char rows[20000];
    FIL sheet;
    UINT got_rows = 0u;
    CHECK(f_open(&sheet, "EVT000.CSV", FA_READ) == FR_OK && f_read(&sheet, rows, sizeof(rows) - 1u, &got_rows) == FR_OK &&
          f_close(&sheet) == FR_OK, "%s", "EVT000");
    CHECK(strstr(rows, ",MARK,77,operator_marker,") != NULL && strstr(rows, ",STOP,0,") != NULL, "%s", rows);
    puts("PASS mark, stop, card test, new session and raw off, asked for by the command line");

    /* Events, noise counters and the crash records of both boards. */
    new_card(); events = true; run(6000u);  /* its last events are still in RAM */
    new_card(); events = with_crash = register_flip = true; app.apps_task = (TaskHandle_t)&app; run(12000u);
    events = false;
    static char evt[60000], meta[4096], csv[60000];
    FIL f;
    UINT n = 0u;
    CHECK(sdcard_service_card_init() == FR_OK && sdcard_service_mount() == FR_OK, "%s", "mount");
    CHECK(f_open(&f, "EVT000.CSV", FA_READ) == FR_OK, "%s", "EVT");
    (void)f_read(&f, evt, sizeof(evt) - 1u, &n); (void)f_close(&f);
    CHECK(f_open(&f, "META000.TXT", FA_READ) == FR_OK, "%s", "META");
    (void)f_read(&f, meta, sizeof(meta) - 1u, &n); (void)f_close(&f);
    CHECK(f_open(&f, "ECU000.CSV", FA_READ) == FR_OK, "%s", "ECU");
    (void)f_read(&f, csv, sizeof(csv) - 1u, &n); (void)f_close(&f);
    if(getenv("SHOW") != NULL) printf("%s\n%s\n", evt, meta);
    CHECK(strstr(evt, ",ECU_CRASH,7,number=7 pc=0x08034D0A,,\r\n") != NULL, "%s", evt);
    CHECK(strstr(evt, ",IMD;value 0;start,,\r\n") != NULL && strstr(evt, ",IMD;value 0;end,,\r\n") != NULL &&
          strstr(evt, "BEFORE_CRASH,5") != NULL, "%s", evt);
    CHECK(strstr(evt, ",AMS_CRASH,4660,number=4660 pc=0x00000000,,\r\n") != NULL, "%s", evt);
    CHECK(strstr(meta, "ECU_CRASH_CALLS number=7 count=2 last=0x00000120") != NULL, "%s", meta);
    CHECK(strstr(evt, ",AMS_CRASH_CALLS,4660,number=4660 count=3 last=0x08030000,,\r\n") != NULL, "%s", evt);
    CHECK((strstr(meta, "ECU_CRASH number=7") != NULL) && (strstr(meta, "AMS_CRASH number=4660") != NULL),
          "%s", meta);
    CHECK(strstr(evt, ",IMD,0,start,0,1\r\n") != NULL, "%s", evt);
    CHECK(strstr(evt, ",ECU_SUPPLY_DIP,1,start,") != NULL, "%s", evt);
    CHECK(strstr(evt, ",AMS_SUPPLY_DIP,3,start,") != NULL, "%s", evt);
    CHECK(strstr(evt, ",AMS_RESET_REASON,2,brown_out") != NULL, "%s", evt);
    const char *row = strstr(evt, ",IMD,0,end,");
    unsigned duration = 0u, shut_down = 0u;
    CHECK(row != NULL && sscanf(row, ",IMD,0,end,%u,%u", &duration, &shut_down) == 2 &&
          duration >= 370u && duration <= 400u && shut_down == 1u, "%s", evt);
    row = strstr(evt, ",CAN_FAULT,0,end,");
    CHECK(row != NULL && sscanf(row, ",CAN_FAULT,0,end,%u,%u", &duration, &shut_down) == 2 &&
          duration >= 2450u && duration <= 2500u && shut_down == 1u, "%s", evt);
    CHECK(strstr(evt, ",AMS_VOLTAGE,") != NULL && strstr(evt, "cell segment 3 number 15;reason 9") != NULL,
          "%s", evt);
    CHECK(strstr(evt, ",REGISTER_CHANGED,15,SPI6_CR1 0x00000344 to 0x00000345,,") != NULL, "%s", evt);
    CHECK(strstr(evt, ",AMS_REGISTER_CHANGED,13,SPI6_CR1,,") != NULL &&
          strstr(evt, ",AMS_BROWNOUT_LEVEL,4,level 3 (2.7 V),,") != NULL, "%s", evt);
    CHECK(strstr(evt, ",AMS_TEST_RELAXED,1,") != NULL && strstr(evt, ",AMS_TEST_RELAXED,0,") == NULL, "%s", evt);
    CHECK(strstr(meta, "brownout_level=level 3 (2.7 V)") != NULL, "%s", meta);
    CHECK(strstr(evt, ",AMS_HARD_FAULT,") != NULL && strstr(evt, ",AMS_TEMPERATURE,") != NULL, "%s", evt);
    /* Totals of the noise frames in the last row: 11 frames. */
    CHECK(strstr(csv, ",11,22,55,2805,0,22,44,77,") != NULL, "%u bytes %s", n, csv + strlen(csv) - 700);
    /* The ECU's own processor time and CAN errors, in the raw log. */
    static uint8_t raw[400000];
    CHECK(f_open(&f, "CAN000.BIN", FA_READ) == FR_OK, "%s", "CAN");
    (void)f_read(&f, raw, sizeof(raw), &n); (void)f_close(&f);
    unsigned task_rows = 0u, error_rows = 0u, stuff = 0u, wrong = 0u, pages[4] = {0};
    for(size_t at = 32u; (at + sizeof(logger_raw_record_t)) <= n; at += sizeof(logger_raw_record_t))
    {
        logger_raw_record_t rec;
        memcpy(&rec, &raw[at], sizeof(rec));
        const unsigned cpu = ((unsigned)rec.data[2] << 8u) | rec.data[3];
        if((rec.id == 0x6F2u) && (rec.data[0] == 0u) && (++task_rows > 1u) &&
           ((rec.data[1] != 2u) || (cpu < 98u) || (cpu > 102u) || (rec.data[5] != 100u))) wrong++;
        if((rec.id == 0x6F4u) && (rec.data[0] < 4u))
        {
            static const uint8_t page[4][8] = {
                { 0u, 1u, 0u, 3u, 0xFFu, 0xFFu, 0u, 100u },             /* BSE: 1 ms */
                { 1u, 0u, 0u, 50u, 0u, 10u, 0x0Fu, 0xA0u },             /* 5 %, 0.1 ms, 4000 */
                { 2u, 0u, 0x01u, 0x2Cu, 1u, 6u, 200u, 2u },             /* BSE waited 3 ms for cooling */
                { 3u, 0u, 0u, 1u, 0u, 1u, 0u, 5u } };                   /* torque command: 5 replaced */
            if(rec.data[1] == page[rec.data[0]][1])
            {
                if((++pages[rec.data[0]] > 1u) && (memcmp(rec.data, page[rec.data[0]], 8u) != 0)) wrong++;
            }
            if((rec.data[0] == 3u) && (rec.data[1] == 1u) && ((rec.data[4] != 1u) || (rec.data[5] != 255u))) wrong++;
        }
        if(rec.id != 0x6F3u) continue;
        error_rows++;
        stuff += rec.data[1];
        if((rec.data[6] != 17u) || (rec.data[7] != 3u) || (rec.data[5] != 0u)) wrong++;
    }
    CHECK(task_rows >= 6u && error_rows >= 9u && stuff >= 8u && stuff <= app.can_errors.stuff && wrong == 0u,
          "%u %u %u %u", task_rows, error_rows, stuff, wrong);
    for(uint32_t i = 0u; i < 4u; i++) CHECK(pages[i] >= 9u && pages[i] <= 13u, "page %u: %u", (unsigned)i, pages[i]);
    static uint8_t copy[sizeof(line) + 1u];
    CHECK(f_open(&f, "TL000_00.BIN", FA_READ) == FR_OK, "%s", "TL");
    CHECK(f_read(&f, copy, sizeof(copy), &n) == FR_OK && f_close(&f) == FR_OK && n == sizeof(line) &&
          memcmp(copy, &line, sizeof(line)) == 0 && !line_waits, "%u bytes", n);
    CHECK(strstr(evt, ",TIMELINE,4242,TL000_00.BIN,") != NULL, "%s", evt);
    puts("PASS events, AMS noise counters and both boards' crash records are in the files");

#if ECU_CRASH_DUMP
    /* The dump of that run, and what happens to it when the card has a problem. */
    static uint8_t got[sizeof(dump_data) + 1u];
#define DUMP_ON_CARD() ((f_open(&f, "CRASH000.DMP", FA_READ) == FR_OK) && \
    (f_read(&f, got, sizeof(got), &n) == FR_OK) && (f_close(&f) == FR_OK) && \
    (n == sizeof(dump_data)) && (memcmp(got, dump_data, sizeof(dump_data)) == 0))
    CHECK(DUMP_ON_CARD() && !dump_waits, "%u bytes", n);
    CHECK(strstr(evt, ",CRASH_DUMP,20004,CRASH000.DMP,") != NULL, "%s", evt);
    unsigned kept = 0u;
    for(uint32_t at = 1u; at <= 120u; at++)
    {
        new_card(); sd_sim.refuse_from = at; sd_sim.refuse_count = 4u; run(length + 8000u);
        CHECK(all_logging(), "write %u", (unsigned)at);
        CHECK(sdcard_service_card_init() == FR_OK && sdcard_service_mount() == FR_OK, "%s", "mount");
        if(dump_waits) kept++;
        else
        {
            bool found = false;
            char name[24];
            for(unsigned i = 0u; !found && (i < 3u); i++)
            {
                (void)snprintf(name, sizeof(name), "CRASH%03u.DMP", i);
                found = (f_open(&f, name, FA_READ) == FR_OK) && (f_read(&f, got, sizeof(got), &n) == FR_OK) &&
                        (f_close(&f) == FR_OK) && (n == sizeof(dump_data)) &&
                        (memcmp(got, dump_data, sizeof(dump_data)) == 0);
            }
            CHECK(found, "write %u: gone from RAM and not on the card", (unsigned)at);
        }
    }
    new_card(); sd_sim.absent = true; run(length);
    CHECK(dump_waits, "%s", "no card");
    printf("PASS crash dump: on the card, or still in RAM (%u of 120 failed writes, no card)\n", kept);
#endif

    if(failures != 0u) { printf("%u failures\n", failures); return 1; }
    puts("PASS data logger on a simulated card");
    return 0;
}
