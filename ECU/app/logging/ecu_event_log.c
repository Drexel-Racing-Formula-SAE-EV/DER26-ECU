/* ecu_event_log.c - see ecu_event_log.h. Author: Mahad Faisal* (2026) */
#include "app/logging/ecu_event_log.h"

#include <stdio.h>
#include <string.h>

#include "app/can/ecu_broadcast.h"
#include "app/logging/ecu_data_logger.h"
#include "config/ecu_config.h"
#include "shared/diag/chip_supply.h"
#include "shared/diag/timeline.h"
#include "app/logging/logger_guard.h"
#include "logic/faults/ecu_safety.h"
#include "FreeRTOS.h"
#include "task.h"

#define ROWS 128u               /* power of two */
#define END_AFTER_MS 100u       /* a flickering signal is one event */
#define NEVER UINT32_MAX
/* As they were before ECU_TEST_RELAXED. */
#define HOLD_BEFORE_MS (ECU_WHEELS_UP_60S ? 5000u : 2000u)
#define CHECKS_BEFORE (!ECU_WHEELS_UP_60S)
#define AMS_REASON_ID 0x6C3u
#define AMS_NOISE_ID 0x6C4u
#define AMS_CRASH_ID 0x6C5u
#define AMS_SUPPLY_ID 0x6C6u
#define AMS_SUPPLY_TIMEOUT_MS 5000u
#define AMS_REASON_TIMEOUT_MS 3000u
#define AMS_BLOCKERS 21u

typedef enum
{
    EV_IMD, EV_BMS, EV_BSPD, EV_FIRMWARE_OK_LOW, EV_INVERTER_FAULT_LINE,
    EV_CM200_LATCHED, EV_CM200_START_TIMEOUT, EV_CM200_LOST, EV_CM200_RESTART,
    EV_CM200_COUNTER, EV_CM200_TIMER, EV_CM200_TORQUE_ECHO,
    EV_CAN, EV_CAN_START, EV_AMS_HEALTH, EV_AMS_NO_TORQUE, EV_AMS_LIMIT_HELD,
    EV_AMS_BACKUP_LIMIT, EV_APPS, EV_BSE, EV_BRAKE_THROTTLE, EV_LIFT_PEDAL, EV_APPS_WARNING,
    EV_BSE_WARNING, EV_CURRENT_TRIP, EV_TORQUE_LOOP_LATE, EV_COOLANT, EV_TASK_STUCK,
    EV_HV_WHILE_BMS_LOW, EV_SD_CARD, EV_ACCELEROMETER, EV_ACC_BUS_FREED, EV_READY_TO_DRIVE,
    EV_ECU_SUPPLY_DIP, EV_AMS_SUPPLY_DIP, EV_LOGGER_CRASH, EV_SIDE_TASK_STOPPED,
    EV_PIN_INVERTER, EV_PIN_IMD, EV_PIN_BMS, EV_PIN_BSPD, /* as ecu_pin_t */
    EV_AMS_BLOCKER, /* and one for each bit */
    EV_COUNT = EV_AMS_BLOCKER + AMS_BLOCKERS
} event_id_t;

/* After how long each one shut the car down (shutdown circuit, or no torque until
 * the driver or a reset re-arms it) before anything was relaxed. */
static const struct { const char *name; uint32_t shut_down_ms; } event[EV_AMS_BLOCKER] = {
    [EV_IMD] = {"IMD", 0u},
    [EV_BMS] = {"BMS_OK_LOW", 0u},
    [EV_BSPD] = {"BSPD", 0u},
    [EV_FIRMWARE_OK_LOW] = {"FIRMWARE_OK_LOW", 0u},
    [EV_INVERTER_FAULT_LINE] = {"INVERTER_FAULT_LINE", 0u},
    [EV_CM200_LATCHED] = {"CM200_FAULT", 0u},
    [EV_CM200_START_TIMEOUT] = {"CM200_START_TIMEOUT", 0u},
    [EV_CM200_LOST] = {"CM200_LOST", HOLD_BEFORE_MS},
    [EV_CM200_RESTART] = {"CM200_RESTART", CHECKS_BEFORE ? 0u : NEVER},
    [EV_CM200_COUNTER] = {"CM200_COUNTER", CHECKS_BEFORE ? 0u : NEVER},
    [EV_CM200_TIMER] = {"CM200_TIMER", CHECKS_BEFORE ? 0u : NEVER},
    [EV_CM200_TORQUE_ECHO] = {"CM200_TORQUE_ECHO", CHECKS_BEFORE ? 0u : NEVER},
    [EV_CAN] = {"CAN_FAULT", HOLD_BEFORE_MS},
    [EV_CAN_START] = {"CAN_NOT_STARTED", 0u},
    [EV_AMS_HEALTH] = {"AMS_HEALTH", HOLD_BEFORE_MS},
    [EV_AMS_NO_TORQUE] = {"AMS_LIMIT_ZERO", NEVER},
    [EV_AMS_LIMIT_HELD] = {"AMS_LIMIT_HELD", NEVER},
    [EV_AMS_BACKUP_LIMIT] = {"AMS_BACKUP_LIMIT", NEVER},
    [EV_APPS] = {"APPS_FAULT", HOLD_BEFORE_MS},
    [EV_BSE] = {"BSE_FAULT", HOLD_BEFORE_MS},
    [EV_BRAKE_THROTTLE] = {"BRAKE_THROTTLE", NEVER},
    [EV_LIFT_PEDAL] = {"NO_TORQUE_LIFT_PEDAL", NEVER},
    [EV_APPS_WARNING] = {"APPS_WARNING", NEVER},
    [EV_BSE_WARNING] = {"BSE_WARNING", NEVER},
    [EV_CURRENT_TRIP] = {"PACK_CURRENT_TRIP", 0u},
    [EV_TORQUE_LOOP_LATE] = {"TORQUE_LOOP_LATE", 0u},
    [EV_COOLANT] = {"COOLANT", 0u},
    [EV_TASK_STUCK] = {"TASK_STUCK", 0u},
    [EV_HV_WHILE_BMS_LOW] = {"HV_WHILE_BMS_LOW", NEVER},
    [EV_SD_CARD] = {"SD_CARD_NOT_LOGGING", NEVER},
    [EV_ACCELEROMETER] = {"ACCELEROMETER", NEVER},
    [EV_ACC_BUS_FREED] = {"ACCELEROMETER_BUS_FREED", NEVER},
    [EV_READY_TO_DRIVE] = {"READY_TO_DRIVE", NEVER},
    [EV_ECU_SUPPLY_DIP] = {"ECU_SUPPLY_DIP", NEVER},
    [EV_AMS_SUPPLY_DIP] = {"AMS_SUPPLY_DIP", NEVER},
    [EV_LOGGER_CRASH] = {"LOGGER_CRASH", NEVER},
    [EV_SIDE_TASK_STOPPED] = {"SIDE_TASK_STOPPED", NEVER},
    [EV_PIN_INVERTER] = {"INVERTER_FAULT_PIN", NEVER},
    [EV_PIN_IMD] = {"IMD_PIN", NEVER},
    [EV_PIN_BMS] = {"BMS_OK_PIN", NEVER},
    [EV_PIN_BSPD] = {"BSPD_PIN", NEVER},
};

/* AMS_BMS_BLOCK_* of the AMS, from bit 0. */
static const char *const blocker[AMS_BLOCKERS] = {
    "AMS_MODE", "AMS_TRANSITION", "AMS_CAN_RECOVERY", "AMS_CURRENT_POLICY", "AMS_VOLTAGE",
    "AMS_VOLTAGE_OLD", "AMS_CURRENT", "AMS_CURRENT_OLD", "AMS_TEMPERATURE", "AMS_CELL_CHIPS",
    "AMS_BALANCE", "AMS_HEARTBEAT", "AMS_FUSE", "AMS_CHARGER", "AMS_AIR_FEEDBACK", "AMS_IMD",
    "AMS_HARD_FAULT", "AMS_WATCHDOG", "AMS_TEMP_STOP", "AMS_VOLTAGE_STOP", "AMS_CHARGE_DIAG",
};

typedef struct
{
    bool on;
    bool repeat;
    uint32_t start_ms;
    uint32_t last_ms;           /* last sample it was active in */
    int32_t value;
} event_state_t;

static event_state_t state[EV_COUNT];
static ecu_event_row_t row[ROWS];
static volatile uint32_t head, lost, most_rows;
/* Written by the logger. */
static volatile uint32_t tail LOGGER_OWN, repeat_asked LOGGER_OWN;
static uint32_t tail_kept;         /* for a logger that starts again with empty memory */
static uint32_t repeat_done;
static uint32_t restarts_seen, echoes_seen, bus_freed_seen, ecu_dips_seen;
static int32_t ams_dips_seen;
static uint32_t logger_faults_seen;
static uint8_t side_tasks_seen;
static bool firmware_ok_seen;

/* Written by the CAN receive interrupt. */
static uint8_t reason[8];
static uint32_t reason_ms, blockers_seen;
static bool reason_known;
static ecu_ams_noise_t noise;
static volatile uint8_t ams_setup;      /* byte 7 of 0x6C4 */
static ecu_ams_supply_t supply[ECU_AMS_CELL_CHIPS + 1u];
static uint32_t supply_ms[ECU_AMS_CELL_CHIPS + 1u];
static uint8_t ams_reset;
static crash_record_t ams_crash, ams_crash_parts;
static uint8_t ams_crash_have;
static crash_calls_t ams_calls, ams_calls_parts;
static uint32_t ams_crash_count;

/* The last rows again, in RAM that survives a reset: the SD card gets the rows of the
 * last second only after they happened. */
#define KEPT_MAGIC 0x45565431u
static struct
{
    uint32_t magic;
    uint32_t next;
    ecu_event_row_t row[ECU_EVENTS_KEPT];
    uint32_t check[ECU_EVENTS_KEPT];
} kept __attribute__((section(".noinit"), aligned(32)));
static ecu_event_row_t before[ECU_EVENTS_KEPT];
static uint8_t before_count;

static uint32_t row_check(const ecu_event_row_t *r)
{
    const uint8_t *const p = (const uint8_t *)r;
    uint32_t sum = KEPT_MAGIC;
    for(size_t i = 0u; i < sizeof(*r); i++) sum = (sum ^ p[i]) * 16777619u;
    return sum;
}

static void keep_row(const ecu_event_row_t *r)
{
    const uint32_t i = kept.next % ECU_EVENTS_KEPT;
    kept.row[i] = *r;
    kept.check[i] = row_check(&kept.row[i]);
    kept.next++;
    kept.magic = KEPT_MAGIC;
#if !ECU_HOST_TEST
    /* The D-cache is on: a reset would lose what only the cache holds. */
    SCB_CleanDCache_by_Addr((uint32_t *)&kept, (int32_t)sizeof(kept));
#endif
}

static void take_kept_rows(void)
{
    before_count = 0u;
    for(uint32_t i = 0u; (kept.magic == KEPT_MAGIC) && (i < ECU_EVENTS_KEPT); i++)
    {
        const uint32_t k = (kept.next + i) % ECU_EVENTS_KEPT;   /* oldest first */
        if(kept.check[k] == row_check(&kept.row[k])) before[before_count++] = kept.row[k];
    }
    memset(&kept, 0, sizeof(kept));
}

uint8_t ecu_event_log_before(uint8_t i, ecu_event_row_t *out)
{
    if(i < before_count) *out = before[i];
    return before_count;
}

void ecu_event_log_init(void)
{
    take_kept_rows();
    memset(state, 0, sizeof(state));
    head = tail = lost = most_rows = 0u;
    repeat_asked = repeat_done = ams_crash_count = 0u;
    restarts_seen = echoes_seen = bus_freed_seen = ecu_dips_seen = 0u;
    ams_dips_seen = 0;
    logger_faults_seen = 0u;
    side_tasks_seen = 0u;
    memset(supply, 0, sizeof(supply));
    ams_reset = 0u;
    firmware_ok_seen = false;
    reason_known = false;
    ams_setup = 0u;
    blockers_seen = 0u;
    memset(&noise, 0, sizeof(noise));
    memset(&ams_crash, 0, sizeof(ams_crash));
    memset(&ams_calls_parts, 0, sizeof(ams_calls_parts));
    ams_crash_have = 0u;
}

static uint32_t shut_down_after(uint8_t id)
{
    return (id < (uint8_t)EV_AMS_BLOCKER) ? event[id].shut_down_ms : 0u;
}

static bool cuts_torque(uint8_t id)
{
    return (shut_down_after(id) != NEVER) || (id == EV_AMS_NO_TORQUE) ||
           (id == EV_BRAKE_THROTTLE) || (id == EV_LIFT_PEDAL);
}

static void add_row(uint8_t id, ecu_event_edge_t edge, uint32_t ms, uint32_t duration, int32_t value)
{
    if((head - tail) >= ROWS)
    {
        lost++;
        return;
    }
    if((head + 1u - tail) > most_rows) most_rows = head + 1u - tail;
    const uint32_t limit = shut_down_after(id);
    row[head % ROWS] = (ecu_event_row_t){
        .ms = ms, .duration_ms = duration, .value = value, .id = id, .edge = (uint8_t)edge,
        .shut_down = (limit != NEVER) && (duration >= limit),
    };
    keep_row(&row[head % ROWS]);
    head++;
    if(ECU_PI_BROADCAST) ecu_broadcast_event(id, (uint8_t)edge, duration, value);
}

static void update(uint8_t id, bool active, int32_t value, uint32_t now)
{
    event_state_t *const s = &state[id];
    if(active)
    {
        s->last_ms = now;
        if(!s->on)
        {
            s->on = true;
            s->start_ms = now;
            s->value = value;
            add_row(id, ECU_EVENT_START, now, 0u, value);
            timeline_add(TIMELINE_MARK, id, 1u);
            if(cuts_torque(id) && state[EV_READY_TO_DRIVE].on) (void)timeline_freeze(TIMELINE_EVENT, id);
        }
        s->value = value;
    }
    else if(s->on && ((uint32_t)(now - s->last_ms) >= END_AFTER_MS))
    {
        s->on = false;
        add_row(id, ECU_EVENT_END, now, s->last_ms - s->start_ms, s->value);
        timeline_add(TIMELINE_MARK, id, 0u);
    }
    if(s->repeat)
    {
        s->repeat = false;
        if(s->on) add_row(id, ECU_EVENT_ACTIVE, now, now - s->start_ms, s->value);
    }
}

void ecu_event_log_sample(const app_data_t *app, uint32_t stuck_tasks, uint32_t now)
{
    uint8_t why[8];
    uint32_t blockers;
    if(((head - tail) <= ROWS) && ((int32_t)(tail - tail_kept) > 0)) tail_kept = tail;
    if(repeat_asked != repeat_done)
    {
        repeat_done = repeat_asked;
        for(size_t i = 0u; i < (size_t)EV_COUNT; i++) state[i].repeat = true;
    }
    taskENTER_CRITICAL();
    const cm200_t *const inv = &app->board.cm200;
    const uint32_t restarts = inv->restart_count;
    const uint32_t echoes = inv->torque_echo_mismatch_total;
    const int32_t asked = app->cm200_command_torque_0p1nm;
    const int32_t given = inv->torque_feedback_0p1nm;
    memcpy(why, reason, sizeof(why));
    const bool known = reason_known && ((uint32_t)(now - reason_ms) <= AMS_REASON_TIMEOUT_MS);
    blockers = blockers_seen;
    blockers_seen = known ? (((uint32_t)why[1] << 16u) | ((uint32_t)why[2] << 8u) | why[3]) : 0u;
    blockers |= blockers_seen;
    taskEXIT_CRITICAL();

    firmware_ok_seen = firmware_ok_seen || app->fw_state;
    update(EV_IMD, app->imd_fail, 0, now);
    update(EV_BMS, app->bms_fail, 0, now);
    update(EV_BSPD, app->bspd_fail, 0, now);
    update(EV_FIRMWARE_OK_LOW, firmware_ok_seen && !app->fw_state, 0, now);
    update(EV_INVERTER_FAULT_LINE, app->cascadia_error, (int32_t)inv->run_faults, now);
    update(EV_CM200_LATCHED, app->cm200_runtime_fault_latched, (int32_t)inv->run_faults, now);
    update(EV_CM200_START_TIMEOUT, app->cm200_startup_timeout, 0, now);
    update(EV_CM200_LOST, app->cascadia_on && app->cm200_feedback_seen && !app->cm200_ready,
           inv->motor_speed_rpm, now);
    update(EV_CM200_RESTART, restarts != restarts_seen, (int32_t)restarts, now);
    update(EV_CM200_COUNTER, inv->counter_warning, inv->counter_mismatch_count, now);
    update(EV_CM200_TIMER, inv->timer_warning, 0, now);
    update(EV_CM200_TORQUE_ECHO, echoes != echoes_seen, given - asked, now);
    update(EV_CAN, app->canbus_fault, (int32_t)app->can_error_code, now);
    update(EV_CAN_START, app->can_start_pending, 0, now);
    update(EV_AMS_HEALTH, app->ams_health_fault, app->board.ams.compact_fault_flags, now);
    update(EV_AMS_NO_TORQUE, app->ams_fault && !app->ams_health_fault, 0, now);
    update(EV_AMS_LIMIT_HELD, known && ((why[0] & 2u) != 0u), why[4], now);
    update(EV_AMS_BACKUP_LIMIT, known && ((why[0] & 4u) != 0u), why[4], now);
    update(EV_APPS, app->apps_fault, app->throttle, now);
    update(EV_BSE, app->bse_fault, app->brake, now);
    update(EV_BRAKE_THROTTLE, app->bppc_fault, app->throttle, now);
    update(EV_LIFT_PEDAL, app->lift_pedal, app->throttle, now);
    update(EV_APPS_WARNING, app->apps_warning, app->throttle, now);
    update(EV_BSE_WARNING, app->bse_warning, app->brake, now);
    update(EV_CURRENT_TRIP, app->current_model_residual_fault,
           app->board.ams.pack_current_0p1a, now);
    update(EV_TORQUE_LOOP_LATE, app->torque_clamp_overrun_fault, 0, now);
    update(EV_COOLANT, app->coolant_fault, app->coolant_fault_flags, now);
    update(EV_TASK_STUCK, stuck_tasks != 0u, (int32_t)stuck_tasks, now);
    update(EV_HV_WHILE_BMS_LOW, app->hv_bms_warning, inv->dc_bus_voltage_0p1v, now);
    update(EV_SD_CARD, !ecu_data_logger_card_ok(now), 0, now);
    update(EV_ACCELEROMETER, app->acc_fault, 0, now);
    update(EV_ACC_BUS_FREED, app->acc_bus_freed != bus_freed_seen, (int32_t)app->acc_bus_freed, now);
    bus_freed_seen = app->acc_bus_freed;
    update(EV_READY_TO_DRIVE, app->rtd_mode == RTD_ENABLED, 0, now);
    const chip_supply_t own = chip_supply_get();
    update(EV_ECU_SUPPLY_DIP, own.dips != ecu_dips_seen, (int32_t)own.dips, now);
    ecu_dips_seen = own.dips;
    const ecu_ams_supply_t ams = ecu_event_log_supply(ECU_AMS_CELL_CHIPS, now);
    const int32_t dips = ams.valid ? ams.last : 0;
    update(EV_AMS_SUPPLY_DIP, dips > ams_dips_seen, dips, now);
    ams_dips_seen = dips;
    logger_guard_fault_t logger = {0};
    (void)logger_guard_fault(&logger);
    update(EV_LOGGER_CRASH, logger.faults != logger_faults_seen, (int32_t)logger.pc, now);
    logger_faults_seen = logger.faults;
    /* 1 command line, 2 accelerometer, 4 dashboard, 8 logger (which cannot write it). */
    update(EV_SIDE_TASK_STOPPED, app->side_tasks_stopped != side_tasks_seen, app->side_tasks_stopped, now);
    side_tasks_seen = app->side_tasks_stopped;
    for(uint8_t bit = 0u; bit < AMS_BLOCKERS; bit++)
    {
        /* Place and number of the cell, thermistor or chip, then the AMS's reason. */
        update((uint8_t)EV_AMS_BLOCKER + bit, ((blockers >> bit) & 1u) != 0u,
               (int32_t)(((uint32_t)why[5] << 16u) | ((uint32_t)why[6] << 8u) | why[7]), now);
    }
    restarts_seen = restarts;
    echoes_seen = echoes;
}

void ecu_event_log_pin(ecu_pin_t pin, const ecu_pin_burst_t *b)
{
    const uint32_t at = head;
    add_row((uint8_t)EV_PIN_INVERTER + (uint8_t)pin, ECU_EVENT_START, b->first_ms,
            b->last_ms - b->first_ms, (int32_t)b->edges);
    if(head == at) return;
    row[at % ROWS].first_us = b->first_us;
    row[at % ROWS].shortest_us = b->shortest_us;
    row[at % ROWS].capped = b->capped;
}

bool ecu_event_log_next(ecu_event_row_t *out)
{
    if(tail == head) return false;
    *out = row[tail % ROWS];
    return true;
}

void ecu_event_log_done(void) { tail++; }
void ecu_event_log_taken_up(void)
{
    tail = ((head - tail_kept) <= ROWS) ? tail_kept : head;
    repeat_asked = repeat_done;
}
uint32_t ecu_event_log_lost(void) { return lost; }

void ecu_event_log_range(uint32_t *first, uint32_t *next)
{
    const uint32_t end = head;
    /* The oldest one may be overwritten right now. */
    *first = (end < ROWS) ? 0u : (end - ROWS + 1u);
    *next = end;
}

bool ecu_event_log_read(uint32_t number, ecu_event_row_t *out)
{
    uint32_t first, next;
    *out = row[number % ROWS];
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    ecu_event_log_range(&first, &next);     /* after the copy: it was still there */
    return (number >= first) && (number < next);
}

uint8_t ecu_event_count(void) { return (uint8_t)EV_COUNT; }
rtos_queue_t ecu_event_log_queue(void) { return (rtos_queue_t){most_rows, ROWS, lost}; }

/* The logger only counts, the error task does it: the rows are written by that task. */
void ecu_event_log_repeat_active(void)
{
    repeat_asked++;
}

const char *ecu_event_name(uint8_t id)
{
    return (id < (uint8_t)EV_AMS_BLOCKER) ? event[id].name :
           (id < (uint8_t)EV_COUNT) ? blocker[id - (uint8_t)EV_AMS_BLOCKER] : "?";
}

void ecu_event_detail(const ecu_event_row_t *r, char *out, size_t size)
{
    static const char *const edge[] = {"start", "end", "active"};
    static const char *const place[] = {"", "cell", "thermistor", "chip"};
    const uint32_t v = (uint32_t)r->value;
    const uint32_t kind = (v >> 20u) & 0xFu;
    if((r->id >= (uint8_t)EV_PIN_INVERTER) && (r->id <= (uint8_t)EV_PIN_BSPD))
    {
        char pulse[24] = "none ended";
        if(r->shortest_us != UINT32_MAX)
        {
            (void)snprintf(pulse, sizeof(pulse), "%lu us", (unsigned long)r->shortest_us);
        }
        (void)snprintf(out, size, "edges%s;first +%u us;shortest fault %s",
                       r->capped ? " or more" : "", (unsigned)r->first_us, pulse);
        return;
    }
    if((r->id < (uint8_t)EV_AMS_BLOCKER) || (kind == 0u) || (kind > 3u))
    {
        (void)snprintf(out, size, "%s", edge[r->edge % 3u]);
        return;
    }
    (void)snprintf(out, size, "%s;%s segment %lu number %lu;reason %lu", edge[r->edge % 3u],
                   place[kind], (unsigned long)((v >> 16u) & 0xFu) + 1u,
                   (unsigned long)((v >> 8u) & 0xFFu) + 1u, (unsigned long)(v & 0xFFu));
}

void ecu_event_log_can_isr(uint32_t id, const uint8_t d[8], uint32_t now)
{
    if(id == AMS_REASON_ID)
    {
        memcpy(reason, d, sizeof(reason));
        blockers_seen |= ((uint32_t)d[1] << 16u) | ((uint32_t)d[2] << 8u) | d[3];
        reason_ms = now;
        reason_known = true;
    }
    else if(id == AMS_NOISE_ID)
    {
        noise.frames++;
        noise.bus_off += d[0] & 0x0Fu;
        for(size_t i = 0u; i < 4u; i++) noise.bad_reply[i] += d[1u + i];
        noise.spi_error += d[5];
        noise.bad_current += d[6];
        ams_setup = d[7];
    }
    else if((id == AMS_SUPPLY_ID) && ((d[0] & 0x0Fu) <= ECU_AMS_CELL_CHIPS))
    {
        const uint8_t page = d[0] & 0x0Fu;
        supply[page] = (ecu_ams_supply_t){
            .valid = (d[1] & 1u) != 0u,
            .supply_mv = (int16_t)(((uint16_t)d[2] << 8u) | d[3]),
            .temp_deci_c = (int16_t)(((uint16_t)d[4] << 8u) | d[5]),
            .last = (int16_t)(((uint16_t)d[6] << 8u) | d[7]) };
        supply_ms[page] = now;
        if(page == ECU_AMS_CELL_CHIPS) ams_reset = (d[1] >> 4u) & 7u;
    }
    else if((id == AMS_CRASH_ID) && ((d[0] & 0x0Fu) >= CRASH_FRAME_PARTS))
    {
        crash_calls_decode(&ams_calls_parts, d);
    }
    else if((id == AMS_CRASH_ID) && crash_frame_decode(&ams_crash_parts, &ams_crash_have, d))
    {
        ams_crash_have = 0u;
        if(memcmp(&ams_crash, &ams_crash_parts, sizeof(ams_crash)) != 0)
        {
            ams_crash = ams_crash_parts;
            ams_calls = ams_calls_parts;
            if((uint8_t)ams_calls.sequence == (uint8_t)ams_crash.sequence)
            {
                ams_calls.sequence = ams_crash.sequence; /* its frames have the low byte */
            }
            ams_crash_count++;
        }
    }
}

uint8_t ecu_event_log_ams_register(void) { return ams_setup & 0x1Fu; }
uint8_t ecu_event_log_ams_brownout(void) { return ams_setup >> 5u; }
int32_t ecu_event_log_ams_relaxed(void) { return reason_known ? ((reason[0] >> 3u) & 1) : -1; }

/* The table in the AMS's app/diagnostics/ams_reg_table.c, in order. */
const char *ecu_ams_register_name(uint8_t number)
{
    static const char *const name[] = {
        "none", "CAN_BTR", "CAN_MCR", "CAN_FILTER_MODE", "CAN_FILTER_SCALE", "CAN_FILTER_FIFO",
        "CAN_FILTER_ON", "CAN_FILTERS", "ADC1_CR1", "ADC1_SAMPLE_TIME", "ADC2_CR1",
        "ADC2_SAMPLE_TIME", "ADC_CLOCK", "SPI6_CR1", "SPI6_CR2", "TIM1_MODE", "TIM1_PERIOD",
        "TIM2_MODE", "TIM2_PERIOD", "TIM3_MODE", "TIM3_PERIOD", "TIM4_MODE", "TIM4_PERIOD",
        "TIM5_MODE", "TIM5_PERIOD", "GPIOA_MODE", "GPIOB_MODE", "GPIOC_MODE", "GPIOD_MODE",
        "GPIOE_MODE", "GPIOF_MODE", "GPIOG_MODE",
    };
    return (number < (sizeof(name) / sizeof(name[0]))) ? name[number] : "?";
}

ecu_ams_noise_t ecu_event_log_noise(void)
{
    taskENTER_CRITICAL();
    const ecu_ams_noise_t copy = noise;
    taskEXIT_CRITICAL();
    return copy;
}

ecu_ams_supply_t ecu_event_log_supply(uint8_t page, uint32_t now)
{
    ecu_ams_supply_t copy = {0};
    if(page > ECU_AMS_CELL_CHIPS) return copy;
    taskENTER_CRITICAL();
    if((uint32_t)(now - supply_ms[page]) <= AMS_SUPPLY_TIMEOUT_MS) copy = supply[page];
    taskEXIT_CRITICAL();
    return copy;
}

uint8_t ecu_event_log_ams_reset(void) { return ams_reset; }

int32_t ecu_event_log_blockers(uint32_t now)
{
    taskENTER_CRITICAL();
    const bool known = reason_known && ((uint32_t)(now - reason_ms) <= AMS_REASON_TIMEOUT_MS);
    const int32_t bits = ((int32_t)reason[1] << 16) | ((int32_t)reason[2] << 8) | reason[3];
    taskEXIT_CRITICAL();
    return known ? bits : -1;
}

int32_t ecu_event_log_limit_reason(uint32_t now)
{
    taskENTER_CRITICAL();
    const bool known = reason_known && ((uint32_t)(now - reason_ms) <= AMS_REASON_TIMEOUT_MS);
    const int32_t why = reason[4];
    taskEXIT_CRITICAL();
    return known ? why : -1;
}

uint32_t ecu_event_log_ams_crash(crash_record_t *out, crash_calls_t *calls)
{
    taskENTER_CRITICAL();
    const uint32_t count = ams_crash_count;
    *out = ams_crash;
    *calls = ams_calls;
    taskEXIT_CRITICAL();
    return count;
}
