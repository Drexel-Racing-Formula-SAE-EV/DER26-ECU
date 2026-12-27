/* Runs the real ECU error, ready-to-drive, pedal, brake and CAN tasks together
 * on a simulated millisecond clock, against a simulated AMS, CM200, pedals,
 * pins, CAN bus and shutdown loop. One process per scenario. Author: Mahad Faisal* (2026) */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ucontext.h>
#define main unused_consumer_main
#include "../power/ams_power_consumer_test.c"
#undef main
#include "app/app.h"
#include "config/ecu_config.h"
#include "app/tasks/bse_task.h"
#include "app/tasks/rtd_task.h"
#include "app/tasks/error_task.h"
#include "app/tasks/bppc_task.h"
#include "app/tasks/apps_task.h"
#include "app/tasks/canbus_task.h"
#include "logic/faults/ecu_safety.h"
#include "logic/torque/ecu_pack_current_calibration.h"

app_data_t app;
GPIO_TypeDef rig_port[8];
TIM_TypeDef host_tim3, host_tim4, host_tim5;
static uint32_t T;

/* ------------------------------------------------ tiny cooperative RTOS */
typedef struct { ucontext_t c; void (*fn)(void *); uint32_t wake; QueueHandle_t q; unsigned prio; char stack[256 * 1024]; } task_t;
static task_t tk[8]; static int ntk, cur = -1; static ucontext_t sched;
static void tramp(int i) { tk[i].fn(&app); }
TaskHandle_t xTaskCreateStatic(void (*fn)(void *), const char *n, uint32_t d, void *a, UBaseType_t p, StackType_t *s, StaticTask_t *t)
{ (void)n; (void)d; (void)a; (void)s; (void)t; task_t *k = &tk[ntk]; k->fn = fn; k->prio = p; getcontext(&k->c);
  k->c.uc_stack.ss_sp = k->stack; k->c.uc_stack.ss_size = sizeof k->stack; k->c.uc_link = &sched; makecontext(&k->c, (void (*)(void))tramp, 1, ntk); return &tk[ntk++]; }
static bool chance(double p);
/* RIG_TORQUE_LOG=1, for torque_log_test.py: what the log says lowered the torque since the
 * fault, and whether a torque below what the pedal asks for ever has no name. */
#if __has_include("logic/torque/torque_chain.h")
#include "logic/pedals/ecu_pedal_curve.h"
static void check_torque_log(uint32_t since_fault, bool last)
{ static uint16_t start[TORQUE_BY_COUNT]; static unsigned nameless, wrong, rows; const torque_log_t *l = &app.torque_log;
  if(!getenv("RIG_TORQUE_LOG")) return; if(since_fault == 0u) memcpy(start, l->lowered, sizeof start);
  const int asks = ecu_pedal_torque_request((uint8_t)app.throttle, PEDAL_FULL_TORQUE_0P1NM, false); rows++;
  if(l->sent_0p1nm != app.cm200_command_torque_0p1nm && app.cm200_command_torque_0p1nm != 0) wrong++;
  if(T > 5000u && l->battery_0p1nm < asks && T % 10u == 9u && l->by == TORQUE_BY_PEDAL && !l->changed_before_send) nameless++;
  if(last) { printf("lowered"); for(int i = 0; i < TORQUE_BY_COUNT; i++) printf(" %d", (uint16_t)(l->lowered[i] - start[i])); printf(" by %d nameless %u wrong %u\n", l->changed_before_send ? TORQUE_BY_CHANGED_BEFORE_SEND : l->by, nameless, wrong); } }
#else
static void check_torque_log(uint32_t since_fault, bool last) { (void)since_fault; (void)last; }
#endif
static double rig_jitter(void);
static uint32_t rig_late(void);
static void block(uint32_t t, QueueHandle_t q) { if(chance(rig_jitter())) t += 1u + (uint32_t)rand() % rig_late(); tk[cur].wake = t; tk[cur].q = q; swapcontext(&tk[cur].c, &sched); }
uint32_t osKernelGetTickCount(void) { return T; }
#define HAL_AHEAD 700u   /* on the board the HAL tick starts before the kernel */
static uint32_t hal_skew;   /* milliseconds that passed inside a task */
uint32_t HAL_GetTick(void) { return T + HAL_AHEAD + hal_skew; }
osStatus_t osDelayUntil(uint32_t t) { if((int32_t)(t - T) > 0) block(t, NULL); return osOK; }
/* As FreeRTOS 11.3.1. */
TickType_t xTaskPeriodicDelay(TickType_t *last, TickType_t period)
{
    const TickType_t gone = T - *last, periods = gone / period;
    *last += periods * period;
    block(T + period - (gone - (periods * period)), NULL);
    return periods;
}
TickType_t xTaskGetTickCount(void) { return T; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (cur < 0) ? NULL : (TaskHandle_t)&tk[cur]; }
uint32_t task_wait_job_cycles(void) { return 0u; }
/* No task here waits for a wake. */
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t longest) { (void)clear; (void)longest; abort(); }
void vTaskNotifyGiveFromISR(TaskHandle_t t, BaseType_t *woken) { (void)t; (void)woken; abort(); }
osStatus_t osDelay(uint32_t ms) { block(T + (ms ? ms : 1u), NULL); return osOK; }
void taskYIELD(void) { block(T + 1u, NULL); }
osStatus_t osMutexAcquire(osMutexId_t m, uint32_t t) { (void)m; (void)t; return osOK; }
osStatus_t osMutexRelease(osMutexId_t m) { (void)m; return osOK; }
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t t) { (void)t; return 100u; }
void vTaskDelete(TaskHandle_t t) { (void)t; abort(); }
bool xPortIsInsideInterrupt(void) { return false; }
QueueHandle_t xQueueCreateStatic(UBaseType_t l, UBaseType_t s, uint8_t *b, StaticQueue_t *q) { q->storage = b; q->item_size = s; q->length = l; q->messages = 0; return q; }
BaseType_t xQueueOverwrite(QueueHandle_t q, const void *i) { memcpy(q->storage, i, q->item_size); q->messages = 1; return pdPASS; }
UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q) { return q->messages; }
BaseType_t xQueueReceive(QueueHandle_t q, void *i, uint32_t ms)
{ if(!q->messages) block(T + ms, q); if(!q->messages) return pdFAIL; memcpy(i, q->storage, q->item_size); q->messages = 0; return pdPASS; }
static void run_tasks(void)
{ for(;;) { int best = -1; for(int i = 0; i < ntk; i++) { const bool ready = (int32_t)(T - tk[i].wake) >= 0 || (tk[i].q && tk[i].q->messages);
      if(ready && (best < 0 || tk[i].prio > tk[best].prio)) best = i; } if(best < 0) return; cur = best; tk[best].q = NULL; tk[best].wake = T; swapcontext(&sched, &tk[best].c); } }

/* ------------------------------------------------------------ the faults */
static struct { double ecu_tx_loss, ams_loss, cm_loss; bool ecu_tx_dead, ams_dead, cm_dead, bus_dead;
  bool bms_fail, bms_real, imd_fail, bspd_fail, mtr_fault, tsal_off, mtr_nok; int apps1, apps2, bse1; bool ams_vinvalid, ams_iinvalid, ams_warn, cm_reset, cm_odd, cm_fault, cm_trip; double amps_add; bool ams_stuck, cm_dup, tx_mute, ams_zero; uint32_t ams_rep; } F;
static bool rep_done; static unsigned late_frames; static void rx(uint32_t id, const uint8_t d[8]);
static uint32_t can_free_at;   /* the bus is stuck until then */
static double throttle_pct, brake_pct; static bool rtd_button;
/* How this run differs from a normal drive (set before boot). */
static struct { double rest; uint32_t zero_until, ams_delay; bool drift, blip_arming, lossy_arming, free_wheels, pedal_down, rearm; double jitter; double noise; uint32_t late_max; bool explore; bool pin_arming; uint32_t pin_ms; bool late_frame; } G;

/* --------------------------------------------------------- pins and ADCs */
static bool fw_ok, mtr_en, cas_on, air_closed;
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin)
{
  if(G.late_frame && pin == BSPD_OK_Pin && p == BSPD_OK_GPIO_Port && T > 2000u && T < 8900u && T % 100u < 20u)
  { const uint8_t zero[8] = {0}; hal_skew++; rx(CM200_VOLTAGE_CAN_ID, zero); late_frames++; }

#define IS(x) (p == x##_GPIO_Port && pin == x##_Pin)
  if(IS(MTR_Fault)) return F.mtr_fault == (bool)ECU_MTR_FAULT_ACTIVE_HIGH;
  if(IS(IMD_Fail)) return F.imd_fail == (bool)ECU_IMD_FAIL_ACTIVE_HIGH;
  if(IS(BMS_Fail)) return F.bms_fail == (bool)ECU_BMS_FAIL_ACTIVE_HIGH;
  if(IS(BSPD_OK)) return (!F.bspd_fail) == (bool)ECU_BSPD_OK_ACTIVE_HIGH;
  if(IS(TSAL_HV_SIG)) return GPIO_PIN_RESET;   /* pin not used, wire gone */
  if(IS(RTD_Go)) return rtd_button != (bool)ECU_RTD_BUTTON_ACTIVE_LOW;
  if(IS(MTR_Ok)) return (cas_on && !F.mtr_nok) != (bool)ECU_MTR_OK_ACTIVE_LOW;
  return GPIO_PIN_RESET;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState s) { (void)p; (void)pin; (void)s; }
void set_ecu_ok(bool s) { app.fw_state = s; fw_ok = s; }
void set_buzzer(bool s) { (void)s; }
void set_cascadia_enable(bool s) { app.cascadia_en = s; mtr_en = s; }
void set_cascadia_on(bool s) { app.cascadia_on = s; cas_on = s; }
void set_brakelight(bool s) { app.brakelight = s; }
static void rule(const char *n, bool broken);
void set_ssa(int d)   /* the HV-safe light */
{ static bool lit; if(!G.late_frame || T >= 9000u) return; if(d > 0) lit = true;
  if(late_frames && !app.tsal && !app.bms_fail && !app.imd_fail && !app.bspd_fail) rule("HV-safe light off after a message arrived mid-cycle", d == 0);
  if(T >= 8900u) rule("HV-safe light never came on", !lit); }
void ecu_force_safe_outputs(void) { }
void ecu_watchdog_init(void) { }
void ecu_watchdog_refresh(void) { }
static ADC_HandleTypeDef a1, a2, a3; static uint32_t ch3;
HAL_StatusTypeDef stm32f767_adc_switch_channel(ADC_HandleTypeDef *h, uint32_t ch) { (void)h; ch3 = ch; return HAL_OK; }
static double pedal_now(int which) { const double v = G.rest + throttle_pct + (G.noise ? G.noise * (rand() / (double)RAND_MAX - .5) * 2 : 0); (void)which; return v < 0 ? 0 : v > 100 ? 100 : v; }
static uint16_t lerp(double a, double b, double p) { return (uint16_t)lrint(a + (b - a) * p / 100.0); }
HAL_StatusTypeDef stm32f767_adc_read_checked(ADC_HandleTypeDef *h, uint16_t *c)
{ if(h == &a1) *c = F.apps1 ? (uint16_t)(F.apps1 - 1) : getenv("RIG_APPS1") ? (uint16_t)atoi(getenv("RIG_APPS1")) : lerp(APPS1_0, APPS1_100, 100.0 - pedal_now(1));
  else if(h == &a2) *c = F.apps2 ? (uint16_t)(F.apps2 - 1) : lerp(APPS2_0, APPS2_100, 100.0 - pedal_now(0));
  else if(ch3 == BSE1_ADC_CH) *c = F.bse1 ? (uint16_t)(F.bse1 - 1) : getenv("RIG_BSE1") ? (uint16_t)atoi(getenv("RIG_BSE1")) : lerp(BSE1_MIN, BSE1_MAX, brake_pct);
  else *c = lerp(BSE2_MIN, BSE2_MAX, brake_pct); return HAL_OK; }
bool stm32f767_cycle_counter_available(void) { return true; }
uint32_t stm32f767_cycle_counter_read(void) { return T * 216000u; }
uint32_t stm32f767_cycles_to_us(uint32_t c) { return c / 216u; }

/* --------------------------------------------------------------- CAN bus */
/* RIG_RECORD=file, for compare_builds.py: every message to the inverter as it is loaded, and
 * after it what the ECU says about it. */
static FILE *record;
static void record_message(const uint8_t d[8])
{ if(record) fprintf(record, "%u message torque %d enable %d counter %d rest %02x%02x%02x%02x%x\n", T, (int16_t)(d[0] | d[1] << 8), d[5] & 1, d[5] >> 4, d[2], d[3], d[4], d[6] | d[7], d[5] & 14); }
static void record_state(void)
{ static int last[12]; const int now[12] = {app.torque_clamp_reason, (int)app.board.canbus.last_rejection_reason, (int)app.board.canbus.commit_rejections, app.cm200_target_torque_0p1nm, app.cm200_command_torque_0p1nm,
    app.battery_authority_state, app.torque_clamp_output_valid, app.lift_pedal, (int)app.torque_commit_count, app.torque_clamp_overrun_fault, (int)app.board.canbus.tx_resend_count, app.current_model_residual_fault};
  if(!record || !memcmp(last, now, sizeof now)) return; memcpy(last, now, sizeof now);
  fprintf(record, "%u state reason %d rejection %d rejections %d target %d command %d authority %d valid %d lift %d commits %d late %d resends %d residual %d\n", T, now[0], now[1], now[2], now[3], now[4], now[5], now[6], now[7], now[8], now[9], now[10], now[11]); }
static double rig_jitter(void) { return G.jitter; }
static uint32_t rig_late(void) { return G.late_max ? G.late_max : 3u; }
static bool chance(double p) { return p > 0 && (rand() / (double)RAND_MAX) < p; }
static CAN_TypeDef can_regs; static CAN_HandleTypeDef hcan = { .Instance = &can_regs }; static CAN_TxHeaderTypeDef hdr;
static struct { bool busy; uint32_t id; uint8_t d[8]; } mb;
/* Each enable restarts the inverter: for this long it sits in VSM 5 and gives
 * and echoes 0 Nm whatever it is asked for. Not measured on the car, and the
 * Cascadia CAN document gives no time. 100 ms is ten 0x0AC echoes, the shortest
 * restart that could have caused the ten-mismatch echo cut (finding 1). Set
 * RIG_CM_RESTART_MS to try another value; 0 is the old instant restart. */
#define CM_RESTART_MS 100u
static uint32_t cm_restart_ms = CM_RESTART_MS;
static struct { uint8_t next; int16_t cmd; bool en, lockout; uint32_t last_ms, timer, t0, on_at; bool up, seen, tripped; } cm;
static uint32_t try_at = 9500u, armed_at; static int tries; static int cmds_on, cmds_off, tx_lost;
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, CAN_FilterTypeDef *f) { (void)h; (void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *h) { (void)h; mb.busy = false; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h) { (void)h; return T < can_free_at ? HAL_ERROR : HAL_OK; }
bool ecu_can_enable_interrupts(void) { return true; }
HAL_CAN_StateTypeDef HAL_CAN_GetState(CAN_HandleTypeDef *h) { (void)h; return HAL_CAN_STATE_LISTENING; }
HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
/* RIG_BUS=file: every message the ECU got onto the bus. */
static FILE *bus_file;
static void note_bus(bool lost) { if(bus_file) { fprintf(bus_file, "%u %d %03X ", T, lost, mb.id); for(int i = 0; i < 8; i++) fprintf(bus_file, "%02X", mb.d[i]); fputc('\n', bus_file); } }
/* Messages of ECU_PI_BROADCAST are lost as often as the others, with random numbers of their own,
 * so that the rest of the run stays the same with and without them. */
static bool lost_extra(double p) { static uint32_t r = 1u; r = r * 1664525u + 1013904223u; return (r >> 8) % 1000000u < p * 1e6; }
static bool is_extra(uint32_t id) { return id >= 0x700u || (id >= 0x6F2u && id <= 0x6F4u); }
static void (*before_commit)(void);   /* a CAN message can arrive between the command and its commit */
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h) { (void)h; if(before_commit) before_commit(); return mb.busy ? 2u : 3u; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *x, uint8_t d[], uint32_t *m)
{ (void)h; if(x->StdId == CM_CANBUS_ID) record_message(d); mb.busy = true; mb.id = x->StdId; memcpy(mb.d, d, 8); *m = CAN_TX_MAILBOX0; return HAL_OK; }
static bool abort_req;
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h, uint32_t m) { (void)h; (void)m; abort_req = true; return HAL_OK; }
bool ecu_ams_link_tx_poll(canbus_t *c) { (void)c; return false; }
void ecu_dfu_poll(app_data_t *d) { (void)d; }
#include "app/logging/ecu_data_logger.h"
void ecu_data_logger_get_diag(ecu_data_logger_diag_t *out) { memset(out, 0, sizeof *out); }
#include "app/logging/ecu_crash.h"
#include "shared/diag/chip_supply.h"
#include "user_diskio_spi.h"
void USER_SPI_get_diag(user_spi_sd_diag_t *out) { memset(out, 0, sizeof *out); }
void ecu_pin_log_poll(uint32_t now) { (void)now; } void chip_supply_sample(void) { } chip_supply_t chip_supply_get(void) { return (chip_supply_t){ .valid = true, .supply_mv = 3300u }; }
bool ecu_data_logger_card_ok(uint32_t now) { (void)now; return true; }
void ecu_crash_alive(uint32_t stuck, bool startup, uint32_t now) { (void)stuck; (void)startup; (void)now; }
uint32_t ecu_crash_run(void) { return 1u; }
bool ecu_crash_last_calls(crash_calls_t *out) { memset(out, 0, sizeof *out); return false; }
bool ecu_crash_last(crash_record_t *out, bool *is_new) { memset(out, 0, sizeof *out); *is_new = false; return false; }
void ecu_data_logger_can_tx(uint32_t a, const uint8_t *b, bool c) { (void)a; (void)b; (void)c; }

/* RIG_ASK=1: a laptop asks for values every millisecond, ten times as often as is answered, and
 * every fifth request is nonsense. compare_builds.py also builds versions without the table. */
#if __has_include("app/values_table.h")
#include "app/values_table.h"
static void ask(void)
{ static int on = -1; static uint32_t n, r = 1u; if(on < 0) on = getenv("RIG_ASK") != NULL; if(!on) return; n++; r = r * 1664525u + 1013904223u;
  uint8_t d[8] = { DER_OP_READ, (uint8_t)((r >> 8) % (ecu_values.count + 2u)) }; if(n % 7u == 0u) { d[0] = DER_OP_INFO; d[3] = (uint8_t)(n % 9u); } if(n % 1009u == 0u) d[0] = DER_OP_TABLE;
#ifdef DER_LISTS
  if(n % 6u == 0u) { d[0] = DER_OP_RECORD; d[1] = d[4] = (uint8_t)(r >> 9) % 70u; d[2] = (uint8_t)((r >> 16) % 8u << 5 | (r >> 20) % 7u); } if(n % 13u == 0u) { d[0] = DER_OP_LIST; d[1] = (uint8_t)(r >> 12) % 9u; d[2] = (uint8_t)(r >> 17) % 4u; }
#endif
  if(n % 5u == 0u) for(int i = 0; i < 8; i++) d[i] = (uint8_t)(r >> (3 * i)); canbus_request_isr(&app.board.canbus, n % 11u ? 8u : (uint8_t)(r >> 28), d); }
#else
static void ask(void) { }
#endif

static void rx(uint32_t id, const uint8_t d[8])
{ bool ok = false; if(ams_is_known_can_id(id)) ok = ams_parse_can_frame(&app.board.ams, id, true, 8, d, HAL_GetTick());
  else if(cm200_is_known_can_id(id)) ok = cm200_parse_can_frame(&app.board.cm200, id, true, 8, d, HAL_GetTick());
  if(ok) { app.board.canbus.rx_accepted_count++; app.board.canbus.rx0_accepted_count++; } }
static void le(uint8_t *d, int v) { d[0] = (uint8_t)v; d[1] = (uint8_t)(v >> 8); }
static void be(uint8_t *d, int v) { d[0] = (uint8_t)(v >> 8); d[1] = (uint8_t)v; }

/* Moving limits (argument "m<seed>"): explore mode in which the limits of the AMS and the CM200
 * change all the time, also between a lost message and its resend. Own random numbers. */
static bool moving; static uint32_t mv_state; static int cm_cap = 2300, limit_moves;
static uint32_t mv_rand(uint32_t n) { mv_state = mv_state * 1664525u + 1013904223u; return (mv_state >> 8) % n; }
static void move_cap(void)
{ static const int odd[] = {0, -10, 1, 2300, 32767, 1500}; cm_cap = mv_rand(12) == 0 ? odd[mv_rand(6)] : mv_rand(3) == 0 ? 2300 : cm.cmd > 20 ? cm.cmd - 15 + (int)mv_rand(31) : (int)mv_rand(2300); }
static void move_after_loss(void)
{ if(!moving || mv_rand(3)) return; limit_moves++; uint8_t d[8] = {0};
  if(mv_rand(2)) { move_cap(); d[0] = (uint8_t)cm_cap; d[1] = (uint8_t)(cm_cap >> 8); rx(CM200_TORQUE_CAP_CAN_ID, d); }
  if(mv_rand(2)) app.board.ams.power_consumer.active_immediate.discharge.current_limit_a = (float)mv_rand(800) * .1f;
  if(mv_rand(25) == 0) app.board.ams.power_consumer.active_immediate.discharge.authorized = 0u; }
static double rest_torque;
static double torque, amps, rpm = 500, rpm_max, amps_max;                     /* the motor: 60 ms lag, 500 rpm, 220 V */
static bool no_fast; static double bus_v = 220, motor_eff = .9, amps_seen, amps_noise, rpm_noise; static uint32_t amps_delay; static int dcl_0p1a = 800;   /* the AMS sees the current amps_delay later */
/* Pedal release and re-press, for the scenario that reports finding 1. Times
 * are from the press. The odd spacing moves each press against the 10 ms
 * command cycle. */
#define PRESSES 5u
#define PRESS_EVERY_MS 4003u
#define RELEASE_MS 500u
static struct { unsigned n, off, on, echo_run, no_torque; uint32_t at, echo0, asked, first, last, dead; double step; bool waiting; } ped;
static void ped_command(bool was_on, int16_t asked)
{ if(!ped.n) return; if(was_on && !cm.en) ped.off++; if(!was_on && cm.en) ped.on++;
  if(!ped.waiting) return; if(asked > 0 && !ped.asked) ped.asked = T;
  if(cm.cmd > 0) { ped.waiting = false; ped.no_torque--; ped.step = fmax(ped.step, cm.cmd * .1);
    const uint32_t k = T - ped.at; if(!ped.first || k < ped.first) ped.first = k; if(k > ped.last) ped.last = k; if(T - ped.asked > ped.dead) ped.dead = T - ped.asked; } }
static void bus_step(void)
{
  /* At 1 Mbit/s about seven messages fit into a millisecond. */
  for(int n = 0; mb.busy && n < 7; n++) { if(n && !is_extra(mb.id)) break; const bool dead = F.bus_dead || F.ecu_tx_dead; const bool lost = dead || (is_extra(mb.id) ? lost_extra(F.ecu_tx_loss) : chance(F.ecu_tx_loss)); note_bus(lost);
    mb.busy = false;
    if(lost) { if(!is_extra(mb.id)) tx_lost++; if(mb.id == CM_CANBUS_ID) move_after_loss(); const uint32_t e = dead ? HAL_CAN_ERROR_TX_TERR0 : HAL_CAN_ERROR_TX_ALST0; (void)canbus_tx_error_isr(&app.board.canbus, e); }
    else { if(!F.tx_mute) canbus_tx_complete_isr(&app.board.canbus, CAN_TX_MAILBOX0);
      if(mb.id == CM_CANBUS_ID && cm.up) { const bool en = mb.d[5] & 1u; if((mb.d[5] >> 4) == cm.next || !cm.seen) { cm.seen = true; cm.next = (uint8_t)(((mb.d[5] >> 4) + 1) & 15);
          const bool was_on = cm.en; const int16_t asked = (int16_t)(mb.d[0] | mb.d[1] << 8); if(!en) cm.lockout = false; cm.en = en && !cm.lockout && !cm.tripped; if(cm.en && !was_on) cm.on_at = T;
          cm.cmd = cm.en && T - cm.on_at >= cm_restart_ms ? asked : 0; cm.last_ms = T; ped_command(was_on, asked); en ? cmds_on++ : cmds_off++; } } } }
  if(!cas_on) { memset(&cm, 0, sizeof cm); cm.t0 = T; } else if(!cm.up && T - cm.t0 > 500u) { cm.up = true; cm.lockout = true; cm.timer = 0; }
  if(F.cm_trip && cm.up) { F.cm_trip = false; cm.tripped = true; }   /* stays until it is switched off */
  if(cm.tripped) { cm.en = false; cm.cmd = 0; }
  if(F.cm_reset) { F.cm_reset = false; memset(&cm, 0, sizeof cm); cm.t0 = T; }
  if(cm.up) { cm.timer = (T - cm.t0) / 3u; if(cm.en && T - cm.last_ms > 500u) { cm.en = false; cm.cmd = 0; cm.lockout = true; }
    const bool q = F.cm_dead || F.bus_dead; uint8_t d[8];
#define SEND(id) do { if(!q && !chance(F.cm_loss)) { rx(id, d); if(F.cm_dup) rx(id, d); } } while(0)
    const uint32_t slip = G.drift ? T / 800u : 0u;      /* the inverter clock slowly slides past the ECU clock */
    if((T + slip) % 10u == 3u) {
      memset(d, 0, 8); le(d + 2, (int)(rpm_noise ? rpm + rpm_noise * (2.0 * rand() / RAND_MAX - 1) : rpm)); SEND(CM200_MOTOR_POSITION_CAN_ID);
      memset(d, 0, 8); le(d, (air_closed && !F.tsal_off) ? (int)(bus_v * 10) : 0); SEND(CM200_VOLTAGE_CAN_ID);
      memset(d, 0, 8); d[0] = !air_closed ? 1 : !cm.en ? 4 : T - cm.on_at < cm_restart_ms ? 5 : 6; d[2] = 1; d[5] = (uint8_t)(cm.next << 4); d[6] = (uint8_t)((cm.en ? 1 : 0) | (cm.lockout ? 0x80 : 0)); d[7] = 1; if(F.cm_odd) d[2] = 200; SEND(CM200_INTERNAL_STATES_CAN_ID);
      memset(d, 0, 8); if(F.cm_fault || cm.tripped) d[4] = 1; SEND(CM200_FAULTS_CAN_ID);
      memset(d, 0, 8); le(d, cm.cmd + ((cm.cmd && getenv("RIG_ECHO")) ? atoi(getenv("RIG_ECHO")) : 0)); le(d + 2, (int)lrint(torque * 10)); memcpy(d + 4, &cm.timer, 4); SEND(CM200_TORQUE_TIMER_CAN_ID);
      if(moving && mv_rand(10) == 0) move_cap(); memset(d, 0, 8); le(d, cm_cap); le(d + 2, 0); SEND(CM200_TORQUE_CAP_CAN_ID); }
    if(T % 100u == 4u) { memset(d, 0, 8); le(d, 300); le(d + 2, 350); le(d + 4, 400); SEND(CM200_TEMPERATURES_1_CAN_ID); SEND(CM200_TEMPERATURES_2_CAN_ID); SEND(CM200_TEMPERATURES_3_CAN_ID); } }
  torque += ((air_closed ? cm.cmd * 0.1 : 0.0) - torque) / 60.0; 
  if(G.free_wheels) { /* 0.05 kg m2, light drag, torque fades above 5000 rpm */
    const double fade = rpm < 5000 ? 1 : rpm > 6000 ? 0 : (6000 - rpm) / 1000; const double drag = rpm > 1 ? 1.5 + rpm * 0.0008 : 0;
    rpm += (torque * fade - drag) / 0.05 / 0.10472 / 1000; if(rpm < 0) rpm = 0; amps = torque * fade * rpm * 0.10472 / motor_eff / bus_v + 1.0 + F.amps_add; }
  else amps = torque * rpm * 0.10472 / motor_eff / bus_v + 1.0 + F.amps_add;
  static double line[256]; line[T % 256u] = amps; amps_seen = line[(T - amps_delay) % 256u]; if(amps_noise) amps_seen += amps_noise * (2.0 * rand() / RAND_MAX - 1);
  if(rpm > rpm_max) rpm_max = rpm; if(amps > amps_max) amps_max = amps;
}

/* RIG_AMS_FRAMES=file: replay the CAN messages the real AMS firmware sent in
 * its own simulation (AMS host_tests/rig, RIG_FRAMES) instead of the model. */
static FILE *replay; static bool replay_on;
static bool ams_bms_ok; static uint32_t ams_boot; static double acc; static int nacc;
static bool limit_zero(void) { return F.ams_zero || T < G.zero_until; }   /* healthy, but 0 A */
static void ams_step(void)
{
  if(replay_on) { static uint32_t h[2]; static uint8_t rd[8]; static bool have;
    for(;;) { if(!have) { if(fread(h, 8, 1, replay) != 1 || fread(rd, 8, 1, replay) != 1) return; have = true; } if(h[0] > T) return; have = false; ams_bms_ok = h[1] >> 31; if(!F.ams_dead && !F.bus_dead && !chance(F.ams_loss)) rx(h[1] & 0x7FFu, rd); } }
  static uint8_t seq, fseq, ctr; uint8_t d[8]; const uint32_t up = T < G.ams_delay ? 0u : T - (ams_boot > G.ams_delay ? ams_boot : G.ams_delay); ams_bms_ok = up > 2000u && !F.bms_real;
  const bool q = F.ams_dead || F.bus_dead || up < 300u;
static uint8_t last[2048][8];                        /* stuck AMS: repeats its last frames */
#define ASEND(id) do { if(F.ams_stuck) memcpy(d, last[id], 8); else memcpy(last[id], d, 8); if(!q && !chance(F.ams_loss)) { rx(id, d); if(F.ams_rep == (id)) { rx(id, d); F.ams_rep = 0u; rep_done = true; } } } while(0)
  if(T % 20u == 7u) { acc += amps_seen; nacc++; memset(d, 0, 8); be(d, (int)lrint(amps_seen * 10)); d[2] = !F.ams_iinvalid; d[3] = fseq++; if(!no_fast) ASEND(0x68Cu); }
  if(T % 100u == 8u) { const double avg = nacc ? acc / nacc : 0; acc = 0; nacc = 0;
    const bool v = !F.ams_vinvalid; memset(d, 0, 8); d[0] = AMS_ECU_COMPACT_PROTOCOL_VERSION; d[1] = seq++; d[2] = 1; d[3] = (uint8_t)((ams_bms_ok ? 1 : 0) | (v ? 0x10 : 0) | (F.ams_iinvalid ? 0 : 0x20) | (F.ams_warn ? 8 : 0) | 0x40); ASEND(0x680u);
    memset(d, 0, 8); be(d, AMS_TOTAL_CELL_COUNT * 37); be(d + 2, (int)lrint(avg * 10)); be(d + 4, 3700); be(d + 6, 3710); ASEND(0x681u);
    memset(d, 0, 8); be(d, 300); be(d + 2, 200); be(d + 4, 250); d[6] = 50; if(F.ams_warn) { be(d, 470); be(d + 2, 430); be(d + 4, 450); d[7] = 5; } ASEND(0x682u);
    memset(d, 0, 8); d[6] = AMS_TOTAL_CELL_COUNT; d[7] = AMS_TOTAL_TEMP_COUNT; ASEND(0x683u);
    if(moving) dcl_0p1a = mv_rand(3) ? 800 : 20 + (int)mv_rand(780);
    uint8_t p[DER26_POWER_CORE_FRAME_COUNT][8]; const uint8_t ok = DER26_POWER_FLAG_VALID | DER26_POWER_FLAG_AUTHORITY_VALID;
    if(v && !F.ams_iinvalid && !limit_zero()) make_bundle(ctr, p, ok, ok); else make_zero_bundle(ctr, p);
    if(v && !F.ams_iinvalid && !limit_zero() && dcl_0p1a != 800) { put_u16(p[0], 2u, (uint16_t)dcl_0p1a); for(int k = 2; k < 4; k++) if(p[3][k] * 10 > dcl_0p1a) p[3][k] = (uint8_t)(dcl_0p1a / 10);
      finalize(DER26_POWER_DCL_ID, p[0]); finalize(DER26_POWER_ENVELOPE_ID, p[3]); }
    ctr = (uint8_t)((ctr + 1) & 15);
    for(unsigned i = 0; i < DER26_POWER_CORE_FRAME_COUNT; i++) { memcpy(d, p[i], 8); ASEND(DER26_POWER_DCL_ID + i); } }
}

/* ------------------------------------------------------------- scenarios */
typedef struct { const char *name; void (*f)(uint32_t t); void (*pre)(void); } scen_t;       /* t = ms since injection */
#define S(n) static void n(uint32_t t)
#define WIN(a) (t < (a))
S(none) { (void)t; }
S(tx1) { F.ecu_tx_loss = WIN(1) ? 1 : 0; }           /* exactly one command window */
S(tx10) { F.ecu_tx_loss = WIN(10) ? 1 : 0; }
S(txp1) { (void)t; F.ecu_tx_loss = .01; }
S(txp5) { (void)t; F.ecu_tx_loss = .05; }
S(txp20) { (void)t; F.ecu_tx_loss = .20; }
S(rxp5) { (void)t; F.ams_loss = F.cm_loss = .05; }
S(bus50) { F.bus_dead = WIN(50); }
S(bus300) { F.bus_dead = WIN(300); }
S(bus900) { F.bus_dead = WIN(900); }
S(bus3s) { F.bus_dead = WIN(3000); }
S(flap) { F.bus_dead = WIN(4000) && (t % 200u) < 60u; }
S(ams300) { F.ams_dead = WIN(300); }
S(ams3s) { F.ams_dead = WIN(3000); }
S(amsreset) { if(t == 0) ams_boot = T; }
S(cm300) { F.cm_dead = WIN(300); }
S(cm1500) { F.cm_dead = WIN(1500); }
S(cmodd) { F.cm_odd = WIN(10); }
S(cmreset) { if(t == 0) F.cm_reset = true; }
S(cmfault) { F.cm_fault = WIN(50); }
S(apps1) { F.apps1 = WIN(2) ? 1 : 0; }
S(apps20) { F.apps1 = WIN(20) ? 1 : 0; }
S(appsbuzz) { F.apps1 = (WIN(5000) && (t % 100u) < 3u) ? 1 : 0; }
S(appsopen) { F.apps1 = WIN(3000) ? 1 : 0; }
S(appshigh) { F.apps1 = WIN(5) ? 1 + APPS1_0 : 0; }
S(bse10) { F.bse1 = WIN(10) ? 1 : 0; }
S(bsebuzz) { F.bse1 = (WIN(5000) && (t % 100u) < 10u) ? 1 : 0; }
S(bsespike) { F.bse1 = WIN(10) ? 1 + 2500 : 0; }
S(bmspin) { F.bms_fail = WIN(20); }
S(imdpin) { F.imd_fail = WIN(20); }
S(bspdpin) { F.bspd_fail = WIN(20); }
S(mtrpin) { F.mtr_fault = WIN(20); }
S(tsal40) { F.tsal_off = WIN(40); }
S(mok40) { F.mtr_nok = WIN(40); }
S(vbad) { F.ams_vinvalid = WIN(100); }
S(ibad) { F.ams_iinvalid = WIN(60); }
S(spike) { F.amps_add = WIN(60) ? 45 : 0; }
S(overlong) { F.amps_add = WIN(3000) ? 60 : 0; }
S(bmsreal) { F.bms_real = F.bms_fail = WIN(3000); }
S(amswarn) { (void)t; F.ams_warn = true; }
S(txmute) { F.tx_mute = WIN(15); }                   /* sent, but the chip never says so */
S(pedalhold) { F.ams_dead = WIN(1200); }
S(pedallift) { F.ams_dead = WIN(1200); throttle_pct = (t > 3000u && t < 3300u) ? 0 : 40; }
S(pedaltap) { const uint32_t i = t / PRESS_EVERY_MS, k = t % PRESS_EVERY_MS; if(i >= PRESSES) return;
  if(k == 0) { if(i == 0) ped.echo0 = app.board.cm200.torque_echo_mismatch_total; throttle_pct = 0; ped.n++; ped.no_torque++; ped.waiting = false; }
  if(k == RELEASE_MS) { throttle_pct = 40; ped.at = T; ped.asked = 0; ped.waiting = true; } }
S(zerohold) { F.ams_zero = WIN(10000); }
S(zerolift) { F.ams_zero = WIN(10000); throttle_pct = (t > 12000u && t < 12300u) ? 0 : 40; }
S(cells8s) { F.ams_vinvalid = WIN(8000); }
S(ams8s) { F.ams_dead = WIN(8000); }
S(cmrestart600) { if(t == 0) { cm_restart_ms = 600; F.cm_reset = true; } F.ecu_tx_dead = WIN(700); }
S(cmtrip) { if(t == 0) F.cm_trip = true; }                          /* gone only after switching it off */
S(cmfault3) { F.cm_fault = t % 5000u < 150u && t < 15000u; }       /* three faults that go away */
S(cmfault4) { F.cm_fault = t % 5000u < 150u && t < 20000u; }
S(mtrpin2) { F.mtr_fault = WIN(400); }
S(bus4s) { F.bus_dead = WIN(4000); }
/* Inverter noise on everything: current, CAN, the fault and OK pins, HV reading. */
S(emi) { static const uint32_t every = 7; amps_noise = 40; F.ecu_tx_loss = F.ams_loss = F.cm_loss = .03; if(t % every == 0) { F.mtr_fault = chance(.3); F.mtr_nok = chance(.05); }
  F.cm_odd = chance(.01); F.bse1 = 0; F.apps1 = 0; if(t % 1000u < 60u) F.bus_dead = chance(.5); else F.bus_dead = false; }
#define P(n) static void n(void)
S(amsrep) { if(t == 100u) F.ams_rep = DER26_POWER_DCL_ID; if(t == 600u) F.ams_rep = DER26_POWER_CCL_ID; if(t == 1100u) F.ams_rep = DER26_POWER_SOH_ID; }
P(lateframe) { G.late_frame = true; }
P(zeroarm) { G.zero_until = 14000; }
P(rest3) { G.rest = 3; }
P(rest7) { G.rest = 7; }
P(noisy) { G.noise = 4; }
P(amslate) { G.ams_delay = 14000; }
P(blip) { G.blip_arming = true; }
P(pinarm) { G.pin_arming = G.rearm = true; }
P(pinlong) { G.pin_arming = G.rearm = true; G.pin_ms = 460; }
P(lossy) { G.lossy_arming = true; }
P(wheels) { G.free_wheels = true; rpm = 0; }
P(pdown) { G.pedal_down = true; }
P(late) { G.jitter = .3; }
P(busstuck) { can_free_at = 6000; }
P(rearm) { G.rearm = true; }
P(drift) { G.drift = true; }
P(driftwheels) { G.drift = true; G.free_wheels = true; rpm = 0; }
static const scen_t sc[] = { {"nothing wrong", none},
 {"1 ECU command lost", tx1}, {"10 ms of ECU commands lost", tx10}, {"1% of ECU commands lose the bus", txp1}, {"5% of ECU commands lose the bus", txp5}, {"20% of ECU commands lose the bus", txp20},
 {"5% of AMS + CM200 messages lost", rxp5}, {"CAN dead 50 ms", bus50}, {"CAN dead 0.3 s", bus300}, {"CAN dead 0.9 s", bus900}, {"CAN dead 3 s", bus3s}, {"CAN drops 60 ms every 0.2 s, 4 s", flap},
 {"AMS silent 0.3 s", ams300}, {"AMS silent 3 s", ams3s}, {"AMS reboots", amsreset},
 {"CM200 silent 0.3 s", cm300}, {"CM200 silent 1.5 s", cm1500}, {"1 odd CM200 message", cmodd}, {"CM200 reboots", cmreset}, {"CM200 reports a fault", cmfault},
 {"pedal wire glitch 2 ms", apps1}, {"pedal wire glitch 20 ms", apps20}, {"pedal wire 3 ms glitch every 0.1 s", appsbuzz}, {"pedal wire open 3 s", appsopen}, {"pedal 1 reads full 5 ms", appshigh},
 {"brake wire glitch 10 ms", bse10}, {"brake wire glitch every 0.1 s", bsebuzz}, {"brake sensor spike 10 ms", bsespike},
 {"BMS pin glitch 20 ms", bmspin}, {"IMD pin glitch 20 ms", imdpin}, {"BSPD pin glitch 20 ms", bspdpin}, {"motor-fault pin glitch 20 ms", mtrpin}, {"TSAL glitch 40 ms", tsal40}, {"motor-OK glitch 40 ms", mok40},
 {"1 bad cell scan", vbad}, {"3 bad current samples", ibad}, {"+45 A for 60 ms", spike},
 {"REAL: +60 A for 3 s", overlong}, {"REAL: BMS fault 3 s", bmsreal}, {"AMS silent 1.2 s, pedal held", pedalhold}, {"AMS silent 1.2 s, pedal lifted at 3 s", pedallift}, {"AMS warning: pack at 47 C", amswarn},
 {"pedal rests at 3 %", none, rest3}, {"pedal rests at 7 %", none, rest7}, {"pedal noise +/-4 %", none, noisy}, {"AMS boots 14 s after the ECU", none, amslate},
 {"CAN blip while arming", none, blip}, {"5% messages lost while arming", none, lossy}, {"pedal held down while arming", none, pdown},
 {"wheels spin freely", none, wheels}, {"tasks run up to 3 ms late", none, late}, {"inverter clock drifts", none, drift}, {"inverter clock drifts, wheels free", none, driftwheels}, {"BMS trip, driver re-arms", bmsreal, rearm}, {"CAN dead 3 s, driver re-arms", bus3s, rearm},
 {"torque frame never confirmed, driver re-arms", txmute, rearm}, {"CAN bus stuck for 6 s at power-up", none, busstuck},
 {"pedal lifted 0.5 s, pressed again, x5", pedaltap},
 {"AMS limit 0 A for 10 s, pedal held", zerohold}, {"AMS limit 0 A for 10 s, pedal lifted later", zerolift}, {"AMS limit 0 A while arming", none, zeroarm},
 {"REAL: cell voltages invalid 8 s", cells8s}, {"AMS silent 8 s", ams8s},
 {"CM200 restart 0.6 s, commands lost 0.7 s", cmrestart600}, {"CM200 trips until switched off", cmtrip, rearm}, {"CM200 fault 0.15 s, three times", cmfault3, rearm},
 {"CM200 fault 0.15 s, four times", cmfault4, rearm}, {"motor-fault pin 0.4 s", mtrpin2, rearm}, {"CAN dead 4 s, pedal held", bus4s},
 {"fault pin 150 ms while arming", none, pinarm}, {"fault pin 460 ms while arming", none, pinlong}, {"inverter noise on everything", emi},
 {"AMS limit messages each repeated once", amsrep}, {"inverter voltage arrives mid-cycle", none, lateframe} };

/* Random mode: three short faults at random times on top of each other, and
 * rules that must hold whatever happens. */
static int fz_n, fz_id[4]; static uint32_t fz_at[4]; static int bad_rules;
static const int fz_pool[] = {1,2,3,5,6,7,8,9,10,11,12,13,14,15,16,17,18,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,38};
static void fuzz(uint32_t t)
{ if(t == 0) fz_n = 1 + rand() % 4;
  if(t == 0) for(int i = 0; i < fz_n; i++) { fz_id[i] = fz_pool[rand() % (sizeof fz_pool / sizeof *fz_pool)]; fz_at[i] = (uint32_t)rand() % 5000u; }
  memset(&F, 0, sizeof F); typeof(F) sum = F;
  for(int i = 0; i < fz_n; i++) if(t >= fz_at[i]) { memset(&F, 0, sizeof F); sc[fz_id[i]].f(t - fz_at[i]);
    for(size_t k = 0; k < offsetof(typeof(F), ecu_tx_dead); k += sizeof(double)) { double v; memcpy(&v, (char *)&F + k, 8); double w; memcpy(&w, (char *)&sum + k, 8); if(v > w) memcpy((char *)&sum + k, &v, 8); }
    for(size_t k = offsetof(typeof(F), ecu_tx_dead); k < sizeof F; k++) ((char *)&sum)[k] |= ((char *)&F)[k]; }
  F = sum; }
static void rule(const char *n, bool broken) { static const char *seen[8]; if(!broken) return; for(int i = 0; i < 8; i++) { if(seen[i] == n) return; if(!seen[i]) { seen[i] = n; break; } }
  bad_rules++; if(G.explore) { printf("RULE BROKEN at %u ms: %s\n", T - 22000u, n); return; }
  printf("RULE BROKEN at %u ms: %s  [faults %d@%u %d@%u %d@%u %d@%u]\n", T - 22000u, n, fz_id[0], fz_at[0], fz_id[1], fz_at[1], fz_id[2], fz_at[2], fz_id[3], fz_at[3]); }
static void check_rules(void)
{
#if ECU_TEST_RELAXED
  /* An inverter that was lost, faulted or restarted: no torque before the pedal was lifted. */
  static uint32_t gone_since, need_lift, up_since; static bool was_closed;
  if(!app.cascadia_on || !air_closed) up_since = T;
  if(app.cm200_ready || T - up_since < 100u) gone_since = T; else if(T - gone_since >= 75u && throttle_pct >= 8) need_lift = T;
  if(throttle_pct < 2) need_lift = 0;
  rule("torque after a lost inverter without lifting the pedal", cm.cmd != 0 && cm.last_ms == T && need_lift);
  /* The AIRs open only for the BMS, IMD, BSPD, or when the tries for the inverter are used up. */
  static uint32_t reason; if(F.bms_fail || F.bms_real || F.imd_fail || F.bspd_fail || T - ams_boot < 3000u || app.cm200_runtime_fault_latched) reason = T;
  rule("AIRs opened without a battery, IMD or BSPD fault", was_closed && !air_closed && T - reason > 2500u && T > 22000u); was_closed = air_closed;
  rule("ECU needs a reset for the inverter before the tries are used up", app.cm200_startup_timeout);
#endif
 static uint32_t rtd_off, air_off, pin_since, zero_since, lifted; const bool on = cm.cmd != 0 && cm.last_ms == T;   /* a torque command arrived now */
  rule("torque cut by a repeated AMS limit message", rep_done && cm.cmd == 0);
  if(app.rtd_mode == RTD_ENABLED) rtd_off = T; if(air_closed) air_off = T; if(!F.bms_fail) pin_since = T; if(throttle_pct < 5) lifted = T;
  rule("torque without ready-to-drive", on && T - rtd_off > 100u);
  rule("torque with the AIRs open", on && T - air_off > 400u);
  rule("torque 0.25 s after the BMS pin says fault", on && T - pin_since > 250u);
  static uint32_t limited; if(!limit_zero()) limited = T;
  rule("torque 0.25 s after the AMS limit went to 0 A", on && T - limited > 250u);
  static rtd_state_t mode; rule("ready-to-drive started with a 0 A limit", app.rtd_mode == RTD_ENABLED && mode != RTD_ENABLED && T - limited > 250u); mode = app.rtd_mode;
  static bool was; if(cm.cmd != 0) { rule("motor restarted by itself with the pedal held", !was && zero_since && T - zero_since > 900u && lifted < zero_since); was = true; zero_since = 0; } else { if(was || !zero_since) zero_since = T; was = false; } }

/* Explore mode (argument "x<seed>"): 1-6 faults of any length from 1 ms to 6 s,
 * a driver who works the pedals at random, then quiet. Prints the outcome and
 * checks rules about torque that must hold whatever happens. */
enum { E_TXLOSS, E_AMSLOSS, E_CMLOSS, E_TXDEAD, E_AMSDEAD, E_CMDEAD, E_BUSDEAD, E_BMSPIN, E_IMDPIN, E_BSPDPIN, E_MTRPIN, E_TSAL, E_MOK, E_APPS1, E_APPS2, E_BSE1,
  E_VBAD, E_IBAD, E_CMRESET, E_CMODD, E_CMFAULT, E_AMPS, E_AMSBOOT, E_LATE, E_AMSSTUCK, E_BMSREAL, E_CMDUP, E_APPSBUZZ, E_LVDIP, E_N };
static const char *const en[E_N] = {"tx loss","ams loss","cm loss","tx dead","ams dead","cm dead","bus dead","bms pin","imd pin","bspd pin","mtr pin","tsal","motor ok","apps1 stuck","apps2 stuck","bse1 stuck",
  "cells invalid","current invalid","cm reboot","cm odd","cm fault","extra amps","ams reboot","late tasks","ams stuck","BMS trip","cm dup","apps buzz","12V dip"};
static struct { int e; uint32_t at, len; double v; } ev[6]; static int nev;
static double rnd01(void) { return rand() / (double)RAND_MAX; }
static void explore_setup(unsigned seed)
{ srand(seed); G.explore = G.rearm = true; nev = 1 + (int)(rnd01() * rnd01() * 6); if(nev > 6) nev = 6;
  G.rest = rnd01() < .3 ? rnd01() * 6 : 0; G.noise = rnd01() < .3 ? rnd01() * 1.5 : 0; G.drift = rand() & 1; G.free_wheels = rnd01() < .3; if(G.free_wheels) rpm = 0;
  for(int i = 0; i < nev; i++) { ev[i].e = rand() % E_N; ev[i].at = (uint32_t)rand() % 8000u; ev[i].len = (uint32_t)exp(rnd01() * log(6000.0)); ev[i].v = rnd01(); if(!ev[i].len) ev[i].len = 1; } }
static void explore(uint32_t t)
{ memset(&F, 0, sizeof F); G.jitter = 0; if(moving) F.ecu_tx_loss = .15;
  for(int i = 0; i < nev; i++) { const uint32_t k = t - ev[i].at; const double v = ev[i].v; if(t < ev[i].at || k >= ev[i].len) continue;
    switch(ev[i].e) {
      case E_TXLOSS: F.ecu_tx_loss = fmax(F.ecu_tx_loss, v * .5); break; case E_AMSLOSS: F.ams_loss = v * .5; break; case E_CMLOSS: F.cm_loss = v * .5; break;
      case E_TXDEAD: F.ecu_tx_dead = true; break; case E_AMSDEAD: F.ams_dead = true; break; case E_CMDEAD: F.cm_dead = true; break; case E_BUSDEAD: F.bus_dead = true; break;
      case E_BMSPIN: F.bms_fail = true; break; case E_IMDPIN: F.imd_fail = true; break; case E_BSPDPIN: F.bspd_fail = true; break; case E_MTRPIN: F.mtr_fault = true; break;
      case E_TSAL: F.tsal_off = true; break; case E_MOK: F.mtr_nok = true; break;
      case E_APPS1: F.apps1 = 1 + (int)(v * 4095); break; case E_APPS2: F.apps2 = 1 + (int)(v * 4095); break; case E_BSE1: F.bse1 = 1 + (int)(v * 4095); break;
      case E_VBAD: F.ams_vinvalid = true; break; case E_IBAD: F.ams_iinvalid = true; break;
      case E_CMRESET: if(k == 0) F.cm_reset = true; break; case E_CMODD: F.cm_odd = true; break; case E_CMFAULT: F.cm_fault = true; break;
      case E_AMPS: F.amps_add = v * 120; break; case E_AMSBOOT: if(k == 0) ams_boot = T; break;
      case E_LATE: G.jitter = .3; G.late_max = 1u + (uint32_t)(v * 20); break; case E_AMSSTUCK: F.ams_stuck = true; break; case E_BMSREAL: F.bms_real = F.bms_fail = true; break;
      case E_CMDUP: F.cm_dup = true; break; case E_APPSBUZZ: if(k % 50u < 1u + (uint32_t)(v * 20)) F.apps1 = 1; break;
      case E_LVDIP: if(k == 0) { F.cm_reset = true; ams_boot = T; } break; } } }
static void explore_driver(uint32_t t)
{ static uint32_t next; static double want, bwant, slew = 1; if(t > 15000u) { want = t < 16500u ? 0 : 40; bwant = 0; slew = .5; }
  else if(t >= next) { static const double lv[] = {0, 0, 0, 15, 40, 40, 70, 100}; want = lv[rand() % 8]; bwant = rnd01() < .2 ? 60 : 0; slew = .1 + rnd01() * 2; next = t + 150u + (uint32_t)rand() % 2500u; }
  throttle_pct += throttle_pct < want ? fmin(slew, want - throttle_pct) : -fmin(slew * 3, throttle_pct - want); brake_pct = bwant; }
static void explore_rules(void)
{ static uint32_t press, both_off, cool; if(!press) press = both_off = cool = T; const bool on = cm.cmd != 0 && cm.last_ms == T;
  if(G.rest + G.noise + throttle_pct > 7) press = T; if(!(throttle_pct > 32 && brake_pct > 30)) both_off = T; if(amps < ECU_CHAR_CURRENT_LIMIT_A + 12) cool = T;
  rule("NO_TORQUE_LIFT_PEDAL while there is torque", app.lift_pedal && on);
  rule("torque with the pedal released for 0.3 s", on && cm.cmd > 100 && T - press > 300u);
  rule("torque with brake and throttle for 0.4 s", on && T - both_off > 400u);
  rule("torque after 0.9 s at 12 A over the limit", on && T - cool > 900u);
  rule("command over 150 Nm or negative", cm.cmd > 1500 || cm.cmd < 0);
  static double ped[250]; ped[T % 250u] = (throttle_pct + G.rest + G.noise) * 2 + 4; double top = 0; if(on) for(int i = 0; i < 250; i++) top = fmax(top, ped[i]);
  rule("more torque than the pedal asks for", on && cm.cmd * .1 > top + 15); }

#ifndef RIG_MAIN
#define RIG_MAIN main
#endif
int RIG_MAIN(int argc, char **argv)
{
  setvbuf(stdout, NULL, _IOLBF, 0);
  if(getenv("RIG_CM_RESTART_MS")) cm_restart_ms = (uint32_t)atoi(getenv("RIG_CM_RESTART_MS"));
  if(argc < 2) { printf("%zu\n", sizeof sc / sizeof *sc); return 0; }
  static const scen_t fz = {"random", fuzz}; static const scen_t xs = {"explore", explore}; moving = argv[1][0] == 'm'; const bool xp = moving || argv[1][0] == 'x'; const int n = atoi(argv[1] + xp); const bool rnd = !xp && n >= 1000; const scen_t *s = xp ? &xs : rnd ? &fz : &sc[n]; const bool trace = argc > 2; srand(rnd ? n : getenv("RIG_SEED") ? atoi(getenv("RIG_SEED")) : 7);
  memset(&app, 0, sizeof app); app.apps_fault = app.bse_fault = app.ams_fault = app.cm200_fault = true; app.rtd_mode = RTD_AWAIT_TSAL; app.current_source_epoch = 1;
#ifdef RIG_MODEL
  extern const ecu_pack_current_calibration_t *rig_calibration(void);
  if(!ecu_pack_current_calibration_qualify(rig_calibration(), 1u, &app.pack_current_calibration_runtime)) { puts("bad calibration"); return 2; }
#else
  (void)ecu_pack_current_calibration_qualify(&g_ecu_pack_current_calibration, 1u, &app.pack_current_calibration_runtime);
#endif
  if(getenv("RIG_BUS") && !(bus_file = fopen(getenv("RIG_BUS"), "w"))) return 2;
  if(getenv("RIG_RECORD") && !(record = fopen(getenv("RIG_RECORD"), "w"))) return 2; mv_state = (uint32_t)n;
  if(xp) explore_setup((unsigned)n); if(getenv("RIG_AMS_FRAMES")) { replay = fopen(getenv("RIG_AMS_FRAMES"), "rb"); replay_on = replay != NULL; } if(s->pre) s->pre(); if(rnd) { if(n % 2) G.jitter = .1; G.drift = (n % 3) == 0; G.free_wheels = (n % 5) == 0; }
  ams_init(&app.board.ams); cm200_init(&app.board.cm200); ecu_char_limiter_init(&app.char_limiter);
  poten_init(&app.board.apps1, APPS1_0, APPS1_100, &a1); poten_init(&app.board.apps2, APPS2_0, APPS2_100, &a2);
  pressure_sensor_init(&app.board.bse1, BSE1_MIN, BSE1_MAX, &a3, BSE1_ADC_CH); pressure_sensor_init(&app.board.bse2, BSE2_MIN, BSE2_MAX, &a3, BSE2_ADC_CH);
  canbus_device_init(&app.board.canbus, &hcan, &hdr); app.board.stm32f767.adc3_mutex = &a3;
  app.can_start_pending = app.canbus_hw_fault = !app.board.canbus.started;
  rtd_task_start(&app); error_task_start(&app); canbus_task_start(&app); bse_task_start(&app); apps_task_start(&app); bppc_task_start(&app);
  const uint32_t INJ = 22000u, END = getenv("RIG_END") ? (uint32_t)atoi(getenv("RIG_END")) : xp ? 50000u : 46000u; int rtd_lost = 0, air_open = 0; double before = 0, mn = 1e9, maxjump = 0, prev = 0; uint32_t t90 = 0, zero = 0; int off0 = 0; bool below = false;
  for(T = 1; T < END; T++) {
    app.cool_heartbeat_tick = T;
#ifdef RIG_MODEL
    /* The residual monitor latches until a reset when it starts before the AMS sends. This
     * build is only for comparing torque, so start it again often enough to drive. */
    if(T < 9000u || T % 1000u == 0u) { memset(&app.current_residual_monitor, 0, sizeof app.current_residual_monitor); app.current_model_residual_fault = false; }
#endif
    /* The driver: brake, press RTD, wait for it, release the brake, press the
     * pedal. Tries again every 4 s while it is not armed. */
    
    if(app.rtd_mode != RTD_ENABLED && (armed_at == 0 || G.rearm)) { armed_at = 0; if(T >= try_at) { const uint32_t k = T - try_at; brake_pct = 40; rtd_button = (k >= 500u && k < 900u) || (k >= 300u && k < 335u); if(k == 500u) tries++;   /* a noise spike, then the real press */
        rule("ready-to-drive started by a 35 ms button spike", k < 500u && app.rtd_mode == RTD_BUZZING);
        throttle_pct = G.pedal_down ? 40 : 0; if(G.blip_arming && tries == 1 && k >= 1500u && k < 1520u) F.cm_odd = true; else if(G.blip_arming) F.cm_odd = false;
        if(G.pin_arming && tries == 1) F.mtr_fault = k >= 1500u && k < 1500u + (G.pin_ms ? G.pin_ms : 150u);
        if(k >= 4000u) try_at = T + 1u; } else { brake_pct = 0; throttle_pct = 0; } }
    else if(app.rtd_mode == RTD_ENABLED) { if(!armed_at) armed_at = T; rtd_button = false; try_at = T + 3000u; if(T == armed_at + 1000u) brake_pct = 0;
        if(T < armed_at + 1500u) { if(!G.pedal_down) throttle_pct = 0; if(torque > rest_torque) rest_torque = torque; } else if(T == armed_at + 1500u) throttle_pct = 40; }
    if(G.lossy_arming && T < INJ) F.ams_loss = F.cm_loss = F.ecu_tx_loss = armed_at ? 0 : .05;
    if(xp && T >= INJ && app.rtd_mode == RTD_ENABLED && T > armed_at + 1500u) explore_driver(T - INJ);
    if(T >= INJ) s->f(T - INJ);
    ask(); bus_step(); ams_step();
    static uint32_t open_at = 0; if(!air_closed && T >= 9000u && T - open_at > 1500u && fw_ok && ams_bms_ok && (!open_at || G.rearm)) air_closed = true;
    if(air_closed && (!fw_ok || !ams_bms_ok)) { air_closed = false; open_at = T; if(T >= INJ) air_open++; if(trace) printf("%u AIRs open fw=%d bms=%d\n", T, fw_ok, ams_bms_ok); }
    static rtd_state_t pr; if(app.rtd_mode != pr) { if(pr == RTD_ENABLED && T >= INJ) rtd_lost++; if(trace) printf("%u rtd %d->%d\n", T, pr, app.rtd_mode); pr = app.rtd_mode; }
    run_tasks(); record_state(); if(T >= INJ) check_torque_log(T - INJ, T + 1u == END);
    if(T == INJ - 1u) { before = torque < 5 ? 80 : torque; off0 = cmds_off; prev = torque; }
    if(ped.n && app.board.cm200.torque_echo_mismatch_count > ped.echo_run) ped.echo_run = app.board.cm200.torque_echo_mismatch_count;
    if(T >= INJ) { if(torque < mn) mn = torque; if(cm.cmd == 0) zero++; if(torque < .9 * before) below = true; if(below && !t90 && torque >= .9 * before) t90 = T - INJ;
      if(torque - prev > maxjump) maxjump = torque - prev; prev = torque; }
    check_rules(); if(xp && T >= INJ) explore_rules();
    if(trace && T >= INJ && (T - INJ) % (argc > 2 && !strcmp(argv[2], "t2") ? 1u : 50u) == 0u && T < INJ + 4000u) printf("%u cmd %d tq %.1f A %.1f lim %.1f rtd %d f: ams%d can%d%d%d apps%d bse%d bp%d cm%d/%d\n", T, cm.cmd, torque, amps, app.char_limiter.torque_limit_nm, app.rtd_mode, app.ams_fault, app.canbus_rx_fault, app.canbus_tx_fault, app.canbus_hw_fault, app.apps_fault, app.bse_fault, app.bppc_fault, app.cm200_fault, app.cm200_ready);
  }
  const char *end = torque >= .9 * before ? "recovers" : app.char_limiter.fault_latched || app.cm200_runtime_fault_latched || app.board.canbus.tx_outcome_uncertain_latched ? "NEEDS ECU RESET" : rtd_lost ? "needs RTD again" : (throttle_pct > 5 ? "lift pedal, then drives" : "REDUCED TORQUE");
  if(record) { fprintf(record, "end lost %d moves %d\n", tx_lost, limit_moves); fclose(record); }
  if(rnd) return bad_rules != 0;
  if(!strncmp(end, "lift", 4) && strncmp(s->name, "inverter noise", 14)) rule("nothing says that the pedal must be lifted", !app.lift_pedal && app.rtd_mode == RTD_ENABLED && cm.cmd == 0 && !app.ams_fault && !app.apps_fault && !app.bse_fault && !app.bppc_fault && !app.cm200_fault && app.cm200_ready && throttle_pct > 5);
  /* 30 Nm, or at high speed half of the power that the current limit allows. */
  const bool full_drive = cm.cmd > 300 || cm.cmd * .1 * rpm * .10472 / bus_v > .5 * ECU_CHAR_CURRENT_LIMIT_A;
  if(xp) { const bool lat = app.char_limiter.fault_latched || app.cm200_runtime_fault_latched || app.board.canbus.tx_outcome_uncertain_latched;
    printf("%s rtd_lost %d air %d why %s%s%s%s", bad_rules ? "RULE " : full_drive ? "drives" : lat ? "RESET " : "STUCK ", rtd_lost, air_open, app.char_limiter.fault_latched ? "limiter " : "", app.cm200_runtime_fault_latched ? "cm200 " : "", app.board.canbus.tx_outcome_uncertain_latched ? "tx " : "", lat ? "" : "- ");
    if(!full_drive) printf("[rtd %d cmd %d fw %d ams%d can%d%d%d apps%d bse%d bp%d cm%d/%d tq %.0f A %.0f lim %.0f] ", app.rtd_mode, cm.cmd, fw_ok, app.ams_fault, app.canbus_rx_fault, app.canbus_tx_fault, app.canbus_hw_fault, app.apps_fault, app.bse_fault, app.bppc_fault, app.cm200_fault, app.cm200_ready, torque, amps, app.char_limiter.torque_limit_nm);
    for(int i = 0; i < nev; i++) printf("| %s @%u %ums %.2f ", en[ev[i].e], ev[i].at, ev[i].len, ev[i].v); printf("\n"); return bad_rules != 0; }
  char back[16]; if(!below) strcpy(back, "  -   "); else if(t90) snprintf(back, sizeof back, "%4.1f s", t90 / 1000.0); else strcpy(back, "never ");
  if(s->pre) printf("  [arming tries %d, torque before pedal %.1f Nm, max %.0f rpm, max %.0f A] ", tries, rest_torque, rpm_max, amps_max);
  printf("%-36s | %5.0f -> %3.0f Nm | off cmds %4d | back in %s | RTD lost %d | AIRs open %d | %s\n", s->name, before, mn, cmds_off - off0, back, rtd_lost, air_open, end);
  if(ped.n) printf("      finding 1 with a %u ms inverter restart: %u releases, inverter off %u times and on %u times, %u presses without torque\n"
    "      torque comes %u to %u ms after the press, up to %u ms after the ECU asks, in a step of up to %.1f Nm; wrong torque echo %u times, %u in a row\n",
    cm_restart_ms, ped.n, ped.off, ped.on, ped.no_torque, ped.first, ped.last, ped.dead, ped.step, app.board.cm200.torque_echo_mismatch_total - ped.echo0, ped.echo_run);

  return bad_rules != 0;
}
