/*
 * ecu_fault_table.h
 * Author: Mahad Faisal* (2026)
 *
 * What the car does for each fault. The code takes it from here and has no lists
 * of its own. Whether a fault is present is decided elsewhere (where the flag of
 * the row is set, app/fault_flags.h), and so are the times (config/settings.toml).
 *
 * torque        CUT         no torque as long as the fault is there
 * Firmware_OK   OPEN        opens the shutdown circuit (HV off) at once
 *               LASTS       ... when the fault lasts for fault_times.open_shutdown
 *               OPEN_START  ... at once, but not again after it was gone once since power on
 *               LASTS_START ... the same for LASTS
 * start         BLOCK       no ready to drive. During the buzzer it starts again
 *               BLOCK_SHORT ... but the test car lets a fault shorter than start.buzzer_fault pass
 * driving       END         ends ready to drive at once
 *               LASTS       ... when the fault lasts for fault_times.lose_ready
 * kind          HARD        together they are HARD_FAULT, and switch the inverter off
 *               SOFT        shown and logged as soft_fault
 *               INVERTER    goes to the inverter supervisor (inverter_retry), as CM200_FAULT
 * NO                        does nothing here
 *
 * TEST_CAR(a, b): a in the normal build, b in the test car (ECU_TEST_RELAXED).
 */
#ifndef ECU_FAULT_TABLE_H
#define ECU_FAULT_TABLE_H

#include "config/ecu_config.h"

#if ECU_TEST_RELAXED
#define TEST_CAR(normal, test) test
#else
#define TEST_CAR(normal, test) normal
#endif

#define ECU_FAULT_TABLE(F) \
/*  fault              torque Firmware_OK                    start        driving  kind */ \
F(HARD_FAULT,          CUT,   OPEN,                          BLOCK,       END,     NO)   /* any HARD row below, or an inverter fault that stays until a reset */ \
F(IMD,                 CUT,   OPEN,                          BLOCK,       END,     NO)   /* isolation fault */ \
F(BMS,                 CUT,   OPEN,                          BLOCK,       END,     NO)   /* BMS_OK is low */ \
F(BSPD,                CUT,   OPEN,                          BLOCK,       END,     NO)   \
F(CM200_FAULT,         CUT,   TEST_CAR(OPEN, OPEN_START),    BLOCK_SHORT, END,     SOFT) /* the inverter has a fault or has never been ready */ \
F(CM200_NOT_READY,     CUT,   NO,                            BLOCK_SHORT, LASTS,   NO)   /* no good feedback in this moment */ \
F(AMS_HEALTH,          NO,    TEST_CAR(LASTS, LASTS_START),  NO,          LASTS,   NO)   /* AMS silent or unhealthy. AMS_NO_TORQUE is then set too */ \
F(AMS_NO_TORQUE,       CUT,   NO,                            BLOCK_SHORT, NO,      SOFT) /* unhealthy, or its current limit is 0 A, missing or old */ \
F(CAN,                 CUT,   TEST_CAR(LASTS, LASTS_START),  BLOCK_SHORT, LASTS,   SOFT) /* one of the next three, once per cycle */ \
F(CAN_RX,              CUT,   TEST_CAR(LASTS, LASTS_START),  BLOCK_SHORT, LASTS,   NO)   \
F(CAN_TX,              CUT,   TEST_CAR(LASTS, LASTS_START),  BLOCK_SHORT, LASTS,   NO)   \
F(CAN_HARDWARE,        CUT,   NO,                            NO,          NO,      NO)   \
F(PEDAL,               CUT,   NO,                            BLOCK_SHORT, LASTS,   SOFT) \
F(BRAKE,               CUT,   NO,                            BLOCK_SHORT, LASTS,   SOFT) \
F(BRAKE_AND_PEDAL,     CUT,   NO,                            BLOCK_SHORT, NO,      SOFT) \
F(PACK_CURRENT,        CUT,   NO,                            NO,          NO,      SOFT) /* over the limit, or its measurement is lost */ \
F(COOLANT,             CUT,   OPEN,                          BLOCK,       END,     HARD) \
F(TORQUE_LATE,         CUT,   OPEN,                          BLOCK,       END,     HARD) /* the torque calculation was too slow */ \
F(TASK_STUCK,          CUT,   OPEN,                          BLOCK,       END,     HARD) \
F(STARTUP,             CUT,   OPEN,                          BLOCK,       END,     HARD) \
F(CAN_NOT_STARTED,     CUT,   OPEN,                          BLOCK,       END,     HARD) \
F(CM200_FAULT_PIN,     CUT,   TEST_CAR(OPEN, OPEN_START),    TEST_CAR(BLOCK, BLOCK_SHORT), END, TEST_CAR(HARD, INVERTER)) \
F(CLI,                 NO,    NO,                            NO,          NO,      SOFT) \
F(ACCELEROMETER,       NO,    NO,                            NO,          NO,      SOFT) \
F(DASHBOARD,           NO,    NO,                            NO,          NO,      SOFT)

/* Losing ready to drive opens the shutdown circuit for fault_times.shutdown_pulse. */
#define ECU_LOST_READY_OPENS_SHUTDOWN TEST_CAR(1, 0)

/* ---- From here on nothing to change: the table as one bit for each fault. ---- */
#define ECU_FAULT_NUMBER(name, torque, firmware_ok, start, driving, kind) ECU_NUMBER_##name,
enum { ECU_FAULT_TABLE(ECU_FAULT_NUMBER) ECU_FAULT_COUNT };
#define ECU_FAULT_BIT(name, torque, firmware_ok, start, driving, kind) ECU_FAULT_##name = 1 << ECU_NUMBER_##name,
enum { ECU_FAULT_TABLE(ECU_FAULT_BIT) };

enum { ECU_ACT_NO, ECU_ACT_CUT, ECU_ACT_OPEN, ECU_ACT_OPEN_START, ECU_ACT_LASTS, ECU_ACT_LASTS_START,
       ECU_ACT_BLOCK, ECU_ACT_BLOCK_SHORT, ECU_ACT_END, ECU_ACT_HARD, ECU_ACT_SOFT, ECU_ACT_INVERTER };
#define ECU_ACT(action) ECU_ACT2(action)    /* TEST_CAR() first */
#define ECU_ACT2(action) ECU_ACT_##action
#define ECU_IF(column, action, name) ((ECU_ACT(column) == ECU_ACT_##action) ? ECU_FAULT_##name : 0) |

#define ECU_ROW_CUT(name, torque, fw, start, driving, kind)         ECU_IF(torque, CUT, name)
#define ECU_ROW_OPEN(name, torque, fw, start, driving, kind)        ECU_IF(fw, OPEN, name)
#define ECU_ROW_OPEN_START(name, torque, fw, start, driving, kind)  ECU_IF(fw, OPEN_START, name)
#define ECU_ROW_LASTS(name, torque, fw, start, driving, kind)       ECU_IF(fw, LASTS, name)
#define ECU_ROW_LASTS_START(name, torque, fw, start, driving, kind) ECU_IF(fw, LASTS_START, name)
#define ECU_ROW_BLOCK(name, torque, fw, start, driving, kind)       ECU_IF(start, BLOCK, name)
#define ECU_ROW_BLOCK_SHORT(name, torque, fw, start, driving, kind) ECU_IF(start, BLOCK_SHORT, name)
#define ECU_ROW_END(name, torque, fw, start, driving, kind)         ECU_IF(driving, END, name)
#define ECU_ROW_END_LASTS(name, torque, fw, start, driving, kind)   ECU_IF(driving, LASTS, name)
#define ECU_ROW_HARD(name, torque, fw, start, driving, kind)        ECU_IF(kind, HARD, name)
#define ECU_ROW_SOFT(name, torque, fw, start, driving, kind)        ECU_IF(kind, SOFT, name)
#define ECU_ROW_INVERTER(name, torque, fw, start, driving, kind)    ECU_IF(kind, INVERTER, name)

enum
{
    /* HARD and INVERTER rows act through HARD_FAULT and CM200_FAULT, when the ERROR
     * task has published those. */
    ECU_FAULTS_HARD     = ECU_FAULT_TABLE(ECU_ROW_HARD) 0,
    ECU_FAULTS_INVERTER = ECU_FAULT_TABLE(ECU_ROW_INVERTER) 0,
    ECU_FAULTS_DIRECT   = ~(ECU_FAULTS_HARD | ECU_FAULTS_INVERTER),
    ECU_FAULTS_SOFT     = ECU_FAULT_TABLE(ECU_ROW_SOFT) 0,

    ECU_FAULTS_CUT_TORQUE       = (ECU_FAULT_TABLE(ECU_ROW_CUT) 0) & ECU_FAULTS_DIRECT,
    ECU_FAULTS_OPEN             = (ECU_FAULT_TABLE(ECU_ROW_OPEN) 0) & ECU_FAULTS_DIRECT,
    ECU_FAULTS_OPEN_START       = (ECU_FAULT_TABLE(ECU_ROW_OPEN_START) 0) & ECU_FAULTS_DIRECT,
    ECU_FAULTS_OPEN_LASTS       = (ECU_FAULT_TABLE(ECU_ROW_LASTS) 0) & ECU_FAULTS_DIRECT,
    ECU_FAULTS_OPEN_LASTS_START = (ECU_FAULT_TABLE(ECU_ROW_LASTS_START) 0) & ECU_FAULTS_DIRECT,
    ECU_FAULTS_BLOCK_LONG       = (ECU_FAULT_TABLE(ECU_ROW_BLOCK_SHORT) 0) & ECU_FAULTS_DIRECT,
    ECU_FAULTS_BLOCK_ALWAYS     = (ECU_FAULT_TABLE(ECU_ROW_BLOCK) 0) & ECU_FAULTS_DIRECT,
    ECU_FAULTS_BLOCK_START      = ECU_FAULTS_BLOCK_ALWAYS | ECU_FAULTS_BLOCK_LONG,
    ECU_FAULTS_END_DRIVING      = (ECU_FAULT_TABLE(ECU_ROW_END) 0) & ECU_FAULTS_DIRECT,
    ECU_FAULTS_END_IF_LASTS     = (ECU_FAULT_TABLE(ECU_ROW_END_LASTS) 0) & ECU_FAULTS_DIRECT,
};

#define ECU_ROW_CHECK(name, torque, fw, start, driving, kind) \
    _Static_assert((ECU_ACT(kind) != ECU_ACT_HARD) || ((ECU_ACT(torque) == ECU_ACT_CUT) && \
        (ECU_ACT(fw) == ECU_ACT_OPEN) && (ECU_ACT(start) == ECU_ACT_BLOCK) && (ECU_ACT(driving) == ECU_ACT_END)), \
        #name " is HARD, so it does what HARD_FAULT does");
ECU_FAULT_TABLE(ECU_ROW_CHECK)
_Static_assert((ECU_FAULTS_OPEN_LASTS == 0) || (ECU_FAULTS_OPEN_LASTS_START == 0),
               "the faults that have to last share one timer: all LASTS or all LASTS_START");
_Static_assert(ECU_FAULT_COUNT < 31, "one bit for each fault");

#endif
