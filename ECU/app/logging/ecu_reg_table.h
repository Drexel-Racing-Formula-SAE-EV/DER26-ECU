/*
 * ecu_reg_table.h - the ECU's setup registers for logic/faults/reg_check.h.
 * Author: Mahad Faisal* (2026)
 */
#ifndef ECU_REG_TABLE_H
#define ECU_REG_TABLE_H
#include "logic/faults/reg_check.h"

/* From the logger task: it has the lowest priority, so no other task is in the
 * middle of a setup. report() is called for each register that changed. */
void ecu_reg_check_poll(uint32_t now_ms, reg_report_t report);
uint8_t ecu_brownout_code(void);
#endif
