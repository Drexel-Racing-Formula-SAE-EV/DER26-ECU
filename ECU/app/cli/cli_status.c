/**
* @file cli_status.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief Commands for ECU status, CAN, task stacks, the clock, faults and the shutdown circuit.
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include "app/logging/ecu_crash.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include <stdio.h>
#include "board/stm32f767.h"

int get_status(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	snprintf(outline, CLI_LINESZ,
	         "RTD:%u throttle:%d brake:%d hard:%u soft:%u startup:%u hb:%u cm:%u",
	         (unsigned)data->rtd_mode, data->throttle, data->brake,
	         (unsigned)data->hard_fault, (unsigned)data->soft_fault,
	         (unsigned)data->startup_fault, (unsigned)data->task_heartbeat_fault,
	         (unsigned)data->cm200_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "OUT fw_ok:%u mtr_en:%u mtr_on:%u inhibited:%u",
	         (unsigned)data->fw_state, (unsigned)data->cascadia_en,
	         (unsigned)data->cascadia_on, (unsigned)ECU_OUTPUTS_INHIBITED);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "WHY fw_ok: hard:%u imd:%u bms:%u bspd:%u cm200:%u sdc_soft(ams/can >%ums):%u  torque-only: ams_auth:%u apps:%u bse:%u bppc:%u",
	         (unsigned)data->hard_fault, (unsigned)data->imd_fail,
	         (unsigned)data->bms_fail, (unsigned)data->bspd_fail,
	         (unsigned)data->cm200_fault, (unsigned)ECU_SDC_SOFT_FAULT_PERSIST_MS,
	         (unsigned)data->sdc_soft_fault_tripped,
	         (unsigned)(data->ams_fault && ams_health_ok(&data->board.ams)),
	         (unsigned)data->apps_fault, (unsigned)data->bse_fault,
	         (unsigned)data->bppc_fault);
	cli_printline(cli, outline);
	return 0;
}

int get_can_status(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	snprintf(outline, CLI_LINESZ,
	         "CAN fault:%u rx:%u tx:%u hw:%u filters:%u err:0x%08lX",
	         (unsigned)data->canbus_fault, (unsigned)data->canbus_rx_fault,
	         (unsigned)data->canbus_tx_fault, (unsigned)data->canbus_hw_fault,
	         (unsigned)data->board.canbus.filters_configured,
	         (unsigned long)data->can_error_code);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CAN soft_errors(LEC/EWG/ALST/TERR, not faults):%lu  cli_uart_errors:%lu",
	         (unsigned long)data->can_soft_error_count,
	         (unsigned long)data->cli_uart_error_count);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CAN tx_drop:%lu replaced:%lu overruns:%lu recoveries:%lu restarts:%lu cm_ctr:%u",
	         (unsigned long)data->board.canbus.tx_dropped_count,
	         (unsigned long)data->board.canbus.tx_replaced_count,
	         (unsigned long)data->can_rx_overrun_count,
	         (unsigned long)data->can_recovery_count,
	         (unsigned long)data->can_restart_count,
	         (unsigned)data->cm200_rolling_counter);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CAN rx0_ok:%lu rx_fault:%u rx_recoveries:%lu rx1:%lu rx1_overruns:%lu",
	         (unsigned long)data->board.canbus.rx0_accepted_count,
	         (unsigned)data->canbus_rx_fault,
	         (unsigned long)data->can_rx_recovery_count,
	         (unsigned long)data->board.canbus.rx1_frame_count,
	         (unsigned long)data->can_rx1_overrun_count);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CAN rx_ok:%lu ignored:%lu malformed:%lu remote:%lu",
	         (unsigned long)data->board.canbus.rx_accepted_count,
	         (unsigned long)data->board.canbus.rx_ignored_count,
	         (unsigned long)data->board.canbus.rx_malformed_count,
	         (unsigned long)data->board.canbus.rx_remote_count);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CAN isr calls:%lu max:%lu cyc (%lu us) budget_hits:%lu",
	         (unsigned long)data->can_rx_isr_callback_count,
	         (unsigned long)data->can_rx_isr_max_cycles,
	         (unsigned long)stm32f767_cycles_to_us(data->can_rx_isr_max_cycles),
	         (unsigned long)data->can_rx_isr_budget_exhaust_count);
	cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "CAN AMSfb tx:%lu defer:%lu err:%lu period:%ums",
             (unsigned long)data->board.canbus.feedback_tx_count,
             (unsigned long)data->board.canbus.feedback_tx_deferred_count,
             (unsigned long)data->board.canbus.feedback_tx_error_count,
             (unsigned)CANBUS_AMS_FEEDBACK_PERIOD_MS);
    cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "CAN fb_ok:%lu fb_fail:%lu commit_reject:%lu last_reason:%lu tick:%lu",
             (unsigned long)data->board.canbus.feedback_completed,
             (unsigned long)data->board.canbus.feedback_failed,
             (unsigned long)data->board.canbus.commit_rejections,
             (unsigned long)data->board.canbus.last_rejection_reason,
             (unsigned long)data->board.canbus.last_rejection_tick);
    cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "CAN CM wait count:%lu timeout:%lu last:%lu cyc (%lu us) max:%lu cyc (%lu us)",
             (unsigned long)data->board.canbus.tx_wait_count,
             (unsigned long)data->board.canbus.tx_wait_timeout_count,
             (unsigned long)data->board.canbus.tx_wait_last_cycles,
             (unsigned long)stm32f767_cycles_to_us(data->board.canbus.tx_wait_last_cycles),
             (unsigned long)data->board.canbus.tx_wait_max_cycles,
             (unsigned long)stm32f767_cycles_to_us(data->board.canbus.tx_wait_max_cycles));
    cli_printline(cli, outline);
	return 0;
}

static unsigned long task_stack_words(TaskHandle_t task)
{
    return (task == NULL) ? 0u : (unsigned long)uxTaskGetStackHighWaterMark(task);
}

int get_task_status(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	snprintf(outline, CLI_LINESZ,
	         "STACK words err:%lu can:%lu rtd:%lu apps:%lu",
	         task_stack_words(data->error_task),
	         task_stack_words(data->canbus_task),
	         task_stack_words(data->rtd_task),
	         task_stack_words(data->apps_task));
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "STACK words bse:%lu bppc:%lu cool:%lu cli:%lu",
	         task_stack_words(data->bse_task),
	         task_stack_words(data->bppc_task),
	         task_stack_words(data->cool_task),
	         task_stack_words(data->cli_task));
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "STACK words acc:%lu dash:%lu logger:%lu",
	         task_stack_words(data->acc_task),
	         task_stack_words(data->dashboard_task),
	         task_stack_words(data->logger_task));
	cli_printline(cli, outline);
	const uint8_t stopped = data->side_tasks_stopped;
	snprintf(outline, CLI_LINESZ, "STOPPED, used more than 800 ms of a second:%s%s%s%s",
	         ((stopped & (1u << SIDE_TASK_ACC)) != 0u) ? " acc" : "",
	         ((stopped & (1u << SIDE_TASK_DASHBOARD)) != 0u) ? " dash" : "",
	         ((stopped & (1u << SIDE_TASK_LOGGER)) != 0u) ? " logger" : "",
	         (stopped == 0u) ? " none" : "");
	cli_printline(cli, outline);
	return 0;
}

int get_time(int argc, char *argv[])
{
	read_time();
	snprintf(outline, CLI_LINESZ, "RTC: %02d/%02d/%d-%02d:%02d:%02d",
			data->datetime.month,
			data->datetime.day,
			data->datetime.year,
			data->datetime.hour,
			data->datetime.minute,
			data->datetime.second);
	cli_printline(cli, outline);
	return 0;
}

static bool cli_datetime_fields_valid(int month, int day, int year,
                                      int hour, int minute, int second)
{
    static const uint8_t days_per_month[12] =
    {
        31u, 28u, 31u, 30u, 31u, 30u,
        31u, 31u, 30u, 31u, 30u, 31u
    };
    int max_day;

    if((year < 0) || (year > 99) ||
       (month < 1) || (month > 12) ||
       (hour < 0) || (hour > 23) ||
       (minute < 0) || (minute > 59) ||
       (second < 0) || (second > 59))
    {
        return false;
    }

    max_day = (int)days_per_month[month - 1];
    /* STM32 RTC year 00-99 is used as 2000-2099 by this firmware. */
    if((month == 2) && ((year % 4) == 0))
    {
        max_day = 29;
    }

    return (day >= 1) && (day <= max_day);
}

int set_time(int argc, char *argv[])
{
	int month, day, year, hour, minute, second;

	if(argc != 2)
	{
		cli_printline(cli, "ERROR: stime takes 1 argument");
		cli_printline(cli, "usage: 'stime 1/2/24-17:38:50' for Jan. 2, 2024 at 5:38:50PM");
		return 1;
	}
	if(!cli_parse_datetime(argv[1], &month, &day, &year, &hour, &minute, &second)){
		cli_printline(cli, "ERROR: set time format not readable");
		cli_printline(cli, "usage: 'stime 1/2/24-17:38:50' for Jan. 2, 2024 at 5:38:50PM");
		return 1;
	}

    if(!cli_datetime_fields_valid(month, day, year, hour, minute, second))
    {
        cli_printline(cli, "ERROR: RTC fields are outside valid ranges");
        return 1;
    }

	data->datetime.month = (uint16_t)month;
	data->datetime.day = (uint16_t)day;
	data->datetime.year = (uint16_t)year;
	data->datetime.hour = (uint16_t)hour;
	data->datetime.minute = (uint16_t)minute;
	data->datetime.second = (uint16_t)second;
	if(write_time() != HAL_OK)
    {
        cli_printline(cli, "ERROR: RTC write failed");
        return 1;
    }

	snprintf(outline, CLI_LINESZ, "Set RTC: %02d/%02d/%d-%02d:%02d:%02d",
			data->datetime.month,
			data->datetime.day,
			data->datetime.year,
			data->datetime.hour,
			data->datetime.minute,
			data->datetime.second
			);
	cli_printline(cli, outline);

	return 0;
}

int get_faults(int argc, char *argv[])
{
	cli_printline(cli, "System faults:");
	snprintf(outline, CLI_LINESZ, "hard:   %d", data->hard_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  apps:    %d", data->apps_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  bse:     %d", data->bse_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  coolant: %d", data->coolant_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "soft:   %d", data->soft_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  bppc:    %d", data->bppc_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  acc:     %d", data->acc_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  cli:     %d", data->cli_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  canbus:  %d", data->canbus_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "    rx:    %d", data->canbus_rx_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "    tx:    %d", data->canbus_tx_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  cm200:   %d", data->cm200_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  dash:    %d", data->dashboard_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  mq:      %d", data->mq_fault);
	cli_printline(cli, outline);
	return 0;
}

/* Tools/logs/read_crash.py turns pc and lr into a file and line. */
int crash(int argc, char *argv[])
{
	crash_record_t record;
	crash_calls_t calls;
	uint32_t shown = 0u;
	bool is_new;
	(void)argc;
	(void)argv;
	while((shown < CRASH_LOG_SHOWN) && crash_log_read(crash_flash(), shown, &record))
	{
		ecu_crash_text(&record, outline, CLI_LINESZ);
		cli_printline(cli, outline);
		if(crash_calls_read(crash_flash(), record.sequence, &calls))
		{
			ecu_crash_calls_text(&calls, outline, CLI_LINESZ);
			cli_printline(cli, outline);
		}
		shown++;
	}
	/* A build without the bootloader keeps only the last one, until power-off. */
	if((shown == 0u) && ecu_crash_last(&record, &is_new))
	{
		ecu_crash_text(&record, outline, CLI_LINESZ);
		cli_printline(cli, outline);
		if(ecu_crash_last_calls(&calls))
		{
			ecu_crash_calls_text(&calls, outline, CLI_LINESZ);
			cli_printline(cli, outline);
		}
		shown++;
	}
	if(shown == 0u) cli_printline(cli, "no crash saved");
	return 0;
}

int sd(int argc, char *argv[])
{
	int ret = 0;
	snprintf(outline, CLI_LINESZ, "bms fail:  %d", data->bms_fail);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "imd fail:  %d", data->imd_fail);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "bspd fail: %d", data->bspd_fail);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "bspd raw OK: %d", data->bspd_ok_raw);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "fw fail:   %d", !data->fw_state);
	ret |= cli_printline(cli, outline);
	return ret;
}
