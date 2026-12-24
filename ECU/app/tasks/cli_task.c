/**
* @file cli_task.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/update/ecu_ams_flash.h"
#include "shared/boot/dfu_shared.h"
#include "app/update/ecu_ams_link.h"
#include "app/update/ecu_dfu.h"
#include "app/tasks/cli_task.h"
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include "drivers/storage/sdcard_service.h"
#include "app/logging/ecu_data_logger.h"
#include "board/stm32f767.h"

/**
* @brief Actual CLI task function
*
* @param arg App_data struct pointer converted to void pointer
*/
void cli_task_fn(void *arg);

static StaticTask_t cli_task_tcb;
static StackType_t cli_task_stack[ECU_STACK_CLI_WORDS];
static TaskHandle_t cli_task_handle = NULL;
int cli_handle_cmd(int argc, char *argv[]);
void cmd_not_found(int argc, char *argv[]);

int help(int argc, char *argv[]);
int id(int argc, char *argv[]);
int get_throttle(int argc, char *argv[]);
int get_brakelight(int argc, char *argv[]);
int apps_cmd(int argc, char *argv[]);
int rtd_cmd(int argc, char *argv[]);
int char_cmd(int argc, char *argv[]);
int get_brake(int argc, char *argv[]);
int get_time(int argc, char *argv[]);
int set_time(int argc, char *argv[]);
int get_faults(int argc, char *argv[]);
int get_status(int argc, char *argv[]);
int get_ams_status(int argc, char *argv[]);
int get_can_status(int argc, char *argv[]);
int get_cm200_status(int argc, char *argv[]);
int get_task_status(int argc, char *argv[]);
int get_bspd_status(int argc, char *argv[]);
int get_power_status(int argc, char *argv[]);
int cool_cmd(int argc, char *argv[]);
int ssa(int argc, char *argv[]);
int sd(int argc, char *argv[]);
int sdcard(int argc, char *argv[]);
int log_cmd(int argc, char *argv[]);
int dfu_cmd(int argc, char *argv[]);

static bool s_ams_session; /* every line typed goes to the AMS until `exit` */

static bool cli_parse_int_range(const char *arg, int min_value, int max_value, int *value_out)
{
    char *end = NULL;
    long parsed;

    if((arg == NULL) || (value_out == NULL) || (min_value > max_value))
    {
        return false;
    }

    errno = 0;
    parsed = strtol(arg, &end, 10);
    if((errno == ERANGE) || (end == arg) || (end == NULL) || (*end != '\0') ||
       (parsed < (long)min_value) || (parsed > (long)max_value))
    {
        return false;
    }

    *value_out = (int)parsed;
    return true;
}

static bool cli_parse_u32(const char *arg, int base, uint32_t *value_out)
{
    char *end = NULL;
    unsigned long parsed;

    if((arg == NULL) || (value_out == NULL) || (*arg == '\0') || (*arg == '-'))
    {
        return false;
    }

    errno = 0;
    parsed = strtoul(arg, &end, base);
    if((errno == ERANGE) || (end == arg) || (end == NULL) || (*end != '\0') ||
       (parsed > (unsigned long)UINT32_MAX))
    {
        return false;
    }

    *value_out = (uint32_t)parsed;
    return true;
}

static bool cli_parse_datetime(const char *arg, int *month, int *day, int *year,
                               int *hour, int *minute, int *second)
{
    const int min_values[6] = {1, 1, 0, 0, 0, 0};
    const int max_values[6] = {12, 31, 99, 23, 59, 59};
    const char delimiters[6] = {'/', '/', '-', ':', ':', '\0'};
    int *outputs[6] = {month, day, year, hour, minute, second};
    const char *cursor = arg;

    if(arg == NULL)
    {
        return false;
    }

    for(size_t i = 0u; i < 6u; i++)
    {
        char *end = NULL;
        long parsed;

        if(outputs[i] == NULL)
        {
            return false;
        }

        errno = 0;
        parsed = strtol(cursor, &end, 10);
        if((errno == ERANGE) || (end == cursor) || (end == NULL) ||
           (parsed < (long)min_values[i]) || (parsed > (long)max_values[i]) ||
           (*end != delimiters[i]))
        {
            return false;
        }

        *outputs[i] = (int)parsed;
        if(delimiters[i] != '\0')
        {
            cursor = end + 1;
            if(*cursor == '\0')
            {
                return false;
            }
        }
    }

    return true;
}

char outline[CLI_LINESZ];
app_data_t *data;
cli_t *cli;
command_t cmds[] =
{
	{"help", &help, "print help menu"},
	{"id", &id, "identifies system"},
	{"ver", &id, "firmware version, build profile, and output lock"},
	{"status", &get_status, "critical ECU state and output summary"},
	{"ams", &get_ams_status, "AMS status: ams [why|fw|cli [command]|image|flash|rescue|rollback]"},
	{"dfu", &dfu_cmd, "ECU update over USB (Tools/flash/derflash.py): dfu [id]"},
	{"can", &get_can_status, "CAN error and CM200 counter status"},
	{"cm200", &get_cm200_status, "CM200 broadcasts, freshness, faults, and command integrity. cm200 echo: torque echo mismatches"},
	{"tasks", &get_task_status, "task stack high-water marks in words"},
	{"bspd", &get_bspd_status, "BSPD raw-OK and decoded fault status"},
	{"power", &get_power_status, "torque clamp, current model, and residual-monitor status"},
	{"cool", &cool_cmd, "cooling status; pump auto|max|min|0..100 (bench override)"},
	{"throttle", &get_throttle, "get the throttle percentage"},
	{"apps", &apps_cmd, "APPS + BSE raw counts/volts, cal ranges, sweep min/max; apps reset"},
	{"rtd", &rtd_cmd, "RTD state, inputs and what is blocking ready-to-drive"},
	{"char", &char_cmd, "wheels-up characterization limiter status"},
	{"brakelight", &get_brakelight, "get the brake light status"},
	{"brake", &get_brake, "get the brake percentage"},
	{"gtime", &get_time, "get the RTC"},
	{"stime", &set_time, "set the RTC. format: '1/2/24-17:38:50' for Jan. 2, 2024 at 5:38:50PM"},
	{"fault", &get_faults, "gets the faults of the system"},
	{"ssa", &ssa, "set the SSA light duty cycle"},
	{"sd", &sd, "print the shutdown circuit states"},
	{"sdcard", &sdcard, "SD card: status|init|mount|write|read|soak N|unmount"},
	{"log", &log_cmd, "logger: status|start|stop|flush|new|rate N|raw on|off|mark N"}
};

TaskHandle_t cli_task_start(app_data_t *app_data)
{
    if(app_data == NULL)
    {
        return NULL;
    }

    if(cli_task_handle == NULL)
    {
        cli_task_handle = xTaskCreateStatic(cli_task_fn,
            "CLI task", ECU_STACK_CLI_WORDS, (void *)app_data, CLI_PRIO,
            cli_task_stack, &cli_task_tcb);
    }
    return cli_task_handle;
}

void cli_task_fn(void *arg)
{
    data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    cli = &data->board.cli;
    uint32_t entry;
    char buf[CLI_LINESZ] = {0};
    char *tokens[MAXTOKS];
    int n;
    int ret = 0;
    size_t len;
	
	cli_printline(cli, "~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~");
	cli_printline(cli, "Type 'help' for list of commands");

	for(;;)
	{
		entry = osKernelGetTickCount();
		if(cli->msg_pending == true)
		{
			taskENTER_CRITICAL();
			len = strnlen(cli->line, CLI_LINESZ - 1);
			memcpy(buf, cli->line, len + 1);
			memset(cli->line, 0, len + 1);
			cli->msg_pending = false;
			taskEXIT_CRITICAL();
			buf[len] = '\0';
			if(s_ams_session)
			{
				if(!strcmp(buf, "exit"))
				{
					s_ams_session = false;
					cli_printline(cli, "Back on the ECU CLI.");
				}
				else
				{
					(void)ecu_ams_cli(cli, buf);
				}
				cli->msg_proc++;
				osDelayUntil(entry + (1000 / CLI_FREQ));
				continue;
			}
			n = tokenize(buf, tokens, MAXTOKS, " \t");
			ret = cli_handle_cmd(n, tokens);
			data->cli_fault = ret;
			cli->msg_proc++;
		}
		osDelayUntil(entry + (1000 / CLI_FREQ));
	}
}

int cli_handle_cmd(int argc, char *argv[])
{
	int i;
	int ret = 0;
	bool cmd_found = false;
	int num_cmds = sizeof(cmds) / sizeof(command_t);

	if((argc <= 0) || (argv == NULL) || (argv[0] == NULL))
	{
		return 0;
	}

	for(i = 0; i < num_cmds; i++)
	{
		if(!strncmp(cmds[i].name, argv[0], CLI_LINESZ))
		{
			ret = cmds[i].func(argc, argv);
			cli->msg_valid++;
			cmd_found = true;
			break;
		}
	}
	if(!cmd_found) cmd_not_found(argc, argv);
	cli->ret = ret;
	return ret;
}

void cmd_not_found(int argc, char *argv[])
{
	snprintf(outline, CLI_LINESZ, "Command not found: \'%s\'", argv[0]);
	cli_printline(cli, outline);
	cli_printline(cli, "Type 'help' for list of commands");
}

int help(int argc, char *argv[])
{
	int num_cmds;
	int i;

	cli_printline(cli, "---------- Help Menu ----------");
	num_cmds = sizeof(cmds) / sizeof(command_t);
	for(i = 0; i < num_cmds; i++)
	{
		snprintf(outline, CLI_LINESZ, "%s - %s", cmds[i].name, cmds[i].desc);
		cli_printline(cli, outline);
	}
	return 0;
}

int id(int argc, char *argv[])
{
    snprintf(outline, CLI_LINESZ, "DER ECU FW V%d.%d.%d", VER_MAJOR, VER_MINOR, VER_BUG);
	cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "CAN contract:%s bitrate:%uk SJW:2TQ",
             DER26_CAN_CONTRACT_NAME, (unsigned)DER26_CAN_BITRATE_KBPS);
    cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "profile:%s inhibited:%u bspd_3v3:%u cm200_contract:%u",
	         ECU_BUILD_PROFILE_NAME,
	         (unsigned)ECU_OUTPUTS_INHIBITED,
	         (unsigned)ECU_BSPD_INTERFACE_3V3_VALIDATED,
	         (unsigned)ECU_CM200_CAN_CONTRACT_VALIDATED);
	cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "AMS topology:%u segments %u cells %u temps",
             (unsigned)NSEGS, (unsigned)AMS_TOTAL_CELL_COUNT,
             (unsigned)AMS_TOTAL_TEMP_COUNT);
    cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "source:%s cfg:0x%08lX logger:%s build:%s %s",
	         ECU_BUILD_SOURCE_REVISION,
	         (unsigned long)ECU_BUILD_CONFIG_FINGERPRINT,
	         ECU_CAN_LOGGER_SCHEMA_REVISION, __DATE__, __TIME__);
	cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "ams_clamp_impl:%u ams_clamp_valid:%u",
             (unsigned)ECU_AMS_POWER_CLAMP_IMPLEMENTED,
             (unsigned)ECU_AMS_POWER_CLAMP_VALIDATED);
    cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "reset_cause:0x%08lX watchdog:%u",
	         (unsigned long)data->reset_cause, (unsigned)ECU_ENABLE_IWDG);
	cli_printline(cli, outline);
	return 0;
}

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

/* ---- `ams why`: decode existing AMS frames into a BMS_OK readiness list ----
 * Mirrors the AMS START->DISCHARGE / BMS_OK checks (error_task.c) as far as
 * the AMS publishes them. Observability only. */
static const char *const ams_why_state_names[] = {
	"NULL", "START", "CHARGE", "DISCHARGE", "BALANCE", "ERROR"};
static const char *const ams_why_vreason[] = {
	"none", "not_ready", "partial_scan", "stale_scan", "pec_failure",
	"open_wire", "implausible_cell", "ov_warning", "charge_stop", "ov_hard",
	"ov_severe", "uv_warning", "uv_soft", "uv_hard", "uv_severe",
	"hw_status_disagree", "hw_status_warning", "uv_hard_pending"};
static const char *const ams_why_treason[] = {
	"none", "not_ready", "partial_scan", "stale_scan", "invalid_sensor",
	"open_sensor", "short_sensor", "implausible_jump", "rate_rise_warning",
	"cold_charge_stop", "hot_charge_stop", "hot_warning", "hot_fan_max",
	"hot_hard", "hot_severe", "cold_warning"};
static const char *const ams_why_ireason[] = {
	"none", "sensor_not_ready", "sensor_adc_read", "sensor_implausible",
	"sensor_saturation", "sensor_channel_mismatch", "discharge_warning",
	"discharge_overcurrent", "discharge_fast_oc", "discharge_extreme",
	"charge_warning", "charge_overcurrent", "charge_fast_oc", "charge_extreme",
	"regen_warning", "regen_overcurrent", "regen_fast_oc", "regen_extreme",
	"regen_unexpected", "precharge_warning", "precharge_overcurrent",
	"precharge_fast_oc"};
#define AMS_WHY_NAME(tab, v) \
	(((unsigned)(v) < (sizeof(tab) / sizeof((tab)[0]))) ? (tab)[(v)] : "?")
#define AMS_WHY_BIT(v, n) ((((unsigned)(v)) >> (n)) & 1u)

static unsigned ams_why_blockers;

static void ams_why_line(bool ok, const char *label, const char *detail)
{
	snprintf(outline, CLI_LINESZ, "  [%s] %-12s %s", ok ? " OK " : "FAIL",
	         label, detail);
	cli_printline(cli, outline);
	if(!ok) ams_why_blockers++;
}

static int ams_why(const ams_t *a)
{
	char d[96];
	const uint32_t now = HAL_GetTick();
	const uint32_t age = (uint32_t)(now - a->diag_hb_rx_tick);
	ams_why_blockers = 0u;

	if((a->diag_seen_mask & 0x01u) == 0u)
	{
		cli_printline(cli, "AMS why: no AMS heartbeat (0x690) received yet");
		cli_printline(cli, "  check AMS power, CAN wiring/termination, 1 Mbit/s on both");
		ecu_ams_fw_print(cli);
		return 0;
	}
	snprintf(outline, CLI_LINESZ,
	         "AMS why: state:%s BMS_OK:%u inhibit:%u diag_age:%lums frames:%02X",
	         AMS_WHY_NAME(ams_why_state_names, a->diag_state),
	         AMS_WHY_BIT(a->diag_hb_flags, 0), AMS_WHY_BIT(a->diag_hb_flags, 7),
	         (unsigned long)age, (unsigned)a->diag_seen_mask);
	cli_printline(cli, outline);

	ams_why_line(age <= 2000u, "diag fresh",
	             (age <= 2000u) ? "AMS logger stream live" :
	             "AMS logger stale >2 s: values below are old");

	snprintf(d, sizeof(d), "valid:%u reason:%s latched:%s cells:%u/%u c_only:%u s_red_fault:%u",
	         AMS_WHY_BIT(a->diag_valid_flags, 0),
	         AMS_WHY_NAME(ams_why_vreason, a->diag_reasons[0]),
	         AMS_WHY_NAME(ams_why_vreason, a->diag_reasons[1]),
	         (unsigned)a->usable_cell_count, (unsigned)AMS_TOTAL_CELL_COUNT,
	         AMS_WHY_BIT(a->diag_adbms_state, 6), AMS_WHY_BIT(a->diag_adbms_state, 7));
	ams_why_line(AMS_WHY_BIT(a->diag_valid_flags, 0) &&
	             (a->diag_reasons[0] == 0u) &&
	             (a->usable_cell_count == AMS_TOTAL_CELL_COUNT),
	             "voltage", d);

	snprintf(d, sizeof(d), "valid:%u reason:%s pending:%s latched:%s temps:%u/%u",
	         AMS_WHY_BIT(a->diag_valid_flags, 2),
	         AMS_WHY_NAME(ams_why_treason, a->diag_reasons[2]),
	         AMS_WHY_NAME(ams_why_treason, a->diag_reasons[3]),
	         AMS_WHY_NAME(ams_why_treason, a->diag_reasons[4]),
	         (unsigned)a->usable_temp_count, (unsigned)AMS_TOTAL_TEMP_COUNT);
	ams_why_line(AMS_WHY_BIT(a->diag_valid_flags, 2) &&
	             (a->diag_reasons[2] == 0u) &&
	             (a->usable_temp_count == AMS_TOTAL_TEMP_COUNT),
	             "temperature", d);

	snprintf(d, sizeof(d), "valid:%u sensor_fault:%u fault:%u reason:%s latched:%s",
	         AMS_WHY_BIT(a->diag_valid_flags, 1),
	         AMS_WHY_BIT(a->diag_current_flags, 1),
	         AMS_WHY_BIT(a->diag_current_flags, 0),
	         AMS_WHY_NAME(ams_why_ireason, a->diag_reasons[5]),
	         AMS_WHY_NAME(ams_why_ireason, a->diag_reasons[6]));
	ams_why_line(AMS_WHY_BIT(a->diag_valid_flags, 1) &&
	             !AMS_WHY_BIT(a->diag_current_flags, 0) &&
	             !AMS_WHY_BIT(a->diag_current_flags, 5),
	             "current", d);

	/* 0x68B quality: 2/3 = calibrated. In the 60S wheels-up AMS the DHAB
	 * record must be applied before START can be left. */
	snprintf(d, sizeof(d), "quality:%u (%s)%s", (unsigned)a->current_quality,
	         (a->current_quality >= 2u) ? "record applied" : "NOT calibrated",
	         (a->current_quality >= 2u) ? "" :
	         " -> live DHAB zero vs record offsets? check AMS_DHAB_CAL_*");
	ams_why_line(a->current_diag_valid && (a->current_quality >= 2u),
	             "DHAB cal", d);

	snprintf(d, sizeof(d), "diag:%u config:%u status:%u open_wire:%u smb_ready:%u",
	         AMS_WHY_BIT(a->diag_adbms_flags, 0), AMS_WHY_BIT(a->diag_adbms_flags, 1),
	         AMS_WHY_BIT(a->diag_adbms_flags, 2), AMS_WHY_BIT(a->diag_adbms_flags, 3),
	         AMS_WHY_BIT(a->diag_adbms_state, 4));
	ams_why_line(!AMS_WHY_BIT(a->diag_adbms_flags, 0) &&
	             AMS_WHY_BIT(a->diag_adbms_state, 4), "ADBMS", d);

	ams_why_line(AMS_WHY_BIT(a->diag_hb_flags, 2), "IMD",
	             AMS_WHY_BIT(a->diag_hb_flags, 2) ? "IMD OK" : "IMD not OK/invalid");

	snprintf(d, sizeof(d), "hard:%u fuse:%u charger:%u task_hb:%u panic:%u",
	         AMS_WHY_BIT(a->diag_hb_flags, 3), AMS_WHY_BIT(a->diag_current_flags, 6),
	         AMS_WHY_BIT(a->diag_hb_flags, 5), AMS_WHY_BIT(a->diag_safety_flags, 5),
	         AMS_WHY_BIT(a->diag_safety_flags, 0));
	ams_why_line(!AMS_WHY_BIT(a->diag_hb_flags, 3) &&
	             !AMS_WHY_BIT(a->diag_current_flags, 6) &&
	             !AMS_WHY_BIT(a->diag_hb_flags, 5) &&
	             !AMS_WHY_BIT(a->diag_safety_flags, 5) &&
	             !AMS_WHY_BIT(a->diag_safety_flags, 0), "hard faults", d);

	ams_why_line(AMS_WHY_BIT(a->diag_watchdog_flags, 1), "watchdog",
	             AMS_WHY_BIT(a->diag_watchdog_flags, 1) ? "IWDG started" :
	             "IWDG not started (BMS_OK held low)");

	snprintf(d, sizeof(d), "AMS can_fault:%u logger_hb:%u (soft faults block ECU torque)",
	         AMS_WHY_BIT(a->diag_hb_flags, 6), AMS_WHY_BIT(a->diag_safety_flags, 6));
	ams_why_line(!AMS_WHY_BIT(a->diag_hb_flags, 4), "soft faults", d);

	{
		const float dcl = a->power_authority.discharge.current_limit_a;
		const int dcl_d = (dcl > 0.0f) ? (int)(dcl * 10.0f + 0.5f) : 0;
		snprintf(d, sizeof(d), "valid:%u discharge_auth:%u DCL:%d.%dA flags:%02X",
		         (unsigned)a->power_authority_valid,
		         (unsigned)a->power_authority.discharge.authorized,
		         dcl_d / 10, dcl_d % 10,
		         (unsigned)a->power_authority.discharge.flags);
	}
	ams_why_line(a->power_authority_valid &&
	             a->power_authority.discharge.authorized &&
	             (a->power_authority.discharge.current_limit_a > 0.0f),
	             "SoP / DCL", d);
	{
		static const char *const sop_names[29] = {
			"meas_invalid","estimator_invalid","current_uncal","current_polarity",
			"meas_stale","incomplete_topology","model_domain","soh_cap_prior",
			"soh_res_prior","current_uncertainty","ambient_proxy","balance_recovery",
			"discharge_inhibited","regen_inhibited","charge_inhibited","configuration",
			"numeric","zero_current_infeasible","slewed","fuse_shadow",
			"fuse_derated","mission_derated","mission_fallback","limp_home",
			"recovery_voltage","recovery_thermal","recovery_soc_hold",
			"recovery_current_path","estimator_unacquired"};
		if(a->diag_sop_seen & 0x01u)
		{
			snprintf(outline, CLI_LINESZ, "  SoP reason:0x%08lX", (unsigned long)a->diag_sop_reason);
			cli_printline(cli, outline);
			for(unsigned b = 0u; b < 29u; b++)
			{
				if(a->diag_sop_reason & (1UL << b))
				{
					snprintf(outline, CLI_LINESZ, "    - %s", sop_names[b]);
					cli_printline(cli, outline);
				}
			}
		}
		else
		{
			cli_printline(cli, "  SoP reason: 0x6C0 not received yet");
		}
		if(a->diag_sop_seen & 0x06u)
		{
			snprintf(outline, CLI_LINESZ,
			         "  fuse valid:%u auth:%u exhausted:%u util:%u.%04u reason:0x%04X",
			         (unsigned)(a->diag_fuse_flags & 1u), (unsigned)((a->diag_fuse_flags >> 1) & 1u),
			         (unsigned)((a->diag_fuse_flags >> 2) & 1u),
			         (unsigned)(a->diag_fuse_util / 10000u), (unsigned)(a->diag_fuse_util % 10000u),
			         (unsigned)a->diag_fuse_reason);
			cli_printline(cli, outline);
		}
	}

	ecu_ams_fw_print(cli);
	if(ams_why_blockers == 0u)
	{
		cli_printline(cli, AMS_WHY_BIT(a->diag_hb_flags, 0) ?
		              "AMS why: nothing blocking; BMS_OK is high" :
		              "AMS why: all published checks OK but BMS_OK low -> unpublished check "
		              "(balance-off verify, current mode, CAN authority, transition); wait 1 s");
	}
	else
	{
		snprintf(outline, CLI_LINESZ, "AMS why: %u item(s) FAIL above",
		         ams_why_blockers);
		cli_printline(cli, outline);
	}
	return 0;
}

int dfu_cmd(int argc, char *argv[])
{
	return ecu_dfu_cmd(data, argc, argv);
}

/* 0x6C1: information only, segments and cells count from 0. */
static void ams_cell_info_print(const ams_t *ams)
{
	const uint32_t now = HAL_GetTick();
	const ams_cell_info_t info = ams_cell_info(ams, now);

	if(ams->cell_info_rx_count == 0u)
	{
		cli_printline(cli, "AMS cells: not sent by this AMS firmware");
		return;
	}
	if((uint32_t)(now - ams->last_cell_info_rx_tick) > AMS_CELL_INFO_TIMEOUT_MS)
	{
		snprintf(outline, CLI_LINESZ, "AMS cells: not known, last frame %lu ms ago",
		         (unsigned long)(now - ams->last_cell_info_rx_tick));
		cli_printline(cli, outline);
		return;
	}

	if(info.weak_charge_0p1pct < 0)
	{
		cli_printline(cli, "AMS weakest cell: not known yet");
	}
	else
	{
		snprintf(outline, CLI_LINESZ, "AMS weakest cell:%d.%d%% seg:%d cell:%d%s",
		         info.weak_charge_0p1pct / 10, info.weak_charge_0p1pct % 10,
		         info.weak_segment, info.weak_cell,
		         (info.weak_held == 1) ? " (from the last rest)" : "");
		cli_printline(cli, outline);
	}

	if(info.parallel_warning == 1)
	{
		snprintf(outline, CLI_LINESZ, "AMS parallel connection: WARNING seg:%d cell:%d",
		         info.parallel_segment, info.parallel_cell);
		cli_printline(cli, outline);
	}
	else
	{
		cli_printline(cli, (info.parallel_warning == 0) ?
		              "AMS parallel connection: no warning" :
		              "AMS parallel connection: not known yet");
	}

	if(info.chip_resets < 0)
	{
		cli_printline(cli, "AMS cell chips: not known yet");
	}
	else
	{
		snprintf(outline, CLI_LINESZ, "AMS cell chips: resets:%d chain restarts:%d",
		         info.chip_resets, info.chain_restarts);
		cli_printline(cli, outline);
	}
}

int get_ams_status(int argc, char *argv[])
{
	ams_t snap;
	taskENTER_CRITICAL();
	memcpy(&snap, &data->board.ams, sizeof(snap));
	taskEXIT_CRITICAL();
	if((argc == 2) && !strcmp(argv[1], "why"))
	{
		return ams_why(&snap);
	}
	if((argc == 2) && !strcmp(argv[1], "image"))
	{
		return ecu_ams_image_print(cli);
	}
	if((argc >= 2) && !strcmp(argv[1], "flash"))
	{
		if(!ecu_ams_flash_agreed(cli, (argc == 3) && !strcmp(argv[2], "yes")))
		{
			return 0;
		}
		return ecu_ams_flash(data, ECU_AMS_FLASH_STORED);
	}
	if((argc == 2) && !strcmp(argv[1], "rescue"))
	{
		return ecu_ams_flash(data, ECU_AMS_FLASH_RESCUE);
	}
	if((argc == 2) && !strcmp(argv[1], "rollback"))
	{
		return ecu_ams_flash(data, ECU_AMS_FLASH_ROLLBACK);
	}
	if((argc == 2) && !strcmp(argv[1], "usb"))
	{
		return ecu_ams_flash(data, ECU_AMS_FLASH_USB);
	}
	if((argc == 2) && !strcmp(argv[1], "fw"))
	{
		ecu_ams_fw_print(cli);
		return 0;
	}
	if((argc >= 2) && !strcmp(argv[1], "cli"))
	{
		static char line[CLI_LINESZ];
		size_t used = 0u;
		if(argc == 2)
		{
			s_ams_session = true;
			cli_printline(cli, "Now talking to the AMS. Type `exit` to come back.");
			return 0;
		}
		line[0] = '\0';
		for(int i = 2; i < argc; i++)
		{
			used += (size_t)snprintf(&line[used], sizeof(line) - used, "%s%s",
			                         (i == 2) ? "" : " ", argv[i]);
			if(used >= sizeof(line)) return 1;
		}
		return ecu_ams_cli(cli, line);
	}
	(void)argv;

	snprintf(outline, CLI_LINESZ,
	         "AMS allow:%u stale:%u S/E/T:%u/%u/%u seq:%u seqfault:%u",
	         (unsigned)ams_allows_torque(&snap), (unsigned)snap.stale,
	         (unsigned)snap.compact_status_valid,
	         (unsigned)snap.compact_electrical_valid,
	         (unsigned)snap.compact_thermal_valid,
	         (unsigned)snap.compact_sequence,
	         (unsigned)snap.compact_sequence_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "AMS bms_ok:%u inhibit:%u flags:%02X/%02X thermal:%02X",
	         (unsigned)snap.bms_ok, (unsigned)snap.bms_inhibited,
	         (unsigned)snap.compact_status_flags,
	         (unsigned)snap.compact_fault_flags,
	         (unsigned)snap.thermal_flags);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "AMS V:%u.%uV I:%d.%uA cell:%u..%umV temp:%d..%d dC",
	         (unsigned)(snap.pack_voltage_0p1v / 10u),
	         (unsigned)(snap.pack_voltage_0p1v % 10u),
	         (int)(snap.pack_current_0p1a / 10),
	         (unsigned)((snap.pack_current_0p1a < 0 ? -snap.pack_current_0p1a : snap.pack_current_0p1a) % 10),
	         (unsigned)snap.min_cell_mv, (unsigned)snap.max_cell_mv,
	         (int)snap.min_temp_0p1c, (int)snap.max_temp_0p1c);
	cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "AMS detail complete:%u snap_gap:%lu incomplete:%lu phase_gap:%lu cell_gap:%lu temp_gap:%lu",
             (unsigned)snap.logger_snapshot_complete,
             (unsigned long)snap.logger_snapshot_gap_count,
             (unsigned long)snap.logger_incomplete_snapshot_count,
             (unsigned long)snap.logger_phase_gap_count,
             (unsigned long)snap.logger_cell_fragment_gap_count,
             (unsigned long)snap.logger_temp_fragment_gap_count);
    cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "AMS detail dup:%lu ooo:%lu src deadline:%u supersede:%u recover_drop:%u flags:0x%02X",
             (unsigned long)snap.logger_duplicate_fragment_count,
             (unsigned long)snap.logger_out_of_order_count,
             (unsigned)snap.tx_sched_protected_deadline_miss,
             (unsigned)snap.tx_sched_detail_superseded,
             (unsigned)snap.tx_sched_detail_recovery_discard,
             (unsigned)snap.tx_sched_flags);
    cli_printline(cli, outline);
	ams_cell_info_print(&snap);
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

int get_cm200_status(int argc, char *argv[])
{
	cm200_t snap;
	ams_t ams_snap;

	taskENTER_CRITICAL();
	memcpy(&snap, &data->board.cm200, sizeof(snap));
	taskEXIT_CRITICAL();
	if((argc > 1) && (strcmp(argv[1], "echo") == 0))
	{
		const uint32_t total = snap.torque_echo_mismatch_total;
		snprintf(outline, CLI_LINESZ, "CM echo mismatches:%lu warning:%u (0.1 Nm, oldest first)",
		         (unsigned long)total, (unsigned)snap.torque_echo_warning);
		cli_printline(cli, outline);
		for(uint32_t i = (total > CM200_ECHO_LOG_LEN) ? (total - CM200_ECHO_LOG_LEN) : 0u; i < total; i++)
		{
			const cm200_echo_sample_t *e = &snap.echo_log[i % CM200_ECHO_LOG_LEN];
			snprintf(outline, CLI_LINESZ, "  %lums echo:%d last:%d prev:%d pending:%d fb:%d",
			         (unsigned long)e->ms, (int)e->echo_0p1nm, (int)e->last_0p1nm,
			         (int)e->previous_0p1nm, (int)e->pending_0p1nm, (int)e->feedback_0p1nm);
			cli_printline(cli, outline);
		}
		return 0;
	}

	taskENTER_CRITICAL();
	memcpy(&ams_snap, &data->board.ams, sizeof(ams_snap));
	taskEXIT_CRITICAL();

	snprintf(outline, CLI_LINESZ,
	         "CM feedback:%u torque_ready:%u fault:%u seen:%u latch S/R:%u/%u",
	         (unsigned)cm200_feedback_healthy(&snap),
	         (unsigned)cm200_allows_torque(&snap),
	         (unsigned)data->cm200_fault,
	         (unsigned)data->cm200_feedback_seen,
	         (unsigned)data->cm200_startup_timeout,
	         (unsigned)data->cm200_runtime_fault_latched);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM fresh A5/A7/AA/AB/AC/B1:%u/%u/%u/%u/%u/%u",
	         (unsigned)!snap.frame[CM200_FRAME_MOTOR_POSITION].stale,
	         (unsigned)!snap.frame[CM200_FRAME_VOLTAGE].stale,
	         (unsigned)!snap.frame[CM200_FRAME_INTERNAL_STATES].stale,
	         (unsigned)!snap.frame[CM200_FRAME_FAULTS].stale,
	         (unsigned)!snap.frame[CM200_FRAME_TORQUE_TIMER].stale,
	         (unsigned)!snap.frame[CM200_FRAME_TORQUE_CAPABILITY].stale);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM bus:%ddV AMS:%udV delta:%ddV check:%u mismatch:%u",
	         (int)snap.dc_bus_voltage_0p1v,
	         (unsigned)ams_snap.pack_voltage_0p1v,
	         (int)data->ams_cm200_voltage_delta_0p1v,
	         (unsigned)data->ams_cm200_voltage_crosscheck_valid,
	         (unsigned)data->ams_cm200_voltage_mismatch);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM speed:%drpm torque cmd/fb/cap:%d/%d/%d dNm",
	         (int)snap.motor_speed_rpm,
	         (int)snap.commanded_torque_0p1nm,
	         (int)snap.torque_feedback_0p1nm,
	         (int)snap.motor_torque_available_0p1nm);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM VSM:%u INV:%u CAN:%u torque_mode:%u lockout:%u enabled:%u",
	         (unsigned)snap.vsm_state,
	         (unsigned)snap.inverter_state,
	         (unsigned)snap.command_mode_can,
	         (unsigned)snap.torque_mode,
	         (unsigned)snap.inverter_enable_lockout,
	         (unsigned)snap.inverter_enabled);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM states mode:%02X enable:%02X limits:%02X BMS_active:%u",
	         (unsigned)snap.mode_states,
	         (unsigned)snap.enable_states,
	         (unsigned)snap.limit_states,
	         (unsigned)snap.bms_active);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM counter ecu/expected:%u/%u sync:%u mism:%u echo:%u mism:%u",
	         (unsigned)snap.last_command_counter,
	         (unsigned)snap.inverter_expected_counter,
	         (unsigned)snap.counter_synced,
	         (unsigned)snap.counter_mismatch_count,
	         (unsigned)snap.torque_echo_synced,
	         (unsigned)snap.torque_echo_mismatch_count);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM faults POST:0x%08lX RUN:0x%08lX timer:%lu timer_fault:%u",
	         (unsigned long)snap.post_faults,
	         (unsigned long)snap.run_faults,
	         (unsigned long)snap.power_on_timer,
	         (unsigned)snap.timer_reset_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM temp dC modules:%d/%d/%d coolant:%d motor:%d inv_hot:%d",
	         (int)snap.module_a_temp_0p1c,
	         (int)snap.module_b_temp_0p1c,
	         (int)snap.module_c_temp_0p1c,
	         (int)snap.coolant_temp_0p1c,
	         (int)snap.motor_temp_0p1c,
	         (int)snap.inverter_hotspot_temp_0p1c);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM firmware project:%04X sw:%04X date:%04X/%u valid:%u",
	         (unsigned)snap.eeprom_project_code,
	         (unsigned)snap.software_version,
	         (unsigned)snap.date_mmdd,
	         (unsigned)snap.date_year,
	         (unsigned)snap.frame[CM200_FRAME_FIRMWARE].valid);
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
	return 0;
}


int get_power_status(int argc, char *argv[])
{
	int16_t target_torque_0p1nm;
	int16_t command_torque_0p1nm;
	uint8_t reason;
	uint8_t authority_state;
	uint16_t steady_calls;
	uint16_t transition_calls;
	uint16_t cells_evaluated;
	uint32_t deadline_overruns;
	uint32_t clamp_last_cycles;
	uint32_t clamp_max_cycles;
	uint32_t clamp_soft_overruns;
	uint32_t commit_count;
	uint32_t commit_last_cycles;
	uint32_t commit_max_cycles;
	uint32_t clamp_consecutive_overruns;
	bool clamp_overrun_fault;
	uint32_t residual_violations;
	uint32_t source_epoch;
	bool output_valid;
	bool residual_fault;
	ecu_torque_clamp_state_t clamp_state;
	ecu_current_prediction_snapshot_t prediction;
	bool calibration_qualified;
	uint32_t calibration_generation;
	int32_t predicted_min_0p1a;
	int32_t predicted_max_0p1a;
	int16_t ams_current_0p1a;
	uint32_t ams_current_can_age_ms;
	uint8_t ams_electrical_sequence;
	bool ams_current_fresh;

	(void)argc;
	(void)argv;

	taskENTER_CRITICAL();
	target_torque_0p1nm = data->cm200_target_torque_0p1nm;
	command_torque_0p1nm = data->cm200_command_torque_0p1nm;
	reason = data->torque_clamp_reason;
	authority_state = data->battery_authority_state;
	steady_calls = data->torque_clamp_steady_calls;
	transition_calls = data->torque_clamp_transition_calls;
	cells_evaluated = data->torque_clamp_cells_evaluated;
	deadline_overruns = data->torque_clamp_deadline_overrun_count;
	clamp_last_cycles = data->torque_clamp_last_cycles;
	clamp_max_cycles = data->torque_clamp_max_cycles;
	clamp_soft_overruns = data->torque_clamp_soft_overrun_count;
	commit_count = data->torque_commit_count;
	commit_last_cycles = data->torque_commit_last_cycles;
	commit_max_cycles = data->torque_commit_max_cycles;
	clamp_consecutive_overruns =
		data->torque_clamp_consecutive_overruns;
	clamp_overrun_fault = data->torque_clamp_overrun_fault;
	output_valid = data->torque_clamp_output_valid;
	residual_fault = data->current_model_residual_fault;
	residual_violations = data->current_residual_violation_count;
	source_epoch = data->current_source_epoch;
	clamp_state = data->torque_clamp_state;
	prediction = data->current_prediction;
	calibration_qualified = data->pack_current_calibration_runtime.qualified;
	calibration_generation = data->pack_current_calibration_runtime.generation;
	ams_current_0p1a = data->board.ams.pack_current_0p1a;
	ams_electrical_sequence = data->board.ams.compact_electrical_sequence;
	ams_current_can_age_ms = data->board.ams.compact_electrical_valid
		? (uint32_t)(HAL_GetTick() - data->board.ams.last_electrical_rx_tick)
		: UINT32_MAX;
	ams_current_fresh = data->board.ams.current_valid &&
		data->board.ams.compact_electrical_sane &&
		!data->board.ams.current_fault &&
		ams_current_can_age_ms <= AMS_COMPACT_STATUS_TIMEOUT_MS;
	taskEXIT_CRITICAL();

	predicted_min_0p1a = (int32_t)(prediction.predicted_pack_current_a.min_a * 10.0f);
	predicted_max_0p1a = (int32_t)(prediction.predicted_pack_current_a.max_a * 10.0f);

	snprintf(outline, CLI_LINESZ,
	         "PWR tgt:%d cmd:%d reason:%u auth:%u valid:%u",
	         (int)target_torque_0p1nm, (int)command_torque_0p1nm,
	         (unsigned)reason, (unsigned)authority_state,
	         (unsigned)output_valid);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR path:%u sign:%u phase:%u active:%u zero:%u calls:%u/%u cells:%u",
	         (unsigned)clamp_state.path_state,
	         (unsigned)clamp_state.last_nonzero_committed_sign,
	         (unsigned)clamp_state.monitor_phase,
	         (unsigned)clamp_state.transition.active,
	         (unsigned)clamp_state.physical_zero_confirmed,
	         (unsigned)steady_calls, (unsigned)transition_calls,
	         (unsigned)cells_evaluated);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR pred:%ld..%ld dA pred_valid:%u residual:%u/%lu epoch:%lu",
	         (long)predicted_min_0p1a, (long)predicted_max_0p1a,
	         (unsigned)prediction.valid, (unsigned)residual_fault,
	         (unsigned long)residual_violations, (unsigned long)source_epoch);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR AMS current_dA:%d fresh:%u CAN_age_ms:%lu electrical_seq:%u",
	         (int)ams_current_0p1a, (unsigned)ams_current_fresh,
	         (unsigned long)ams_current_can_age_ms,
	         (unsigned)ams_electrical_sequence);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR residual uncertainty_dA negative:%u positive:%u",
	         (unsigned)ECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A,
	         (unsigned)ECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR cal:%u gen:%lu hard:%lu soft:%lu consec:%lu fault:%u",
	         (unsigned)calibration_qualified,
	         (unsigned long)calibration_generation,
	         (unsigned long)deadline_overruns,
	         (unsigned long)clamp_soft_overruns,
	         (unsigned long)clamp_consecutive_overruns,
	         (unsigned)clamp_overrun_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR WCET cycles last/max:%lu/%lu us:%lu/%lu",
	         (unsigned long)clamp_last_cycles,
	         (unsigned long)clamp_max_cycles,
	         (unsigned long)stm32f767_cycles_to_us(clamp_last_cycles),
	         (unsigned long)stm32f767_cycles_to_us(clamp_max_cycles));
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR commit count:%lu cycles last/max:%lu/%lu us:%lu/%lu",
	         (unsigned long)commit_count,
	         (unsigned long)commit_last_cycles,
	         (unsigned long)commit_max_cycles,
	         (unsigned long)stm32f767_cycles_to_us(commit_last_cycles),
	         (unsigned long)stm32f767_cycles_to_us(commit_max_cycles));
	cli_printline(cli, outline);
	return 0;
}

int get_bspd_status(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	snprintf(outline, CLI_LINESZ,
	         "BSPD net:BSPD_OK raw:%u decoded_fault:%u interface_3v3:%u",
	         (unsigned)data->bspd_ok_raw, (unsigned)data->bspd_fail,
	         (unsigned)ECU_BSPD_INTERFACE_3V3_VALIDATED);
	cli_printline(cli, outline);
	return 0;
}

int get_throttle(int argc, char *argv[])
{
	snprintf(outline, CLI_LINESZ, "throttle: %3d%%", data->throttle);
	cli_printline(cli, outline);
	return 0;
}

int apps_cmd(int argc, char *argv[])
{
	if((argc == 2) && !strcmp(argv[1], "reset"))
	{
		data->apps_sweep_reset_requested = true;
		data->bse_sweep_reset_requested = true;
		cli_printline(cli, "APPS + BSE sweep min/max reset");
		return 0;
	}
	if(argc != 1)
	{
		cli_printline(cli, "usage: apps | apps reset");
		return 1;
	}
	poten_t *a1 = &data->board.apps1;
	poten_t *a2 = &data->board.apps2;
	snprintf(outline, CLI_LINESZ, "APPS1 count:%u raw:%.1f%% cal 0%%:%u 100%%:%u",
	         (unsigned)a1->count, (double)poten_get_raw_percent(a1),
	         (unsigned)a1->min, (unsigned)a1->max);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "APPS2 count:%u raw:%.1f%% cal 0%%:%u 100%%:%u",
	         (unsigned)a2->count, (double)poten_get_raw_percent(a2),
	         (unsigned)a2->min, (unsigned)a2->max);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "sweep valid:%u APPS1 min:%u max:%u APPS2 min:%u max:%u",
	         (unsigned)data->apps_sweep_valid,
	         (unsigned)data->apps1_count_min, (unsigned)data->apps1_count_max,
	         (unsigned)data->apps2_count_min, (unsigned)data->apps2_count_max);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "BSE1 count:%u cal %u..%u  BSE2 count:%u cal %u..%u  fault range %u..%u bse_fault:%u",
	         (unsigned)data->board.bse1.count, (unsigned)data->board.bse1.min,
	         (unsigned)data->board.bse1.max, (unsigned)data->board.bse2.count,
	         (unsigned)data->board.bse2.min, (unsigned)data->board.bse2.max,
	         (unsigned)BSE_IMPLAUSIBILITY_MIN, (unsigned)BSE_IMPLAUSIBILITY_MAX,
	         (unsigned)data->bse_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "sweep valid:%u BSE1 min:%u max:%u BSE2 min:%u max:%u",
	         (unsigned)data->bse_sweep_valid,
	         (unsigned)data->bse1_count_min, (unsigned)data->bse1_count_max,
	         (unsigned)data->bse2_count_min, (unsigned)data->bse2_count_max);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "pins: count*3.3/4095 V  APPS1 %.2fV APPS2 %.2fV BSE1 %.2fV BSE2 %.2fV",
	         (double)a1->count * 3.3 / 4095.0, (double)a2->count * 3.3 / 4095.0,
	         (double)data->board.bse1.count * 3.3 / 4095.0,
	         (double)data->board.bse2.count * 3.3 / 4095.0);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "throttle:%d%% split:%.1f%% apps_fault:%u window APPS1 %u..%u APPS2 %u..%u",
	         data->throttle,
	         (double)fabsf(poten_get_raw_percent(a1) - poten_get_raw_percent(a2)),
	         (unsigned)data->apps_fault,
	         (unsigned)APPS1_FAULT_MIN, (unsigned)APPS1_FAULT_MAX,
	         (unsigned)APPS2_FAULT_MIN, (unsigned)APPS2_FAULT_MAX);
	cli_printline(cli, outline);
	return 0;
}

static unsigned rtd_why_count;
static void rtd_why_item(bool ok, const char *what)
{
	if(ok) return;
	snprintf(outline, CLI_LINESZ, "  blocking: %s", what);
	cli_printline(cli, outline);
	rtd_why_count++;
}

int rtd_cmd(int argc, char *argv[])
{
	static const char *const names[] = {
		"AWAIT_HV", "AWAIT_BUTTON_RELEASE", "AWAIT_CONDITIONS",
		"BUZZING", "ENABLED"};
	(void)argc;
	(void)argv;
	const unsigned st = (unsigned)data->rtd_mode;
	snprintf(outline, CLI_LINESZ, "RTD state:%s hv:%u button:%u brake:%u mtr_ok:%u cm200_ready:%u",
	         (st < 5u) ? names[st] : "?", (unsigned)data->tsal,
	         (unsigned)data->rtd_button, (unsigned)data->rtd_brake_applied,
	         (unsigned)data->cascadia_ok, (unsigned)data->cm200_ready);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "RTD faults hard:%u apps:%u bse:%u bppc:%u ams:%u can:%u/%u/%u imd:%u bms:%u bspd:%u cm200:%u",
	         (unsigned)data->hard_fault, (unsigned)data->apps_fault,
	         (unsigned)data->bse_fault, (unsigned)data->bppc_fault,
	         (unsigned)data->ams_fault, (unsigned)data->canbus_fault,
	         (unsigned)data->canbus_rx_fault, (unsigned)data->canbus_tx_fault,
	         (unsigned)data->imd_fail, (unsigned)data->bms_fail,
	         (unsigned)data->bspd_fail,
	         (unsigned)(data->cm200_fault || !data->cm200_ready));
	cli_printline(cli, outline);

	rtd_why_count = 0u;
	rtd_why_item(data->tsal, "HV not up: CM200 bus voltage below 150 V or no CM200 data");
	if(st == (unsigned)RTD_AWAIT_BUTTON_FALSE)
		rtd_why_item(!data->rtd_button, "RTD button held: release it first");
	if(st != (unsigned)RTD_ENABLED)
	{
		rtd_why_item(data->rtd_brake_applied, ECU_BSE_MISMATCH_WARN_ONLY ? "press the brake: neither sensor is at 30%" : "RTD requires both brake sensors at 30% or more");
		rtd_why_item(data->cascadia_ok, "MTR_OK from CM200 not asserted");
	}
	rtd_why_item(!data->can_start_pending, "CAN has not started: bus busy or shorted, still trying");
	rtd_why_item(!data->hard_fault, "ECU hard fault (see 'fault', 'status')");
	rtd_why_item(!data->apps_fault, "APPS fault (see 'apps')");
	rtd_why_item(!data->bse_fault, "brake sensor fault (see 'brake')");
	rtd_why_item(!data->bppc_fault, "brake/throttle plausibility fault: lift throttle");
	rtd_why_item(!data->ams_fault, "AMS not allowing torque (see 'ams why')");
	rtd_why_item(!(data->canbus_fault || data->canbus_rx_fault || data->canbus_tx_fault),
	             "CAN fault (see 'can')");
	rtd_why_item(!data->imd_fail, "IMD fail input");
	rtd_why_item(!data->bms_fail, "BMS fail input (AMS BMS_OK low)");
	rtd_why_item(!data->bspd_fail, "BSPD fail input");
	rtd_why_item(!(data->cm200_fault || !data->cm200_ready),
	             "CM200 not ready/faulted, because:");
	if(data->cm200_fault || !data->cm200_ready)
	{
		static cm200_t cm;
		static const struct { uint8_t frame; const char *name; } need[] = {
			{CM200_FRAME_MOTOR_POSITION, "CM200 speed message missing/old/bad"},
			{CM200_FRAME_VOLTAGE, "CM200 voltage message missing/old/bad"},
			{CM200_FRAME_INTERNAL_STATES, "CM200 state message missing/old/bad"},
			{CM200_FRAME_FAULTS, "CM200 fault message missing/old/bad"},
			{CM200_FRAME_TORQUE_TIMER, "CM200 torque/timer message missing/old/bad"},
			{CM200_FRAME_TORQUE_CAPABILITY, "CM200 torque capability message missing/old/bad"}};
		taskENTER_CRITICAL();
		cm = data->board.cm200;
		taskEXIT_CRITICAL();
		for(unsigned i = 0u; i < sizeof(need) / sizeof(need[0]); i++)
		{
			const cm200_frame_health_t *f = &cm.frame[need[i].frame];
			rtd_why_item(f->valid && f->sane && !f->stale, need[i].name);
		}
		rtd_why_item(!data->cm200_startup_timeout, "CM200 startup timeout latched: reset the ECU");
		rtd_why_item(!data->cm200_runtime_fault_latched, "CM200 fault latched: reset the ECU");
		rtd_why_item((cm.vsm_state >= 4u) && (cm.vsm_state <= 6u), "CM200 VSM state is not 4, 5 or 6");
		rtd_why_item(cm.forward_direction, "CM200 direction is not forward");
		rtd_why_item(cm.command_mode_can, "CM200 not in CAN command mode");
		rtd_why_item(cm.torque_mode, "CM200 not in torque mode");
		rtd_why_item(!cm.inverter_enable_lockout, "CM200 enable lockout");
		rtd_why_item((cm.post_faults == 0u) && (cm.run_faults == 0u), "CM200 POST/RUN fault");
		rtd_why_item(!cm.command_tx_stale, "ECU torque commands not going out");
		rtd_why_item(cm.counter_synced && !cm.counter_fault, "CM200 command counter not matching");
		rtd_why_item(cm.torque_echo_synced && !cm.torque_echo_fault, "CM200 torque echo not matching");
		rtd_why_item(cm.timer_observed_progress && !cm.timer_reset_fault, "CM200 timer not running/was reset");
	}
	if(data->bse_warning)
	{
		snprintf(outline, CLI_LINESZ, "  warning only: brake sensors %d%% / %d%% disagree or one is out of range",
		         (int)data->board.bse1.percent, (int)data->board.bse2.percent);
		cli_printline(cli, outline);
	}
	unsigned ams_contract;
	if(ecu_ams_contract_mismatch(&ams_contract))
	{
		snprintf(outline, CLI_LINESZ, "  warning only: AMS speaks CAN contract V%u, ECU V%u. Update both boards.",
		         ams_contract, (unsigned)DFU_CAN_CONTRACT);
		cli_printline(cli, outline);
	}
	if(data->hv_bms_warning)
	{
		snprintf(outline, CLI_LINESZ, "  warning only: inverter reads %d V while BMS_OK is low. A contactor may be stuck closed.",
		         (int)data->board.cm200.dc_bus_voltage_0p1v / 10);
		cli_printline(cli, outline);
	}
	if(data->board.cm200.torque_echo_warning)
	{
		cli_printline(cli, "  warning only: CM200 torque echo did not match (see 'cm200 echo')");
	}
	if(data->board.cm200.counter_warning)
	{
		cli_printline(cli, "  warning only: CM200 command counter did not match");
	}
	if(data->board.cm200.timer_warning)
	{
		cli_printline(cli, "  warning only: CM200 timer stopped or the CM200 restarted");
	}
	if(data->apps_warning)
	{
		snprintf(outline, CLI_LINESZ, "  warning only: pedal sensors %d%% / %d%% disagree, using the lower",
		         (int)(100.0f - data->board.apps1.percent), (int)(100.0f - data->board.apps2.percent));
		cli_printline(cli, outline);
	}
	if(rtd_why_count == 0u)
	{
		cli_printline(cli, (st == (unsigned)RTD_ENABLED) ? "RTD: ready to drive" :
		              (st == (unsigned)RTD_BUZZING) ? "RTD: buzzing, keep brake held 2 s" :
		              (st == (unsigned)RTD_AWAIT_BUTTON_FALSE) ? "RTD: release the button" :
		              "RTD: conditions OK, hold brake and press RTD");
	}
	return 0;
}

int char_cmd(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
#if ECU_WHEELS_UP_CHARACTERIZATION
	static const char *const reasons[] = {
		"none", "overcurrent", "measurement_lost", "input_invalid"};
	ecu_char_limiter_t l;
	der26_power_immediate_authority_t auth;
	memset(&auth, 0, sizeof(auth));
	taskENTER_CRITICAL();
	l = data->char_limiter;
	const uint32_t now = HAL_GetTick();
	const bool auth_valid = ams_get_immediate_power_authority(&data->board.ams, now, &auth);
	const uint32_t age = (uint32_t)(now - data->board.ams.last_electrical_rx_tick);
	const int16_t meas = data->board.ams.pack_current_0p1a;
	const int16_t fast = data->board.ams.fast_current_0p1a;
	const uint32_t fast_rx = data->board.ams.fast_current_rx_count;
	const uint32_t fast_age = (uint32_t)(now - data->board.ams.last_fast_current_rx_tick);
	const int16_t cmd = data->cm200_command_torque_0p1nm;
	const int16_t tgt = data->cm200_target_torque_0p1nm;
	taskEXIT_CRITICAL();
	const float eff = ecu_char_effective_limit_a(ECU_CHAR_CURRENT_LIMIT_A,
	                                             auth.discharge.current_limit_a);
	snprintf(outline, CLI_LINESZ,
	         "CHAR limit:%.1fNm cmd:%.1fNm req:%.1fNm ceiling:%.1fNm",
	         (double)l.torque_limit_nm, (double)cmd * 0.1, (double)tgt * 0.1,
	         (double)ECU_WHEELS_UP_MOTORING_CEILING_0P1NM * 0.1);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CHAR I:%.1fA age:%lums limit:%.1fA (50A / DCL %.1fA) auth:%u dis:%u backoff_at:%.1fA",
	         (double)meas * 0.1, (unsigned long)age, (double)eff,
	         (double)auth.discharge.current_limit_a, (unsigned)auth_valid,
	         (unsigned)auth.discharge.authorized,
	         (double)(eff * ECU_CHAR_BACKOFF_FRACTION));
	cli_printline(cli, outline);
	if(fast_rx == 0u)
	{
		cli_printline(cli, "CHAR fast current (0x68C): none, AMS older than r12; using the 100 ms average");
	}
	else
	{
		snprintf(outline, CLI_LINESZ, "CHAR fast I:%.1fA age:%lums rx:%lu %s",
		         (double)fast * 0.1, (unsigned long)fast_age,
		         (unsigned long)fast_rx,
		         l.using_fast ? "in use" : "NOT in use, on the 100 ms average");
		cli_printline(cli, outline);
	}
	snprintf(outline, CLI_LINESZ, "CHAR commands sent:%lu lost on the bus:%lu resent:%lu",
	         (unsigned long)data->board.canbus.tx_complete_count,
	         (unsigned long)data->board.canbus.tx_abort_count,
	         (unsigned long)data->board.canbus.tx_resend_count);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CHAR trip:%u reason:%s trips:%lu lost:%lu backoffs:%lu over:%lums (reset ECU to clear trip)",
	         (unsigned)l.fault_latched,
	         ((unsigned)l.fault_reason < 4u) ? reasons[l.fault_reason] : "?",
	         (unsigned long)l.trip_count, (unsigned long)l.lost_count,
	         (unsigned long)l.backoff_count,
	         (unsigned long)l.over_limit_ms);
	cli_printline(cli, outline);
#else
	cli_printline(cli, "not a characterization build (ECU_WHEELS_UP_CHARACTERIZATION=0)");
#endif
	return 0;
}

int get_brakelight(int argc, char *argv[])
{
	snprintf(outline, CLI_LINESZ, "brakelight: %s", data->brakelight ? "ON" : "OFF");
	cli_printline(cli, outline);
	return 0;
}

int get_brake(int argc, char *argv[])
{
	snprintf(outline, CLI_LINESZ, "brake: %3d%%", data->brake);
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

int cool_cmd(int argc, char *argv[])
{
    if((argc == 1) || ((argc == 2) && !strcmp(argv[1], "status")))
    {
        snprintf(outline, CLI_LINESZ,
                 "cool valid:%u fault:%u reasons:0x%04X P:%.2fpsi F:%.2fLpm",
                 (unsigned)data->coolant_telemetry_valid,
                 (unsigned)data->coolant_fault,
                 (unsigned)data->coolant_fault_flags,
                 (double)data->coolant_pressure,
                 (double)data->coolant_flow);
        cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "cool Tin:%.2fC Tout:%.2fC pump mode:%u cmd:%.1f S:%.1f gate:%.1f flags:0x%02X",
                 (double)data->coolant_temp_in,
                 (double)data->coolant_temp_out,
                 (unsigned)data->coolant_pump_mode,
                 (double)data->coolant_pump_command_percent,
                 (double)data->coolant_pump_s_duty_percent,
                 (double)data->coolant_pump_gate_duty_percent,
                 (unsigned)data->coolant_pump_flags);
        cli_printline(cli, outline);
        return 0;
    }

    if((argc != 3) || strcmp(argv[1], "pump"))
    {
        cli_printline(cli, "usage: cool [status] | cool pump auto|max|min|0..100");
        return 1;
    }
    if(!strcmp(argv[2], "auto"))
    {
        taskENTER_CRITICAL();
        data->coolant_pump_mode = 0u;
        taskEXIT_CRITICAL();
        cli_printline(cli, "coolant pump AUTO");
        return 0;
    }
#if ECU_BUILD_PROFILE == ECU_BUILD_PROFILE_VEHICLE
    cli_printline(cli, "ERROR: coolant pump manual override refused in vehicle profile");
    return 1;
#else
    if(!strcmp(argv[2], "max"))
    {
        taskENTER_CRITICAL();
        data->coolant_pump_mode = 1u;
        taskEXIT_CRITICAL();
        cli_printline(cli, "coolant pump fail-safe MAX (no valid S PWM)");
        return 0;
    }

    float requested = 0.0f;
    if(!strcmp(argv[2], "min"))
    {
        requested = 0.0f;
    }
    else
    {
        char *end = NULL;
        requested = strtof(argv[2], &end);
        if((end == argv[2]) || (end == NULL) || (*end != '\0') ||
           !isfinite(requested) || (requested < 0.0f) ||
           (requested > 100.0f))
        {
            cli_printline(cli, "ERROR: pump command must be 0..100, auto, max, or min");
            return 1;
        }
    }
    taskENTER_CRITICAL();
    data->coolant_pump_manual_percent = requested;
    data->coolant_pump_mode = 2u;
    taskEXIT_CRITICAL();
    snprintf(outline, CLI_LINESZ, "coolant pump manual %.1f%%", (double)requested);
    cli_printline(cli, outline);
    return 0;
#endif
}

int ssa(int argc, char *argv[])
{
	int ret = 0;
	if(argc == 1)
	{
		snprintf(outline, CLI_LINESZ, "%d%%", (int)(TIM3->CCR4 * 100 / 65535));
		cli_printline(cli, outline);
	}
	else if(argc == 2)
	{
		int duty = 0;
		if(cli_parse_int_range(argv[1], 0, 100, &duty))
		{
			snprintf(outline, CLI_LINESZ, "setting ssa to %d%%", duty);
			cli_printline(cli, outline);
			set_ssa(duty);
			ret = 0;
		}
		else
		{
			cli_printline(cli, "ERROR: ssa duty must be an integer from 0 to 100");
			return 1;
		}
	}
	else
	{
		cli_printline(cli, "ERROR: too many arguments to ssa");
		return 1;
	}
	return ret;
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


int sdcard(int argc, char *argv[])
{
    sdcard_diag_t d; FRESULT r=FR_OK; uint32_t passed=0u;
    const char *sub=(argc>1)?argv[1]:"status";
    ecu_data_logger_diag_t logger_diag;
    ecu_data_logger_get_diag(&logger_diag);
    if((logger_diag.active || logger_diag.files_open) &&
       (!strcmp(sub,"write") || !strcmp(sub,"read") ||
        !strcmp(sub,"soak") || !strcmp(sub,"unmount")))
    {
        cli_printline(cli,"ERROR: stop the data logger before SD tests or unmount");
        return 1;
    }
    if(!strcmp(sub,"init")) r=sdcard_service_card_init();
    else if(!strcmp(sub,"mount")) r=sdcard_service_mount();
    else if(!strcmp(sub,"unmount")) r=sdcard_service_unmount();
    else if(!strcmp(sub,"write") || !strcmp(sub,"read")) r=sdcard_service_write_read_test("sdtest.txt",HAL_GetTick());
    else if(!strcmp(sub,"soak"))
    {
        uint32_t n = 100u;
        if((argc > 3) || ((argc > 2) && (!cli_parse_u32(argv[2], 10, &n) || (n < 1u) || (n > 1000u))))
        {
            cli_printline(cli,"ERROR: SD soak count must be 1..1000");
            return 1;
        }
        r=sdcard_service_soak(n,&passed);
        snprintf(outline,CLI_LINESZ,"SD soak passed:%lu/%lu",(unsigned long)passed,(unsigned long)n);
        cli_printline(cli,outline);
    }
    else if(strcmp(sub,"status")) { cli_printline(cli,"usage: sdcard status|init|mount|write|read|soak N|unmount"); return 1; }
    sdcard_service_get(&d);
    snprintf(outline,CLI_LINESZ,"SD linked:%u init:%u mounted:%u dstat:0x%02X result:%s last_error:%s",(unsigned)d.linked,(unsigned)d.initialized,(unsigned)d.mounted,(unsigned)d.disk_status,sdcard_fresult_name(d.last_fresult),sdcard_fresult_name(d.last_error)); cli_printline(cli,outline);
    snprintf(outline,CLI_LINESZ,"SD proto stage:%s cmd0:%02X cmd8:%02X acmd:%02X cmd58/16:%02X type:0x%02X csd:%u",USER_SPI_stage_name(d.protocol.stage),(unsigned)d.protocol.cmd0_r1,(unsigned)d.protocol.cmd8_r1,(unsigned)d.protocol.acmd41_or_cmd1_r1,(unsigned)d.protocol.cmd58_or_cmd16_r1,(unsigned)d.protocol.card_type,(unsigned)d.protocol.csd_valid); cli_printline(cli,outline);
    snprintf(outline,CLI_LINESZ,"SD sectors:%lu ssize:%u eraseblk:%lu pass W/R:%lu/%lu fail:%lu",(unsigned long)d.sector_count,(unsigned)d.sector_size,(unsigned long)d.block_size,(unsigned long)d.write_pass,(unsigned long)d.read_pass,(unsigned long)d.failures); cli_printline(cli,outline);
    return (r==FR_OK)?0:1;
}


int log_cmd(int argc, char *argv[])
{
    ecu_data_logger_diag_t d;
    const char *sub = (argc > 1) ? argv[1] : "status";
    bool ok = true;

    if(!strcmp(sub, "start")) ok = ecu_data_logger_request_start();
    else if(!strcmp(sub, "stop")) ok = ecu_data_logger_request_stop();
    else if(!strcmp(sub, "flush")) ok = ecu_data_logger_request_flush();
    else if(!strcmp(sub, "new")) ok = ecu_data_logger_request_new_session();
    else if(!strcmp(sub, "rate"))
    {
        uint32_t rate = 0u;
        if((argc != 3) || !cli_parse_u32(argv[2], 10, &rate) || (rate > (uint32_t)UINT16_MAX))
        {
            ok = false;
        }
        else
        {
            ok = ecu_data_logger_set_rate((uint16_t)rate);
        }
    }
    else if(!strcmp(sub, "raw"))
    {
        if(argc < 3) ok = false;
        else if(!strcmp(argv[2], "on")) ecu_data_logger_set_raw(true);
        else if(!strcmp(argv[2], "off")) ecu_data_logger_set_raw(false);
        else ok = false;
    }
    else if(!strcmp(sub, "mark"))
    {
        uint32_t marker = 0u;
        if((argc != 3) || !cli_parse_u32(argv[2], 0, &marker))
        {
            ok = false;
        }
        else
        {
            ecu_data_logger_mark(marker);
        }
    }
    else if(strcmp(sub, "status"))
    {
        ok = false;
    }

    if(!ok)
    {
        cli_printline(cli, "usage: log status|start|stop|flush|new|rate N|raw on|off|mark N");
        return 1;
    }

    ecu_data_logger_get_diag(&d);
    snprintf(outline, CLI_LINESZ,
             "LOG enabled:%u active:%u files:%u auto:%u raw:%u session:%03u rate:%uHz",
             (unsigned)d.enabled, (unsigned)d.active, (unsigned)d.files_open,
             (unsigned)d.auto_start, (unsigned)d.raw_enabled,
             (unsigned)d.session_index, (unsigned)d.rate_hz);
    cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "LOG rows:%lu raw:%lu events:%lu ring:%u high:%lu drop:%lu",
             (unsigned long)d.decoded_rows, (unsigned long)d.raw_records,
             (unsigned long)d.event_rows, (unsigned)d.ring_used,
             (unsigned long)d.raw_high_water, (unsigned long)d.raw_dropped);
    cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "LOG writes_err:%lu err_streak:%u autostop:%lu sync:%lu last_err:%s last_write_ms:%lu",
             (unsigned long)d.write_errors,
             (unsigned)d.consecutive_error_cycles,
             (unsigned long)d.auto_stop_count,
             (unsigned long)d.sync_count,
             sdcard_fresult_name((FRESULT)d.last_error),
             (unsigned long)d.last_write_tick);
    cli_printline(cli, outline);
    return 0;
}
