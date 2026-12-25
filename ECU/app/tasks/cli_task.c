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

#include "app/update/ecu_ams_link.h"
#include "app/update/ecu_dfu.h"
#include "app/tasks/cli_task.h"
#include "app/cli/cli_internal.h"
#include "drivers/task_wait.h"
#include <string.h>
#include <stdio.h>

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
int dfu_cmd(int argc, char *argv[]);

bool s_ams_session; /* every line typed goes to the AMS until `exit` */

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
	{"char", &char_cmd, "measured-current limiter status"},
	{"brakelight", &get_brakelight, "get the brake light status"},
	{"brake", &get_brake, "get the brake percentage"},
	{"gtime", &get_time, "get the RTC"},
	{"stime", &set_time, "set the RTC. format: '1/2/24-17:38:50' for Jan. 2, 2024 at 5:38:50PM"},
	{"fault", &get_faults, "gets the faults of the system"},
	{"crash", &crash, "last 20 crashes, newest first"},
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
            "CLI task", ECU_STACK_CLI_WORDS, (void *)app_data, CLI_PRIO | portPRIVILEGE_BIT,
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
    char buf[CLI_LINESZ] = {0};
    char *tokens[MAXTOKS];
    int n;
    int ret = 0;
    size_t len;
	
	cli_printline(cli, "~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~");
	cli_printline(cli, "Type 'help' for list of commands");

	TickType_t last_cycle = xTaskGetTickCount();
	for(;;)
	{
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
				(void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / CLI_FREQ));
				continue;
			}
			n = tokenize(buf, tokens, MAXTOKS, " \t");
			ret = cli_handle_cmd(n, tokens);
			data->cli_fault = ret;
			cli->msg_proc++;
		}
		(void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / CLI_FREQ));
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

int dfu_cmd(int argc, char *argv[])
{
	return ecu_dfu_cmd(data, argc, argv);
}
