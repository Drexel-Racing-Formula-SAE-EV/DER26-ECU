/**
* @file cli_cooling.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief The `cool` command: coolant readings and the pump override.
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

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
