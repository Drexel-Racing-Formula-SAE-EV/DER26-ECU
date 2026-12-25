/**
* @file cli_internal.h
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief Private header for the CLI: what tasks/cli_task.c and the app/cli/ files share.
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#ifndef __CLI_INTERNAL_H_
#define __CLI_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>
#include "app/app.h"

/* Owned by cli_task.c. `outline` is the line buffer that every command prints from. */
extern char outline[CLI_LINESZ];
extern app_data_t *data;
extern cli_t *cli;
extern bool s_ams_session; /* every line typed goes to the AMS until `exit` */

/* cli_common.c */
bool cli_parse_int_range(const char *arg, int min_value, int max_value, int *value_out);
bool cli_parse_u32(const char *arg, int base, uint32_t *value_out);
bool cli_parse_datetime(const char *arg, int *month, int *day, int *year,
                        int *hour, int *minute, int *second);

/* cli_status.c */
int get_time(int argc, char *argv[]);
int set_time(int argc, char *argv[]);
int get_faults(int argc, char *argv[]);
int crash(int argc, char *argv[]);
int get_status(int argc, char *argv[]);
int get_can_status(int argc, char *argv[]);
int get_task_status(int argc, char *argv[]);
int sd(int argc, char *argv[]);

/* cli_ams.c */
int get_ams_status(int argc, char *argv[]);

/* cli_drive.c */
int get_throttle(int argc, char *argv[]);
int get_brakelight(int argc, char *argv[]);
int apps_cmd(int argc, char *argv[]);
int rtd_cmd(int argc, char *argv[]);
int char_cmd(int argc, char *argv[]);
int get_brake(int argc, char *argv[]);
int get_cm200_status(int argc, char *argv[]);
int get_bspd_status(int argc, char *argv[]);
int get_power_status(int argc, char *argv[]);
int ssa(int argc, char *argv[]);

/* cli_storage.c */
int sdcard(int argc, char *argv[]);
int log_cmd(int argc, char *argv[]);

/* cli_cooling.c */
int cool_cmd(int argc, char *argv[]);

#endif
