/**
 * @file cli.h
 * @author Mahad Faisal* (2026 changes)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief 
 * @version 0.1
 * @date 2023-10-19
 * 
 * @copyright Copyright (c) 2023
 * 
 */

#ifndef __CLI_H_
#define __CLI_H_

#include <stdint.h>
#include <stdbool.h>

#include "stm32f7xx_hal.h"

#define CLI_LINESZ 256
#define MAXTOKS (CLI_LINESZ / 2)

typedef struct {
	volatile uint8_t c;
	volatile unsigned int index;
	UART_HandleTypeDef *huart;
	volatile bool msg_pending;
	volatile unsigned int msg_count;
    unsigned int msg_proc;
    unsigned int msg_valid;
    char line[CLI_LINESZ];
    HAL_StatusTypeDef ret;
} cli_t;

typedef struct {
    char *name;
    int (*func)(int argc, char *argv[]);
    char *desc;
} command_t;

void cli_device_init(cli_t *dev, UART_HandleTypeDef *huart);
/* CLI task only. Waits asleep while the output is full; an update may also call it with
 * the scheduler stopped. */
int cli_printline(cli_t *dev, char *line);
/* Until everything is on the wire, for a restart right after it. */
HAL_StatusTypeDef cli_flush(cli_t *dev);
void cli_tx_done_isr(cli_t *dev);
int tokenize(char *s, char *toks[], int maktoks, char *delim);

#endif
