/**
 * @file cli.c
 * @author Mahad Faisal* (2026 changes)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief 
 * @version 0.1
 * @date 2023-10-19
 * 
 * @copyright Copyright (c) 2023
 * 
 */
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#include "app/cli.h"

void cli_device_init(cli_t *dev, UART_HandleTypeDef *huart)
{
	if(dev == NULL)
	{
		return;
	}
	dev->huart = huart;
	dev->c = 0u;
	dev->index = 0;
    dev->msg_pending = false;
    dev->msg_count = 0;
    dev->msg_proc = 0;
	dev->msg_valid = 0;
	dev->ret = 0;
	memset(dev->line, 0, sizeof(dev->line));
}

/* Output waits here and the UART interrupt sends it, so that the command line sleeps
 * instead of waiting for every byte. Only the CLI task writes. */
#define CLI_TX_BYTES 512u
#define CLI_TX_STALL_MS 100u
static uint8_t tx[CLI_TX_BYTES];
static volatile uint32_t tx_in, tx_out;		/* bytes so far */
static volatile uint32_t tx_sending;		/* of the part that the UART has, 0: idle */

/* In the UART interrupt, or in the CLI task with interrupts off. */
static void tx_next(cli_t *dev)
{
	const uint32_t at = tx_out % CLI_TX_BYTES;
	uint32_t n = tx_in - tx_out;
	if(n > (CLI_TX_BYTES - at)) n = CLI_TX_BYTES - at;
	tx_sending = n;
	if((n != 0u) && (HAL_UART_Transmit_IT(dev->huart, &tx[at], (uint16_t)n) != HAL_OK)) tx_sending = 0u;
}

void cli_tx_done_isr(cli_t *dev)
{
	tx_out += tx_sending;
	tx_next(dev);
}

/* No byte left for CLI_TX_STALL_MS: give up on what waits, the next line starts clean. */
static HAL_StatusTypeDef tx_stalled(cli_t *dev)
{
	taskENTER_CRITICAL();
	(void)HAL_UART_AbortTransmit(dev->huart);
	tx_sending = 0u;
	tx_out = tx_in;
	taskEXIT_CRITICAL();
	return HAL_TIMEOUT;
}

/* Sleeps until at most `left` bytes wait. */
static HAL_StatusTypeDef tx_wait(cli_t *dev, uint32_t left)
{
	uint32_t seen = tx_out;
	uint32_t since = HAL_GetTick();
	while((tx_in - tx_out) > left)
	{
		if(tx_out != seen)
		{
			seen = tx_out;
			since = HAL_GetTick();
		}
		if((uint32_t)(HAL_GetTick() - since) > CLI_TX_STALL_MS) return tx_stalled(dev);
		osDelay(1u);
	}
	return HAL_OK;
}

/* The scheduler is stopped (updates): send what waits, then the line, without interrupts. */
static HAL_StatusTypeDef tx_now(cli_t *dev, const char *line)
{
	HAL_StatusTypeDef ret = HAL_OK;
	if(tx_in != tx_out)
	{
		taskENTER_CRITICAL();
		if(tx_sending != 0u) tx_out += tx_sending - dev->huart->TxXferCount;
		(void)HAL_UART_AbortTransmit(dev->huart);
		tx_sending = 0u;
		taskEXIT_CRITICAL();
		for(; tx_out != tx_in; tx_out++)
		{
			ret |= HAL_UART_Transmit(dev->huart, &tx[tx_out % CLI_TX_BYTES], 1u, 100u);
		}
	}
	ret |= HAL_UART_Transmit(dev->huart, (uint8_t *)line, strlen(line), 100);
	ret |= HAL_UART_Transmit(dev->huart, (uint8_t *)"\r\n", 2u, 100);
	return ret;
}

HAL_StatusTypeDef cli_flush(cli_t *dev)
{
	return ((dev == NULL) || (dev->huart == NULL)) ? HAL_ERROR : tx_wait(dev, 0u);
}

int cli_printline(cli_t *dev, char *line)
{
	if((dev == NULL) || (line == NULL) || (dev->huart == NULL))
	{
		return HAL_ERROR;
	}

	if(xPortIsInsideInterrupt())
	{
		return HAL_BUSY;
	}

	if(xTaskGetSchedulerState() != taskSCHEDULER_RUNNING)
	{
		return tx_now(dev, line);
	}

	const uint32_t n = strlen(line);
	for(uint32_t i = 0u; i < (n + 2u); i++)
	{
		if((tx_in - tx_out) >= CLI_TX_BYTES)
		{
			const HAL_StatusTypeDef ret = tx_wait(dev, CLI_TX_BYTES / 2u);
			if(ret != HAL_OK) return ret;
		}
		tx[tx_in % CLI_TX_BYTES] = (uint8_t)((i < n) ? line[i] : ((i == n) ? '\r' : '\n'));
		tx_in++;
		if(((tx_in - tx_out) >= CLI_TX_BYTES) || (i == (n + 1u)))
		{
			taskENTER_CRITICAL();
			if(tx_sending == 0u) tx_next(dev);
			taskEXIT_CRITICAL();
		}
	}
	return HAL_OK;
}

int tokenize(char *s, char *toks[], int maxtoks, char *delim)
{
	int count = 0;
	char *tok;

	if((s == NULL) || (toks == NULL) || (delim == NULL) || (maxtoks <= 0))
	{
		return 0;
	}

	tok = strtok(s, delim);
	while((tok != NULL) && (count < (maxtoks - 1)))
	{
		toks[count++] = tok;
		tok = strtok(NULL, delim);
	}
	toks[count] = NULL;
	return count;
}
