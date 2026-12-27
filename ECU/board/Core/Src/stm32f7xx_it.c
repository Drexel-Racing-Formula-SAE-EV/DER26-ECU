/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f7xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "app/update/ecu_ams_link.h"
#include "main.h"
#include "stm32f7xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "cmsis_os.h"
#include "app/app.h"
#include "app/logging/ecu_data_logger.h"
#include "board/stm32f767.h"
#include "string.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* On entry LR holds the CPU's return code, and the main stack pointer still
 * points at the saved registers if the main stack was in use. */
#define CRASH_FROM_HANDLER(reason) \
  ecu_crash_exception((reason), (uintptr_t)__builtin_return_address(0), \
                      (uintptr_t)__builtin_dwarf_cfa())

#if ECU_LOGGER_CONTAINED
/* The CPU enters app/logging/logger_guard.c, which jumps here unless it was the logger. */
#define MemManage_Handler  ecu_mem_manage_fault
#define BusFault_Handler   ecu_bus_fault
#define UsageFault_Handler ecu_usage_fault
#endif
#if defined(ECU_CRASH_DUMP) && ECU_CRASH_DUMP
/* The CPU enters app/logging/crash_dump.c, which saves the registers and jumps here. */
#define HardFault_Handler  HardFault_after_registers
#define MemManage_Handler  MemManage_after_registers
#define BusFault_Handler   BusFault_after_registers
#define UsageFault_Handler UsageFault_after_registers
#endif

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if 0
/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern CAN_HandleTypeDef hcan1;
extern TIM_HandleTypeDef htim5;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart3;
extern TIM_HandleTypeDef htim7;

/* USER CODE BEGIN EV */
#endif
extern TIM_HandleTypeDef htim7;
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M7 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  ecu_force_safe_outputs();
  const bool clock = __HAL_RCC_GET_IT(RCC_IT_CSS) != 0;
  __HAL_RCC_CLEAR_IT(RCC_IT_CSS);
  ecu_crash_stop(clock ? ECU_CRASH_CLOCK : ECU_CRASH_NMI, NULL);
  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  ecu_force_safe_outputs();
  CRASH_FROM_HANDLER(ECU_CRASH_HARD_FAULT);
  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  ecu_force_safe_outputs();
  CRASH_FROM_HANDLER(ECU_CRASH_MEM_MANAGE);
  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  ecu_force_safe_outputs();
  CRASH_FROM_HANDLER(ECU_CRASH_BUS_FAULT);
  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  ecu_force_safe_outputs();
  CRASH_FROM_HANDLER(ECU_CRASH_USAGE_FAULT);
  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/******************************************************************************/
/* STM32F7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f7xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles CAN1 TX interrupts.
  */
void CAN1_TX_IRQHandler(void)
{
  timeline_irq_enter();
  extern app_data_t app;
  if(app.board.canbus.hcan != NULL)
  {
    HAL_CAN_IRQHandler(app.board.canbus.hcan);
  }
  timeline_irq_exit();
}

/**
  * @brief This function handles CAN1 RX0 interrupts.
  */
void CAN1_RX0_IRQHandler(void)
{
  timeline_irq_enter();
  /* USER CODE BEGIN CAN1_RX0_IRQn 0 */
	extern app_data_t app;

	CAN_HandleTypeDef *hcan1 = app.board.canbus.hcan;
#if 0
  /* USER CODE END CAN1_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX0_IRQn 1 */
#endif
  HAL_CAN_IRQHandler(hcan1);
  /* USER CODE END CAN1_RX0_IRQn 1 */
  timeline_irq_exit();
}

/**
  * @brief This function handles CAN1 RX1 interrupts (passive AMS detail).
  */
void CAN1_RX1_IRQHandler(void)
{
  timeline_irq_enter();
  extern app_data_t app;
  if(app.board.canbus.hcan != NULL)
  {
    HAL_CAN_IRQHandler(app.board.canbus.hcan);
  }
  timeline_irq_exit();
}

/**
  * @brief This function handles CAN1 status change/error interrupts.
  */
void CAN1_SCE_IRQHandler(void)
{
  timeline_irq_enter();
  extern app_data_t app;
  if(app.board.canbus.hcan != NULL)
  {
    HAL_CAN_IRQHandler(app.board.canbus.hcan);
  }
  timeline_irq_exit();
}

/**
  * @brief This function handles USART3 global interrupt.
  */
void USART3_IRQHandler(void)
{
  timeline_irq_enter();
  /* USER CODE BEGIN USART3_IRQn 0 */
	extern app_data_t app;

	UART_HandleTypeDef *huart3 = app.board.cli.huart;
#if 0
  /* USER CODE END USART3_IRQn 0 */
  HAL_UART_IRQHandler(&huart3);
  /* USER CODE BEGIN USART3_IRQn 1 */
#endif
  HAL_UART_IRQHandler(huart3);
  /* USER CODE END USART3_IRQn 1 */
  timeline_irq_exit();
}

/**
  * @brief This function handles TIM5 global interrupt.
  */
void TIM5_IRQHandler(void)
{
  timeline_irq_enter();
  /* USER CODE BEGIN TIM5_IRQn 0 */
	extern app_data_t app;

	TIM_HandleTypeDef *htim5 = app.board.cool_flow.htim;
#if 0
  /* USER CODE END TIM5_IRQn 0 */
  HAL_TIM_IRQHandler(&htim5);
  /* USER CODE BEGIN TIM5_IRQn 1 */
#endif
  HAL_TIM_IRQHandler(htim5);
  /* USER CODE END TIM5_IRQn 1 */
  timeline_irq_exit();
}

/**
  * @brief This function handles TIM7 global interrupt.
  */
void TIM7_IRQHandler(void)
{
  timeline_irq_enter();
  /* USER CODE BEGIN TIM7_IRQn 0 */

  /* USER CODE END TIM7_IRQn 0 */
  HAL_TIM_IRQHandler(&htim7);
  /* USER CODE BEGIN TIM7_IRQn 1 */

  /* USER CODE END TIM7_IRQn 1 */
  timeline_irq_exit();
}

/**
  * @brief This function handles UART7 global interrupt.
  */
void UART7_IRQHandler(void)
{
  timeline_irq_enter();
  /* USER CODE BEGIN UART7_IRQn 0 */
	extern app_data_t app;

	UART_HandleTypeDef *huart7 = app.board.stm32f767.huart7;
#if 0
  /* USER CODE END UART7_IRQn 0 */
  HAL_UART_IRQHandler(&huart7);
  /* USER CODE BEGIN UART7_IRQn 1 */
#endif
  HAL_UART_IRQHandler(huart7);
  /* USER CODE END UART7_IRQn 1 */
  timeline_irq_exit();
}

/* USER CODE BEGIN 1 */
/* An overrun (or any error HAL treats as blocking) ends IT reception:
 * HAL sets RxState back to READY and calls this. Without re-arming, the CLI
 * stayed deaf until reset. Non-blocking errors (noise/framing/parity) keep
 * reception running (RxState still BUSY_RX), so only re-arm when HAL has
 * actually stopped. The partial line is discarded. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	extern app_data_t app;
	cli_t *cli = &app.board.cli;

	if((cli->huart == NULL) || (huart == NULL) || (cli->huart->Instance != huart->Instance))
	{
		return;
	}
	if(app.cli_uart_error_count != UINT32_MAX)
	{
		app.cli_uart_error_count++;
	}
	__HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
	                             UART_CLEAR_PEF | UART_CLEAR_FEF);
	if(huart->RxState == HAL_UART_STATE_READY)
	{
		if(!cli->msg_pending)
		{
			cli->index = 0u;
		}
		app.cli_fault = (HAL_UART_Receive_IT(cli->huart, (uint8_t *)&cli->c, 1) != HAL_OK);
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	extern app_data_t app;
	cli_t *const cli = &app.board.cli;
	if((cli->huart != NULL) && (cli->huart->Instance == huart->Instance)) cli_tx_done_isr(cli);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	extern app_data_t app;
	cli_t *cli = &app.board.cli;
	HAL_StatusTypeDef ret;

	if((cli->huart != NULL) && (cli->huart->Instance == huart->Instance))
	{
		/* Preserve a completed command until the CLI task has copied it.  New
		 * bytes are discarded while pending instead of overwriting that line. */
		if(cli->msg_pending)
		{
			/* Nothing to mutate. */
		}
		else if(cli->c == '\r')
		{
			cli->line[cli->index] = '\0';
			cli->index = 0u;
			if(strnlen(cli->line, CLI_LINESZ) > 0u)
			{
				cli->msg_pending = true;
				cli->msg_count++;
				task_wake_isr(app.cli_task);
			}
		}
		else if(cli->c == '\n')
		{
			/* Ignore line-feed. Carriage-return terminates CLI commands. */
		}
		else if((cli->c == 127u) || (cli->c == '\b'))
		{
			if(cli->index != 0u)
			{
				cli->index--;
				cli->line[cli->index] = '\0';
			}
		}
		else if((cli->c >= 32u) && (cli->c <= 126u))
		{
			if(cli->index < (CLI_LINESZ - 1u))
			{
				cli->line[cli->index++] = (char)cli->c;
			}
		}

		ret = HAL_UART_Receive_IT(cli->huart, (uint8_t *)&cli->c, 1);
		app.cli_fault = (ret != HAL_OK);
	}
}


/* A FIFO0 (protected traffic) overrun or receive failure inhibits torque/RTD.
 * Record when it happened and how many protected frames had been accepted so
 * the CAN task can clear it once clean reception resumes (see
 * ecu_can_rx_fault_may_clear). Every new fault re-arms the hold. */
static void ecu_can_note_rx0_fault(void)
{
    extern app_data_t app;
    app.canbus_rx_fault = true;
    app.can_rx_fault_tick = HAL_GetTick();
    app.can_rx_fault_accept_mark = app.board.canbus.rx0_accepted_count;
}

/* Drain up to `budget` frames from one RX FIFO. FIFO0 holds only protected
 * AMS (0x680..0x68B) and CM200 frames; FIFO1 holds the passive AMS detail
 * range. Returns the number of frames drained. */
static uint8_t ecu_can_drain_fifo(CAN_HandleTypeDef *hcan, uint32_t fifo,
                                  uint8_t budget)
{
	extern app_data_t app;
	canbus_t *canbus = &app.board.canbus;
	canbus_packet_t *rx_packet = &canbus->rx_packet;
    ams_t *ams = &app.board.ams;
	cm200_t *cm200 = &app.board.cm200;
    uint8_t received = 0u;

    if((canbus->hcan == NULL) || (hcan != canbus->hcan))
    {
        return 0u;
    }

    /* Drain a bounded number of frames per callback.  This prevents a busy bus
     * from monopolizing interrupt time while avoiding one-callback/one-frame
     * backlog growth.  Target diagnostics record both WCET and whether the
     * bound was exhausted with additional frames still pending. */
    for(received = 0u;
        (received < budget) &&
        (HAL_CAN_GetRxFifoFillLevel(canbus->hcan, fifo) != 0u);
        received++)
    {
        CAN_RxHeaderTypeDef rx_header = {0};
        uint8_t rx_data[DATALEN] = {0};
        uint32_t std_id;
        bool is_standard;
        bool is_data;
        bool known_ams;
        bool known_cm200;
        bool parsed = false;

        if(HAL_CAN_GetRxMessage(canbus->hcan, fifo, &rx_header, rx_data) != HAL_OK)
        {
            if(fifo == CAN_RX_FIFO0)
            {
                ecu_can_note_rx0_fault();
            }
            break;
        }
        if((fifo == CAN_RX_FIFO1) && (canbus->rx1_frame_count != UINT32_MAX))
        {
            canbus->rx1_frame_count++;
        }

        is_standard = (rx_header.IDE == CAN_ID_STD);
        is_data = (rx_header.RTR == CAN_RTR_DATA);
        std_id = rx_header.StdId;
        if(is_standard && is_data &&
           ecu_ams_link_rx_isr(std_id, (uint8_t)rx_header.DLC, rx_data, HAL_GetTick()))
        {
            continue;
        }
        if(is_standard && is_data && (std_id == CANBUS_REQUEST_ID))
        {
            canbus_request_isr(canbus, (uint8_t)rx_header.DLC, rx_data);
            continue;
        }
        known_ams = (is_standard && ams_is_known_can_id(std_id));
        known_cm200 = (is_standard && cm200_is_known_can_id(std_id));

        rx_packet->id = is_standard ? std_id : rx_header.ExtId;
        memcpy(rx_packet->data, rx_data, sizeof(rx_packet->data));

        if(!is_data)
        {
            canbus->rx_remote_count++;
            if(known_ams)
            {
                ams->bad_rx_count++;
                ams_invalidate_can_frame(ams, std_id);
            }
            if(known_cm200)
            {
                cm200->bad_rx_count++;
                cm200_invalidate_can_frame(cm200, std_id);
            }
            if(known_ams || known_cm200)
            {
                canbus->rx_malformed_count++;
            }
            else
            {
                canbus->rx_ignored_count++;
            }
            ecu_data_logger_can_rx_isr(is_standard ? std_id : rx_header.ExtId,
                                       is_standard, true,
                                       (uint8_t)rx_header.DLC, rx_data,
                                       known_ams, known_cm200, false);
            continue;
        }

        if(known_ams)
        {
            parsed = ams_parse_can_frame(ams,
                                         std_id,
                                         true,
                                         (uint8_t)rx_header.DLC,
                                         rx_data,
                                         HAL_GetTick());
        }
        else if(known_cm200)
        {
            parsed = cm200_parse_can_frame(cm200,
                                           std_id,
                                           true,
                                           (uint8_t)rx_header.DLC,
                                           rx_data,
                                           HAL_GetTick());
        }

        ecu_data_logger_can_rx_isr(is_standard ? std_id : rx_header.ExtId,
                                   is_standard, false,
                                   (uint8_t)rx_header.DLC, rx_data,
                                   known_ams, known_cm200, parsed);

        if(parsed)
        {
            canbus->rx_accepted_count++;
            if(fifo == CAN_RX_FIFO0)
            {
                canbus->rx0_accepted_count++;
            }
        }
        else if(known_ams || known_cm200)
        {
            canbus->rx_malformed_count++;
        }
        else
        {
            canbus->rx_ignored_count++;
        }
    }

    return received;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
	extern app_data_t app;
	canbus_t *canbus = &app.board.canbus;

    if((canbus->hcan == NULL) || (hcan != canbus->hcan))
    {
        return;
    }

    const bool dwt_timing = stm32f767_cycle_counter_available();
    const uint32_t isr_start_cycles = dwt_timing ?
        stm32f767_cycle_counter_read() : 0u;
    const uint8_t received =
        ecu_can_drain_fifo(hcan, CAN_RX_FIFO0, CANBUS_RX_ISR_BUDGET);

    if(app.can_rx_isr_callback_count != UINT32_MAX)
    {
        app.can_rx_isr_callback_count++;
    }
    if((received >= CANBUS_RX_ISR_BUDGET) &&
       (HAL_CAN_GetRxFifoFillLevel(canbus->hcan, CAN_RX_FIFO0) != 0u) &&
       (app.can_rx_isr_budget_exhaust_count != UINT32_MAX))
    {
        app.can_rx_isr_budget_exhaust_count++;
    }
    if(dwt_timing)
    {
        const uint32_t elapsed =
            (uint32_t)(stm32f767_cycle_counter_read() - isr_start_cycles);
        app.can_rx_isr_last_cycles = elapsed;
        if(elapsed > app.can_rx_isr_max_cycles)
        {
            app.can_rx_isr_max_cycles = elapsed;
        }
    }
}

/* Passive AMS detail only. A small per-entry budget keeps protected FIFO0
 * latency low: FIFO1 stays pending while non-empty and re-enters, while the
 * NVIC services the lower-numbered RX0 vector first at equal priority. */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    (void)ecu_can_drain_fifo(hcan, CAN_RX_FIFO1, CANBUS_RX1_ISR_BUDGET);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    extern app_data_t app;

    if((app.board.canbus.hcan == NULL) || (hcan != app.board.canbus.hcan))
    {
        return;
    }

    const uint32_t error_code = HAL_CAN_GetError(hcan);
    app.can_error_code = error_code;
    /* For the log: HAL has one bit for each value of the chip's last error code. */
    static const uint32_t type[] = {HAL_CAN_ERROR_STF, HAL_CAN_ERROR_FOR, HAL_CAN_ERROR_ACK,
                                    HAL_CAN_ERROR_BR, HAL_CAN_ERROR_BD, HAL_CAN_ERROR_CRC};
    for(uint32_t lec = 1u; lec <= 6u; lec++)
    {
        if((error_code & type[lec - 1u]) != 0u) can_errors_note(&app.can_errors, lec);
    }
    /* HAL accumulates ErrorCode until explicitly reset. Consume the current
     * callback's vector now so a later RX-only callback cannot replay an old
     * mailbox-terminal TX bit against a new pending command. */
    (void)HAL_CAN_ResetError(hcan);
    const uint32_t report = canbus_tx_error_isr(&app.board.canbus, error_code);

    /* Hardware fault only for controller-level trouble: error passive,
     * bus-off and HAL state/parameter/internal errors. Single error frames
     * (stuff/form/ACK/bit/CRC LEC), error warning, and per-mailbox TX loss
     * (ALST/TERR) are normal CAN events: with automatic retransmission off,
     * the 0x0C0 command regularly loses arbitration to the CM200's lower-ID
     * broadcasts, and each of those used to zero torque (and, before the
     * fault-class split, cut CM200 power and Firmware_OK). Real link loss is
     * still caught by AMS/CM200 frame staleness and the command TX-age
     * check. RX FIFO overruns keep their own handling below. */
    const uint32_t controller_fault_bits = HAL_CAN_ERROR_EPV |
                                           HAL_CAN_ERROR_BOF |
                                           HAL_CAN_ERROR_TIMEOUT |
                                           HAL_CAN_ERROR_NOT_INITIALIZED |
                                           HAL_CAN_ERROR_NOT_READY |
                                           HAL_CAN_ERROR_NOT_STARTED |
                                           HAL_CAN_ERROR_PARAM |
                                           HAL_CAN_ERROR_INTERNAL;
    if((report & controller_fault_bits) != 0u)
    {
        app.canbus_hw_fault = true;
    }
    else if(((report & ~(HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1)) != 0u) &&
            (app.can_soft_error_count != UINT32_MAX))
    {
        app.can_soft_error_count++;
    }
    if((error_code & HAL_CAN_ERROR_RX_FOV0) != 0u)
    {
        app.can_rx_overrun_count++;
        ecu_can_note_rx0_fault();
    }
    if(((error_code & HAL_CAN_ERROR_RX_FOV1) != 0u) &&
       (app.can_rx1_overrun_count != UINT32_MAX))
    {
        app.can_rx1_overrun_count++;
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    extern app_data_t app;
    if(hcan == app.board.canbus.hcan)
        canbus_tx_complete_isr(&app.board.canbus, CAN_TX_MAILBOX0);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    extern app_data_t app;
    if(hcan == app.board.canbus.hcan)
        canbus_tx_complete_isr(&app.board.canbus, CAN_TX_MAILBOX1);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    extern app_data_t app;
    if(hcan == app.board.canbus.hcan)
        canbus_tx_complete_isr(&app.board.canbus, CAN_TX_MAILBOX2);
}

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)
{
    extern app_data_t app;
    if(hcan == app.board.canbus.hcan)
        canbus_tx_abort_isr(&app.board.canbus, CAN_TX_MAILBOX0);
}

void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)
{
    extern app_data_t app;
    if(hcan == app.board.canbus.hcan)
        canbus_tx_abort_isr(&app.board.canbus, CAN_TX_MAILBOX1);
}

void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)
{
    extern app_data_t app;
    if(hcan == app.board.canbus.hcan)
        canbus_tx_abort_isr(&app.board.canbus, CAN_TX_MAILBOX2);
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
	extern app_data_t app;
	flow_sensor_t *cool_flow = &app.board.cool_flow;

	if((htim != NULL) && (cool_flow->htim != NULL) &&
	   (htim->Instance == cool_flow->htim->Instance)){
		flow_sensor_read(cool_flow);
	}
}
/* USER CODE END 1 */
