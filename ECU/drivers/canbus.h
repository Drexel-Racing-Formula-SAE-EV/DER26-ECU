/**
 * @file canbus.h
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief 
 * @version 0.1
 * @date 2023-04-24
 * 
 * @copyright Copyright (c) 2023
 * 
 */

#ifndef __CANBUS_H_
#define __CANBUS_H_

#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "queue.h"
#include "stm32f7xx_hal.h"
#include "logic/torque/ecu_torque_clamp.h"

#define DATALEN 8
#define CANBUS_TX_TIMEOUT_MS 2u
#if (DER26_CAN_BITRATE_KBPS == 1000u) || (DER26_CAN_BITRATE_KBPS == 500u)
#define CANBUS_CM200_COMMIT_WAIT_MS 2u
#else
#define CANBUS_CM200_COMMIT_WAIT_MS 4u
#endif
#define CANBUS_AMS_FEEDBACK_PERIOD_MS 500u
#define CANBUS_TX_QUEUE_LENGTH 1u
#define CANBUS_RX_ISR_BUDGET   8u
/* FIFO1 carries only the passive AMS detail range. Drain at most this many
 * frames per entry: FIFO1 stays pending while non-empty, and on tail-chain the
 * NVIC prefers the lower-numbered RX0 vector at equal priority, so protected
 * FIFO0 traffic waits behind at most this many detail parses. */
#define CANBUS_RX1_ISR_BUDGET  2u
/* Hold after a FIFO0 overrun/receive fault before torque may be re-enabled:
 * longer than one 100-ms AMS protected bundle period. */
#define CANBUS_RX_FAULT_HOLD_MS 200u
#define CANBUS_CM200_TX_COMPLETE_TIMEOUT_MS 4u
#define CANBUS_TX_ABORT_RECONCILE_MS 10u /* expiry restarts CAN */
#define CANBUS_RESTART_PERIOD_MS 100u

typedef struct {
    uint32_t id;
    uint8_t data[DATALEN];
} canbus_packet_t;

typedef struct {
    canbus_packet_t packet;
    ecu_torque_command_contract_t torque_contract;
    bool torque_contract_valid;
} canbus_tx_request_t;

typedef struct {
    CAN_HandleTypeDef *hcan;
    CAN_TxHeaderTypeDef *tx_header;
    uint32_t tx_mailbox;
    canbus_packet_t rx_packet;
    QueueHandle_t tx_queue;
    StaticQueue_t tx_queue_control;
    uint8_t tx_queue_storage[CANBUS_TX_QUEUE_LENGTH * sizeof(canbus_tx_request_t)];
    volatile uint32_t tx_dropped_count;
    volatile uint32_t tx_replaced_count;
    volatile uint32_t rx_accepted_count;
    volatile uint32_t rx_ignored_count;
    volatile uint32_t rx_malformed_count;
    volatile uint32_t rx_remote_count;
    volatile uint32_t feedback_tx_count;
    volatile uint32_t feedback_tx_deferred_count;
    volatile uint32_t feedback_tx_error_count;
    uint32_t feedback_last_tx_tick;
    volatile uint32_t feedback_pending;
    volatile uint32_t feedback_completed;
    volatile uint32_t feedback_failed;
    volatile uint32_t link_pending; /* mailbox carrying an AMS CLI frame */
    volatile bool link_sent;
    volatile uint32_t commit_rejections;
    volatile uint32_t last_rejection_tick;
    volatile uint32_t last_rejection_reason;

    /* CM200 protected-commit mailbox-wait evidence. The wait is intentionally
     * bounded/fail-zero; DWT measurements are captured by the CAN task so
     * bench A/B testing can quantify scheduler duty instead of assuming it. */
    volatile uint32_t tx_wait_count;
    volatile uint32_t tx_wait_timeout_count;
    volatile uint32_t tx_wait_last_cycles;
    volatile uint32_t tx_wait_max_cycles;
    volatile uint32_t tx_pending_mailbox_mask;
    volatile uint32_t tx_complete_mailbox_mask;
    volatile uint32_t tx_abort_mailbox_mask;
    volatile uint32_t tx_complete_count;
    volatile uint32_t tx_abort_count;
    volatile uint32_t tx_complete_timeout_count;
    volatile uint32_t tx_unexpected_callback_count;
    /* Latched when a bounded abort-reconcile window expires without a
     * hardware terminal callback.  Once set, no further frame may be
     * enqueued because the physical outcome / CM200 rolling counter is
     * unknowable to the caller.  Cleared only by device reinitialization or
     * canbus_restart(). */
    volatile bool tx_outcome_uncertain_latched;
    volatile uint32_t tx_resend_count;
    /* Frames parsed successfully from FIFO0 (protected AMS + CM200 only). */
    volatile uint32_t rx0_accepted_count;
    /* FIFO1 (passive AMS detail range) frames drained. */
    volatile uint32_t rx1_frame_count;
    bool filters_configured;
    bool started;
} canbus_t;

void canbus_device_init(canbus_t *dev, CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *tx_header);
/* Resets and starts the CAN controller again. The caller must enable the CAN
 * interrupts after it returns true. */
bool canbus_restart(canbus_t *dev);
HAL_StatusTypeDef canbus_wait_tx_ready(canbus_t *dev, uint32_t timeout_ms);
HAL_StatusTypeDef canbus_transmit_ready(canbus_t *dev, const canbus_packet_t *packet);
HAL_StatusTypeDef canbus_transmit_ready_tracked(canbus_t *dev,
                                                const canbus_packet_t *packet,
                                                uint32_t *mailbox);
HAL_StatusTypeDef canbus_wait_tx_complete(canbus_t *dev, uint32_t mailbox,
                                          uint32_t timeout_ms);
void canbus_tx_complete_isr(canbus_t *dev, uint32_t mailbox);
void canbus_tx_abort_isr(canbus_t *dev, uint32_t mailbox);
uint32_t canbus_tx_error_isr(canbus_t *dev, uint32_t error_code);
HAL_StatusTypeDef canbus_transmit(canbus_t *dev, const canbus_packet_t *packet, uint32_t timeout_ms);
HAL_StatusTypeDef canbus_queue_tx(canbus_t *dev, const canbus_tx_request_t *request);

#endif
