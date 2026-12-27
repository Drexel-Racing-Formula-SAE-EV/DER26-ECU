/* ecu_ams_flash.c - see ecu_ams_flash.h. Author: Mahad Faisal* (2026) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app/update/ecu_ams_flash.h"
#include "shared/boot/dfu_link.h"
#include "app/update/ecu_ams_link.h"
#include "app/update/dfu_sender.h"
#include "drivers/ams_link/ams.h"
#include "app/logging/ecu_data_logger.h"

#define AMS_IMAGE        ((const uint8_t *)DFU_ECU_IMAGE_ADDR)
#define TX_TIMEOUT_MS    10u
#define AMS_START_WAIT_MS 25000u /* it confirms about 5 s after a healthy start */
#define RELAY_IDLE_MS     30000u
#define RELAY_RING        1024u

static cli_t *s_cli;
static char s_line[128];

static bool image_ok(cli_t *cli)
{
    const dfu_header_t *h = (const dfu_header_t *)(const void *)AMS_IMAGE;
    const dfu_result_t result = dfu_image_check(AMS_IMAGE, DFU_BOARD_AMS);
    if(result != DFU_OK)
    {
        snprintf(s_line, sizeof(s_line), "No usable AMS image at 0x%08lX: %s",
                 (unsigned long)DFU_ECU_IMAGE_ADDR, dfu_result_str(result));
        cli_printline(cli, s_line);
        return false;
    }
    snprintf(s_line, sizeof(s_line), "AMS image: %.35s | %lu bytes | crc %08lX | %uS | profile %u",
             h->version, (unsigned long)h->payload_size, (unsigned long)h->payload_crc,
             (unsigned)h->series_cells, (unsigned)(h->build_profile & ~DFU_PROFILE_HEALTHY_MARK));
    cli_printline(cli, s_line);
    if(h->series_cells != AMS_TOTAL_CELL_COUNT)
    {
        snprintf(s_line, sizeof(s_line), "Refused: image is for %uS, this ECU is built for %uS",
                 (unsigned)h->series_cells, (unsigned)AMS_TOTAL_CELL_COUNT);
        cli_printline(cli, s_line);
        return false;
    }
    return true;
}

int ecu_ams_image_print(cli_t *cli)
{
    return image_ok(cli) ? 0 : 1;
}

bool ecu_ams_flash_agreed(cli_t *cli, bool yes)
{
    uint32_t running;
    if(yes || !ecu_ams_running_crc(&running) || !image_ok(cli))
    {
        return true; /* agreed, AMS unknown or dead, or ecu_ams_flash() reports it */
    }
    if(running == ((const dfu_header_t *)(const void *)AMS_IMAGE)->payload_crc)
    {
        cli_printline(cli, "The AMS already runs this image. `ams flash yes` installs it again.");
        return false;
    }
    snprintf(s_line, sizeof(s_line), "The AMS runs a DIFFERENT image now: crc %08lX", (unsigned long)running);
    cli_printline(cli, s_line);
    cli_printline(cli, "The stored one may be older. `ams flash yes` replaces it.");
    return false;
}

/* ---- private CAN1 access while the scheduler is stopped ------------- */
static bool can_take_over(void)
{
    const uint32_t start = HAL_GetTick();
    HAL_NVIC_DisableIRQ(CAN1_TX_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_SCE_IRQn);
    CAN1->IER = 0u;
    CAN1->TSR = CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2;
    CAN1->MCR = CAN_MCR_INRQ;
    while((CAN1->MSR & CAN_MSR_INAK) == 0u)
    {
        if((HAL_GetTick() - start) > 20u) return false;
    }
    /* Bit timing is kept. Bank 0: DFU replies, AMS heartbeat, AMS firmware status. */
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R = 0u;
    CAN1->FM1R |= 1u;
    CAN1->FS1R &= ~1u;
    CAN1->FFA1R &= ~1u;
    CAN1->sFilterRegister[0].FR1 = (DFU_CAN_ID_REPLY << 5) | (AMS_LOGGER_CAN_ID_HEARTBEAT << 21);
    CAN1->sFilterRegister[0].FR2 = (DFU_CAN_ID_FW << 5) | (DFU_CAN_ID_FW << 21);
    CAN1->FA1R = 1u;
    CAN1->FMR &= ~CAN_FMR_FINIT;
    /* Retransmission on (normal ECU traffic runs with it off). */
    CAN1->MCR = CAN_MCR_ABOM | CAN_MCR_TXFP;
    while((CAN1->MSR & CAN_MSR_INAK) != 0u)
    {
        if((HAL_GetTick() - start) > 200u) return false;
    }
    while((CAN1->RF0R & CAN_RF0R_FMP0) != 0u)
    {
        CAN1->RF0R = CAN_RF0R_RFOM0;
        while((CAN1->RF0R & CAN_RF0R_RFOM0) != 0u) { }
    }
    return true;
}

static bool can_send(uint32_t id, const uint8_t d[8])
{
    const uint32_t start = HAL_GetTick();
    ecu_watchdog_refresh();
    CAN1->TSR = CAN_TSR_RQCP0;
    CAN1->sTxMailBox[0].TDTR = 8u;
    CAN1->sTxMailBox[0].TDLR = dfu_get32(d);
    CAN1->sTxMailBox[0].TDHR = dfu_get32(&d[4]);
    CAN1->sTxMailBox[0].TIR = (id << CAN_TI0R_STID_Pos) | CAN_TI0R_TXRQ;
    while((CAN1->TSR & CAN_TSR_RQCP0) == 0u)
    {
        if((HAL_GetTick() - start) > TX_TIMEOUT_MS)
        {
            CAN1->TSR = CAN_TSR_ABRQ0;
            while((CAN1->TSR & CAN_TSR_TME0) == 0u)
            {
                if((HAL_GetTick() - start) > (2u * TX_TIMEOUT_MS)) return false;
            }
            return false;
        }
    }
    return (CAN1->TSR & CAN_TSR_TXOK0) != 0u;
}

static bool can_receive(uint32_t *id, uint8_t d[8], uint32_t timeout_ms)
{
    const uint32_t start = HAL_GetTick();
    for(;;)
    {
        ecu_watchdog_refresh();
        if((CAN1->RF0R & CAN_RF0R_FMP0) != 0u)
        {
            *id = CAN1->sFIFOMailBox[0].RIR >> CAN_RI0R_STID_Pos;
            dfu_put32(d, CAN1->sFIFOMailBox[0].RDLR);
            dfu_put32(&d[4], CAN1->sFIFOMailBox[0].RDHR);
            CAN1->RF0R = CAN_RF0R_RFOM0;
            while((CAN1->RF0R & CAN_RF0R_RFOM0) != 0u) { }
            return true;
        }
        if((HAL_GetTick() - start) >= timeout_ms)
        {
            return false;
        }
    }
}

static bool s_relay; /* the PC tool, not a terminal, is reading */

static void link_send(uint8_t type, const void *payload, uint8_t length)
{
    static uint8_t frame[DFU_LINK_MAX_PAYLOAD + DFU_LINK_OVERHEAD];
    const size_t size = dfu_link_pack(frame, type, payload, length);
    ecu_watchdog_refresh();
    (void)HAL_UART_Transmit(s_cli->huart, frame, (uint16_t)size, 100u);
    ecu_watchdog_refresh();
}

static void say(const char *text)
{
    if(s_relay)
    {
        link_send(DFU_LINK_TEXT, text, (uint8_t)strnlen(text, DFU_LINK_MAX_PAYLOAD));
        return;
    }
    ecu_watchdog_refresh();
    snprintf(s_line, sizeof(s_line), "%s", text);
    cli_printline(s_cli, s_line);
    ecu_watchdog_refresh();
}

static void progress(const char *stage, uint32_t percent)
{
    char text[80];
    if(s_relay)
    {
        say(stage);
        return;
    }
    snprintf(text, sizeof(text), "  %s %lu%%", stage, (unsigned long)percent);
    say(text);
}

static uint32_t tick(void) { return HAL_GetTick(); }

typedef enum { AMS_CONFIRMED = 0, AMS_RUNNING, AMS_SILENT, AMS_OTHER_IMAGE } ams_outcome_t;

/* The AMS confirms an image itself once its tasks are healthy and its frames
 * are acknowledged, so wait for that instead of the first heartbeat. */
static ams_outcome_t wait_confirmed(uint32_t payload_crc)
{
    const uint32_t start = HAL_GetTick();
    ams_outcome_t outcome = AMS_SILENT;
    uint32_t id;
    uint8_t d[8];
    while((HAL_GetTick() - start) < AMS_START_WAIT_MS)
    {
        if(!can_receive(&id, d, 100u))
        {
            continue;
        }
        if((id == DFU_CAN_ID_FW) && (dfu_get32(&d[4]) != payload_crc))
        {
            outcome = AMS_OTHER_IMAGE;
        }
        else if(id == DFU_CAN_ID_FW)
        {
            outcome = AMS_RUNNING;
            if((d[1] & DFU_FW_CONFIRMED) != 0u)
            {
                return AMS_CONFIRMED;
            }
        }
        else if((id == AMS_LOGGER_CAN_ID_HEARTBEAT) && (outcome == AMS_SILENT))
        {
            outcome = AMS_RUNNING;
        }
    }
    return outcome;
}

static void say_outcome(ams_outcome_t outcome)
{
    static const char *const text[] = {
        "DONE: the AMS is running this firmware and has confirmed it.",
        "WARNING: the AMS started but has not confirmed itself. Check `ams fw`.",
        "WARNING: no AMS on CAN. If it keeps crashing it restores the old firmware.",
        "WARNING: the AMS is running a different image: the new one was rolled back."};
    say(text[outcome]);
}

/* ---- PC <-> ECU <-> AMS relay --------------------------------------- */
static uint8_t s_ring[RELAY_RING];
static uint32_t s_ring_tail;
static dfu_link_rx_t s_link;

/* The CLI's interrupt receiver would lose bytes while CAN is being served. */
static void serial_take_over(void)
{
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;
    USART3->CR1 &= ~USART_CR1_UE;
    USART3->CR1 &= ~(USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE);
    DMA1_Stream1->CR = 0u;
    while((DMA1_Stream1->CR & DMA_SxCR_EN) != 0u) { }
    DMA1->LIFCR = 0x3Du << 6;
    DMA1_Stream1->PAR = (uint32_t)&USART3->RDR;
    DMA1_Stream1->M0AR = (uint32_t)s_ring;
    DMA1_Stream1->NDTR = RELAY_RING;
    DMA1_Stream1->CR = (4u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_EN;
    USART3->CR3 = (USART3->CR3 & ~USART_CR3_EIE) | USART_CR3_DMAR | USART_CR3_OVRDIS;
    USART3->CR1 |= USART_CR1_UE;
    s_ring_tail = 0u;
    s_link.have = 0u;
}

static uint32_t s_baud = DFU_BAUD_DEFAULT;

static void relay_baud(uint32_t baud)
{
    const uint32_t start = HAL_GetTick();
    while(((USART3->ISR & USART_ISR_TC) == 0u) && ((HAL_GetTick() - start) < 5u)) { }
    USART3->CR1 &= ~USART_CR1_UE;
    USART3->BRR = (HAL_RCC_GetPCLK1Freq() + (baud / 2u)) / baud;
    USART3->CR1 |= USART_CR1_UE;
    s_link.have = 0u;
    s_baud = baud;
}

static bool link_poll(void)
{
    while(s_ring_tail != ((RELAY_RING - DMA1_Stream1->NDTR) % RELAY_RING))
    {
        const uint8_t byte = s_ring[s_ring_tail];
        s_ring_tail = (s_ring_tail + 1u) % RELAY_RING;
        if(dfu_link_feed(&s_link, byte))
        {
            return true;
        }
    }
    return false;
}

static uint32_t command_timeout(uint8_t command)
{
    switch(command)
    {
        case DFU_CMD_BEGIN:    return 12000u;
        case DFU_CMD_END:      return 3000u;
        case DFU_CMD_INSTALL:  return 40000u;
        case DFU_CMD_ROLLBACK: return 60000u;
        case DFU_CMD_RUN:      return 200u;
        default:               return 1000u;
    }
}

static void relay(const dfu_sender_io_t *io)
{
    uint32_t last = HAL_GetTick();
    uint32_t expected_crc = 0u;
    serial_take_over();
    say("ECU relay ready");
    while((HAL_GetTick() - last) < RELAY_IDLE_MS)
    {
        uint8_t reply[8] = {0};
        dfu_result_t result;
        uint8_t *const payload = &s_link.buffer[3];
        ecu_watchdog_refresh();
        if((s_baud != DFU_BAUD_DEFAULT) && ((HAL_GetTick() - last) >= DFU_BAUD_IDLE_MS))
        {
            relay_baud(DFU_BAUD_DEFAULT); /* the PC could not follow */
        }
        if(!link_poll())
        {
            continue;
        }
        const uint8_t cmd = payload[0];
        if((s_link.buffer[1] == DFU_LINK_CMD) && (s_link.buffer[2] == 8u) && (cmd == DFU_CMD_BAUD))
        {
            const uint32_t baud = dfu_get32(&payload[4]);
            const bool ok = (baud >= DFU_BAUD_DEFAULT) && (baud <= DFU_BAUD_MAX);
            reply[0] = DFU_CMD_BAUD | 0x80u;
            reply[3] = ok ? DFU_OK : DFU_ERR_SIZE;
            link_send(DFU_LINK_REPLY, reply, 8u);
            if(ok) relay_baud(baud);
            last = HAL_GetTick();
            continue;
        }
        if((s_link.buffer[1] == DFU_LINK_WRITE) && (s_link.buffer[2] == (8u + DFU_BLOCK_SIZE)))
        {
            result = dfu_sender_block(io, (uint32_t)payload[1] | ((uint32_t)payload[2] << 8),
                                      &payload[8], reply);
            reply[1] = payload[1];
            reply[2] = payload[2];
        }
        else if((s_link.buffer[1] == DFU_LINK_CMD) && (s_link.buffer[2] == 8u))
        {
            if((cmd == DFU_CMD_ENTER) || (cmd == DFU_CMD_RESCUE))
            {
                result = dfu_sender_enter(io, AMS_LOGGER_CAN_ID_HEARTBEAT,
                                          cmd == DFU_CMD_RESCUE, reply);
            }
            else
            {
                if((cmd == DFU_CMD_INSTALL) || (cmd == DFU_CMD_ROLLBACK))
                {
                    expected_crc = dfu_get32(&payload[4]);
                }
                result = dfu_sender_command(io, payload, command_timeout(cmd), 3u, reply);
            }
        }
        else
        {
            continue;
        }
        reply[0] = (uint8_t)(((cmd == DFU_CMD_RESCUE) ? DFU_CMD_ENTER : cmd) | 0x80u);
        reply[3] = (uint8_t)result;
        link_send(DFU_LINK_REPLY, reply, 8u);
        last = HAL_GetTick();
        if(cmd == DFU_CMD_RUN)
        {
            if(expected_crc != 0u)
            {
                const uint8_t outcome = (uint8_t)wait_confirmed(expected_crc);
                say_outcome((ams_outcome_t)outcome);
                link_send(DFU_LINK_RESULT, &outcome, 1u);
            }
            return;
        }
    }
    say("ECU relay: no data for 30 s, giving up");
}

void ecu_update_close_log(cli_t *cli)
{
    ecu_data_logger_diag_t diag;
    const uint32_t start = HAL_GetTick();
    ecu_data_logger_get_diag(&diag);
    if(!diag.active && !diag.files_open)
    {
        return;
    }
    cli_printline(cli, "Closing the SD log...");
    (void)ecu_data_logger_request_stop();
    do
    {
        osDelay(20u);
        ecu_data_logger_get_diag(&diag);
    } while((diag.active || diag.files_open) && ((HAL_GetTick() - start) < 3000u));
}

bool ecu_update_refused(app_data_t *data)
{
    const cm200_t *const inverter = &data->board.cm200;
    if(data->rtd_mode == RTD_ENABLED)
    {
        cli_printline(&data->board.cli, "Refused: ready-to-drive is on. Turn it off first.");
        return true;
    }
    if(inverter->frame[CM200_FRAME_MOTOR_POSITION].valid &&
       !inverter->frame[CM200_FRAME_MOTOR_POSITION].stale && (abs(inverter->motor_speed_rpm) > 50))
    {
        cli_printline(&data->board.cli, "Refused: the motor is turning.");
        return true;
    }
    return false;
}

static dfu_result_t run_stored(const dfu_sender_io_t *io, ecu_ams_flash_mode_t mode)
{
    uint32_t crc = ((const dfu_header_t *)(const void *)AMS_IMAGE)->payload_crc;
    const uint32_t start = HAL_GetTick();
    const dfu_result_t result = (mode == ECU_AMS_FLASH_ROLLBACK) ?
        dfu_sender_rollback(io, AMS_LOGGER_CAN_ID_HEARTBEAT, &crc) :
        dfu_sender_run(io, AMS_IMAGE, AMS_LOGGER_CAN_ID_HEARTBEAT,
                       mode == ECU_AMS_FLASH_RESCUE);
    if(result == DFU_OK)
    {
        char text[80];
        snprintf(text, sizeof(text), "Installed in %lu s. Waiting for the AMS to confirm...",
                 (unsigned long)((HAL_GetTick() - start) / 1000u));
        say(text);
        say_outcome(wait_confirmed(crc));
    }
    return result;
}

int ecu_ams_flash(app_data_t *data, ecu_ams_flash_mode_t mode)
{
    static const dfu_sender_io_t io = {can_send, can_receive, tick, progress};
    s_cli = &data->board.cli;

    if(((mode == ECU_AMS_FLASH_STORED) || (mode == ECU_AMS_FLASH_RESCUE)) && !image_ok(s_cli))
    {
        return 1;
    }
    if(ecu_update_refused(data))
    {
        return 1;
    }

    ecu_update_close_log(s_cli);
    /* The log took a moment: the car may no longer be parked. */
    if(ecu_update_refused(data))
    {
        return 1;
    }

    /* From here the ECU does nothing else. With the scheduler stopped, the
     * supervisor cannot raise Firmware_OK, MTR_EN or Cascadia_ON again, and
     * this function owns the watchdog until the reset below. */
    vTaskSuspendAll();
    ecu_force_safe_outputs();
    /* The relay receives by DMA, and the restart marker must reach the RAM the
     * bootloader reads. This path always ends in a reset. */
    SCB_DisableDCache();
    say("ECU outputs off. Updating the AMS...");
    if(!can_take_over())
    {
        say("FAILED: CAN controller did not respond.");
    }
    else if(mode == ECU_AMS_FLASH_USB)
    {
        s_relay = true;
        relay(&io);
    }
    else
    {
        const dfu_result_t result = run_stored(&io, mode);
        if(result != DFU_OK)
        {
            snprintf(s_line, sizeof(s_line), "FAILED: %s", dfu_result_str(result));
            cli_printline(s_cli, s_line);
            if(result == DFU_ERR_REFUSED)
            {
                say("Pack current is above 5 A, or the AMS has no bootloader (AMS-first-install.bin).");
            }
            else if((result != DFU_ERR_NO_AMS) && (result != DFU_ERR_NO_BACKUP))
            {
                say("The AMS still has a working firmware or is waiting in its bootloader. Run it again.");
            }
        }
    }
    ecu_force_safe_outputs();
    say("ECU restarting.");
    __disable_irq();
    dfu_mark_clean_restart();
    __DSB();
    NVIC_SystemReset();
    return 0;
}
