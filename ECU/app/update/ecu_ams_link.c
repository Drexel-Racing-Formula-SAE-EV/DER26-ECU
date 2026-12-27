/* ecu_ams_link.c - see ecu_ams_link.h; frame formats in dfu_shared.h.
 * Author: Mahad Faisal* (2026) */
#include <stdio.h>
#include <string.h>
#include "app/update/ecu_ams_link.h"
#include "shared/boot/dfu_shared.h"

#define TEXT_RING     4096u
#define LINE_MAX_TEXT 126u  /* AMS CLI_LINESZ - 2 */
#define ANSWER_MS     600u
#define SEND_TRIES    4u
#define SENDING_MS    5000u /* longest wait for the bus to take one line */
#define QUIET_MS      8000u

static struct { volatile bool seen; volatile uint32_t tick; uint8_t d[8]; } s_fw;

static uint8_t s_ring[TEXT_RING];
static volatile uint32_t s_head, s_tail, s_lost, s_most, s_lost_total;
static volatile bool s_listening;
static bool s_synced;
static uint8_t s_expected;

static uint8_t s_tx[(LINE_MAX_TEXT / 7u) + 1u][8];
static volatile uint32_t s_tx_count, s_tx_index;
static volatile bool s_tx_restart; /* a new line replaced what was being sent */
static uint8_t s_line_id;

bool ecu_ams_link_rx_isr(uint32_t id, uint8_t dlc, const uint8_t d[8], uint32_t now_ms)
{
    if((id != DFU_CAN_ID_FW) && (id != DFU_CAN_ID_CLI_OUT))
    {
        return false;
    }
    if(dlc != 8u)
    {
        return true;
    }
    if(id == DFU_CAN_ID_FW)
    {
        memcpy(s_fw.d, d, 8u);
        s_fw.tick = now_ms;
        s_fw.seen = true;
        return true;
    }
    if(!s_listening)
    {
        return true;
    }
    if(s_synced)
    {
        s_lost += (uint8_t)(d[0] - s_expected);
        s_lost_total += (uint8_t)(d[0] - s_expected);
    }
    s_synced = true;
    s_expected = (uint8_t)(d[0] + 1u);
    for(uint32_t i = 1u; (i < 8u) && (d[i] != 0u); i++)
    {
        const uint32_t next = (s_head + 1u) % TEXT_RING;
        if(next == s_tail)
        {
            s_lost++;
            s_lost_total++;
            break;
        }
        s_ring[s_head] = d[i];
        s_head = next;
        const uint32_t used = (next + TEXT_RING - s_tail) % TEXT_RING;
        if(used > s_most) s_most = used;
    }
    return true;
}

rtos_queue_t ecu_ams_link_queue(void) { return (rtos_queue_t){s_most, TEXT_RING - 1u, s_lost_total}; }

void ecu_ams_link_tx_poll(canbus_t *canbus)
{
    if((s_tx_index >= s_tx_count) || (canbus->link_pending != 0u))
    {
        return;
    }
    /* The ECU does not retransmit in hardware, so repeat until acknowledged.
     * An acknowledgement left over from a replaced line says nothing about
     * the first piece of the new one. */
    if(s_tx_restart)
    {
        s_tx_restart = false;
        canbus->link_sent = false;
    }
    if(canbus->link_sent)
    {
        canbus->link_sent = false;
        s_tx_index++;
        if(s_tx_index >= s_tx_count)
        {
            return;
        }
    }
    canbus_packet_t packet = {0};
    packet.id = DFU_CAN_ID_CLI_IN;
    memcpy(packet.data, s_tx[s_tx_index], 8u);
    (void)canbus_send_after_torque(canbus, &packet, false);
}

static void send_line(const char *line)
{
    const uint32_t length = strnlen(line, LINE_MAX_TEXT);
    const uint32_t frames = (length + 6u) / 7u;
    /* The CAN task reads all of this and has a higher priority. */
    taskENTER_CRITICAL();
    memset(s_tx, 0, sizeof(s_tx));
    for(uint32_t i = 0u; i < frames; i++)
    {
        const uint32_t rest = length - (7u * i);
        s_tx[i][0] = (uint8_t)(i | ((uint32_t)s_line_id << 5) | ((i == (frames - 1u)) ? 0x80u : 0u));
        memcpy(&s_tx[i][1], &line[7u * i], (rest < 7u) ? rest : 7u);
    }
    s_tx_index = 0u;
    s_tx_count = frames;
    s_tx_restart = true;
    taskEXIT_CRITICAL();
}

int ecu_ams_cli(cli_t *cli, const char *line)
{
    static char out[160];
    uint32_t used = 0u;
    uint32_t tries = 1u;
    bool heard = false;

    if(line[0] == '\0')
    {
        return 0;
    }
    if(s_fw.seen && ((s_fw.d[1] & DFU_FW_CLI) == 0u))
    {
        cli_printline(cli, "This AMS build has no CLI.");
        return 1;
    }
    s_tail = s_head;
    s_lost = 0u;
    s_synced = false;
    __DMB();
    s_listening = true;
    s_line_id = (uint8_t)((s_line_id + 1u) & 3u);
    send_line(line);
    const uint32_t started = HAL_GetTick();
    uint32_t last = started;
    for(;;)
    {
        while(s_tail != s_head)
        {
            const char c = (char)s_ring[s_tail];
            s_tail = (s_tail + 1u) % TEXT_RING;
            heard = true;
            last = HAL_GetTick();
            if((c != '\n') && (used < (sizeof(out) - 1u)))
            {
                out[used++] = c;
                continue;
            }
            out[used] = '\0';
            used = 0u;
            cli_printline(cli, out);
            if(!strncmp(out, "CMD done", 8u))
            {
                s_listening = false;
                if(s_lost != 0u)
                {
                    snprintf(out, sizeof(out), "[%lu pieces of AMS output were lost]",
                             (unsigned long)s_lost);
                    cli_printline(cli, out);
                }
                return 0;
            }
        }
        if(cli->msg_pending)
        {
            break; /* the next line, for example `stop`, must not wait */
        }
        if((s_tx_index < s_tx_count) && ((HAL_GetTick() - started) < SENDING_MS))
        {
            last = HAL_GetTick(); /* busy bus: still going out, so no answer is due */
        }
        const uint32_t quiet = HAL_GetTick() - last;
        if(!heard && (quiet >= ANSWER_MS))
        {
            if(tries++ >= SEND_TRIES)
            {
                cli_printline(cli, "No answer from the AMS CLI.");
                s_listening = false;
                return 1;
            }
            send_line(line); /* same line id: the AMS will not run it twice */
            last = HAL_GetTick();
        }
        if(heard && (quiet >= QUIET_MS))
        {
            cli_printline(cli, "[AMS output stopped]");
            break;
        }
        osDelay(5u);
    }
    s_listening = false;
    return 0;
}

bool ecu_ams_running_crc(uint32_t *crc)
{
    taskENTER_CRITICAL();
    const bool known = s_fw.seen && ((HAL_GetTick() - s_fw.tick) < 5000u);
    *crc = dfu_get32(&s_fw.d[4]);
    taskEXIT_CRITICAL();
    return known;
}

bool ecu_ams_fw_text(char *out, size_t size, uint32_t *crc)
{
    uint8_t d[8];
    taskENTER_CRITICAL();
    const bool seen = s_fw.seen;
    memcpy(d, s_fw.d, sizeof(d));
    taskEXIT_CRITICAL();
    if(!seen)
    {
        (void)snprintf(out, size, "unknown");
        return false;
    }
    if(crc != NULL)
    {
        *crc = dfu_get32(&d[4]);
    }
    (void)snprintf(out, size, "crc=%08lX can_contract=V%u boot=v%u",
                   (unsigned long)dfu_get32(&d[4]), (unsigned)(d[0] >> 4),
                   (unsigned)(d[0] & 15u));
    return true;
}

bool ecu_ams_contract_mismatch(unsigned *ams_contract)
{
    *ams_contract = (unsigned)(s_fw.d[0] >> 4);
    return s_fw.seen && (*ams_contract != DFU_CAN_CONTRACT);
}

void ecu_ams_fw_print(cli_t *cli)
{
    static char out[160];
    uint8_t d[8];
    if(!s_fw.seen)
    {
        cli_printline(cli, "AMS firmware: no status on CAN (AMS off, or built without the bootloader)");
        return;
    }
    taskENTER_CRITICAL();
    memcpy(d, s_fw.d, sizeof(d));
    const uint32_t age = HAL_GetTick() - s_fw.tick;
    taskEXIT_CRITICAL();
    snprintf(out, sizeof(out), "AMS firmware: crc:%08lX boot:v%u %s backup:%s cli:%s age:%lums",
             (unsigned long)dfu_get32(&d[4]), (unsigned)(d[0] & 15u),
             ((d[1] & DFU_FW_CONFIRMED) != 0u) ? "confirmed" : "NOT CONFIRMED YET",
             ((d[1] & DFU_FW_BACKUP) != 0u) ? "yes" : "no",
             ((d[1] & DFU_FW_CLI) == 0u) ? "none" :
             ((d[1] & DFU_FW_CLI_FULL) != 0u) ? "full" : "read-only", (unsigned long)age);
    cli_printline(cli, out);
    snprintf(out, sizeof(out), "  last update: %s (event %u)", dfu_event_str((uint32_t)d[1] >> 4),
             (unsigned)d[2] | ((unsigned)d[3] << 8));
    cli_printline(cli, out);
    if((d[0] >> 4) != DFU_CAN_CONTRACT)
    {
        snprintf(out, sizeof(out), "  WARNING: AMS speaks CAN contract V%u, ECU V%u. Update both boards.",
                 (unsigned)(d[0] >> 4), (unsigned)DFU_CAN_CONTRACT);
        cli_printline(cli, out);
    }
}
