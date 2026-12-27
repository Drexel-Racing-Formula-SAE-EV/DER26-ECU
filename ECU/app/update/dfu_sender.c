/* dfu_sender.c - see dfu_sender.h. Every command is safe to repeat. Author: Mahad Faisal* (2026) */
#include "app/update/dfu_sender.h"
#include <string.h>

#define DFU_ASK_MS             1500u  /* the application, then its interrupt */
#define DFU_POWER_CYCLE_MS     30000u
#define DFU_ENTER_PERIOD_MS    20u    /* well inside the 300 ms boot window */
#define DFU_BLOCK_RETRIES      25u
#define DFU_COMMAND_TRIES      10u

static uint32_t s_heartbeats;

static bool wait_reply(const dfu_sender_io_t *io, uint8_t command, uint32_t timeout_ms,
                       uint32_t heartbeat_id, uint8_t out[8])
{
    const uint32_t start = io->now_ms();
    for(;;)
    {
        const uint32_t elapsed = io->now_ms() - start;
        uint32_t id;
        if((elapsed >= timeout_ms) || !io->receive(&id, out, timeout_ms - elapsed))
        {
            return false;
        }
        if(id == heartbeat_id)
        {
            s_heartbeats++;
        }
        else if((id == DFU_CAN_ID_REPLY) && (out[0] == (command | 0x80u)))
        {
            return true;
        }
    }
}

dfu_result_t dfu_sender_command(const dfu_sender_io_t *io, const uint8_t cmd[8],
                                uint32_t timeout_ms, uint32_t tries, uint8_t reply[8])
{
    bool sent = false;
    while(tries-- != 0u)
    {
        if(io->send(DFU_CAN_ID_CMD, cmd))
        {
            sent = true;
            if(wait_reply(io, cmd[0], timeout_ms, 0u, reply))
            {
                return (dfu_result_t)reply[3];
            }
        }
    }
    return sent ? DFU_ERR_TIMEOUT : DFU_ERR_BUS;
}

static dfu_result_t command(const dfu_sender_io_t *io, const uint8_t cmd[8],
                            uint32_t timeout_ms, uint32_t tries)
{
    uint8_t reply[8];
    return dfu_sender_command(io, cmd, timeout_ms, tries, reply);
}

static bool ask(const dfu_sender_io_t *io, uint8_t kind, uint32_t duration_ms,
                uint32_t heartbeat_id, uint8_t reply[8])
{
    const uint8_t cmd[8] = {kind, 'D', 'F', 'U', DFU_BOARD_AMS, 0u, DFU_PROTO_VERSION, 0u};
    const uint32_t start = io->now_ms();
    s_heartbeats = 0u;
    while((io->now_ms() - start) < duration_ms)
    {
        (void)io->send(DFU_CAN_ID_CMD, cmd);
        if(wait_reply(io, DFU_CMD_ENTER, DFU_ENTER_PERIOD_MS, heartbeat_id, reply))
        {
            return true;
        }
    }
    return false;
}

dfu_result_t dfu_sender_enter(const dfu_sender_io_t *io, uint32_t heartbeat_id,
                              bool rescue, uint8_t reply[8])
{
    bool found = !rescue && ask(io, DFU_CMD_ENTER, DFU_ASK_MS, heartbeat_id, reply);
    if(!found)
    {
        io->progress("forcing the AMS into its bootloader", 0u);
        found = ask(io, DFU_CMD_RESCUE, DFU_ASK_MS, heartbeat_id, reply);
    }
    if(!found)
    {
        if(s_heartbeats != 0u)
        {
            return DFU_ERR_REFUSED; /* running, but knows neither request */
        }
        io->progress("AMS not answering: POWER-CYCLE THE AMS NOW (30 s)", 0u);
        found = ask(io, DFU_CMD_RESCUE, DFU_POWER_CYCLE_MS, heartbeat_id, reply);
    }
    if(!found)
    {
        return (s_heartbeats != 0u) ? DFU_ERR_REFUSED : DFU_ERR_NO_AMS;
    }
    return (reply[1] == DFU_PROTO_VERSION) ? DFU_OK : DFU_ERR_STATE;
}

dfu_result_t dfu_sender_block(const dfu_sender_io_t *io, uint32_t block,
                              const uint8_t *data, uint8_t in[8])
{
    uint8_t frame[8];
    uint32_t missing = UINT32_MAX;
    dfu_result_t last = DFU_ERR_TIMEOUT;
    const uint32_t crc = dfu_crc32(0u, data, DFU_BLOCK_SIZE);
    for(uint32_t attempt = 0u; attempt < DFU_BLOCK_RETRIES; attempt++)
    {
        for(uint32_t i = 0u; i < DFU_FRAMES_PER_BLOCK; i++)
        {
            if((missing & (1u << i)) != 0u)
            {
                frame[0] = (uint8_t)(((block & 7u) << 5) | i);
                memcpy(&frame[1], &data[i * DFU_BYTES_PER_FRAME], DFU_BYTES_PER_FRAME);
                (void)io->send(DFU_CAN_ID_DATA, frame);
            }
        }
        missing = 0u; /* after a lost reply, ask again before resending */
        frame[0] = DFU_CMD_WRITE;
        frame[1] = (uint8_t)block;
        frame[2] = (uint8_t)(block >> 8);
        frame[3] = 0u;
        dfu_put32(&frame[4], crc);
        if(!io->send(DFU_CAN_ID_CMD, frame))
        {
            last = DFU_ERR_BUS;
            continue;
        }
        if(!wait_reply(io, DFU_CMD_WRITE, 100u, 0u, in) ||
           (in[1] != frame[1]) || (in[2] != frame[2]))
        {
            last = DFU_ERR_TIMEOUT;
            continue;
        }
        last = (dfu_result_t)in[3];
        if(last == DFU_ERR_MISSING)
        {
            missing = dfu_get32(&in[4]);
        }
        else if(last == DFU_ERR_BLOCK_CRC)
        {
            missing = UINT32_MAX;
        }
        else
        {
            return last;
        }
    }
    return last;
}

dfu_result_t dfu_sender_run(const dfu_sender_io_t *io, const uint8_t *image,
                            uint32_t heartbeat_id, bool rescue)
{
    const dfu_header_t *h = (const dfu_header_t *)(const void *)image;
    const uint32_t size = DFU_HEADER_SIZE + h->payload_size;
    uint8_t cmd[8] = {0};
    uint8_t reply[8];
    uint8_t data[DFU_BLOCK_SIZE];
    dfu_result_t result;

    io->progress("waiting for AMS bootloader", 0u);
    result = dfu_sender_enter(io, heartbeat_id, rescue, reply);
    if(result != DFU_OK) return result;

    io->progress("erasing", 0u);
    dfu_put32(&cmd[4], h->payload_crc);
    cmd[0] = DFU_CMD_BEGIN;
    cmd[1] = (uint8_t)size;
    cmd[2] = (uint8_t)(size >> 8);
    cmd[3] = (uint8_t)(size >> 16);
    result = command(io, cmd, 12000u, DFU_COMMAND_TRIES);
    if(result != DFU_OK) return result;

    const uint32_t blocks = (size + DFU_BLOCK_SIZE - 1u) / DFU_BLOCK_SIZE;
    uint32_t shown = 0u;
    for(uint32_t block = 0u; block < blocks; block++)
    {
        const uint32_t offset = block * DFU_BLOCK_SIZE;
        const uint32_t length = ((size - offset) < DFU_BLOCK_SIZE) ? (size - offset) : DFU_BLOCK_SIZE;
        memset(data, 0xFF, sizeof(data));
        memcpy(data, image + offset, length);
        result = dfu_sender_block(io, block, data, reply);
        if(result != DFU_OK) return result;
        const uint32_t percent = ((block + 1u) * 100u) / blocks;
        if(percent >= (shown + 10u))
        {
            shown = percent - (percent % 10u);
            io->progress("sending", shown);
        }
    }

    io->progress("verifying", 100u);
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = DFU_CMD_END;
    result = command(io, cmd, 3000u, DFU_COMMAND_TRIES);
    if(result != DFU_OK) return result;

    io->progress("installing (safe to lose power)", 100u);
    cmd[0] = DFU_CMD_INSTALL;
    dfu_put32(&cmd[4], h->payload_crc);
    result = command(io, cmd, 40000u, DFU_COMMAND_TRIES);
    if(result != DFU_OK) return result;

    memset(cmd, 0, sizeof(cmd));
    cmd[0] = DFU_CMD_RUN;
    (void)command(io, cmd, 200u, DFU_COMMAND_TRIES); /* it may already have restarted */
    return DFU_OK;
}

dfu_result_t dfu_sender_rollback(const dfu_sender_io_t *io, uint32_t heartbeat_id,
                                 uint32_t *crc)
{
    uint8_t cmd[8] = {DFU_CMD_INFO, 1u};
    uint8_t reply[8];
    dfu_result_t result = dfu_sender_enter(io, heartbeat_id, false, reply);
    if(result != DFU_OK) return result;
    result = dfu_sender_command(io, cmd, 1000u, DFU_COMMAND_TRIES, reply);
    if(result != DFU_OK) return result;
    *crc = dfu_get32(&reply[4]);
    if(*crc == 0u)
    {
        result = DFU_ERR_NO_BACKUP;
    }
    else
    {
        io->progress("restoring the previous firmware (safe to lose power)", 0u);
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = DFU_CMD_ROLLBACK;
        dfu_put32(&cmd[4], *crc);
        result = command(io, cmd, 60000u, DFU_COMMAND_TRIES);
    }
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = DFU_CMD_RUN;
    (void)command(io, cmd, 200u, DFU_COMMAND_TRIES);
    return result;
}
