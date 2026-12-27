/* sd_card_sim.c - see the header. Author: Mahad Faisal* (2026) */
#include "storage/sd_card_sim.h"

#include <string.h>

#include "main.h"

sd_sim_t sd_sim;
uint32_t sd_sim_ms;
uint8_t sd_sim_blocks[SD_SIM_BLOCKS][512];

static uint8_t out[600];
static unsigned out_n, out_i;
static uint8_t cmd[6];
static unsigned cmd_n;
static uint8_t data[515];
static unsigned data_n;
static enum { IDLE, WAIT_TOKEN, DATA } state;
static bool multi, reading, selected, app_cmd, ready;
static uint32_t block;
static uint32_t bytes;

static uint8_t crc7(const uint8_t *p, unsigned n)
{
    unsigned crc = 0u;
    for(unsigned i = 0u; i < (n * 8u); i++)
    {
        const unsigned bit = (p[i / 8u] >> (7u - (i % 8u))) & 1u;
        crc = ((crc << 1) & 0x7Fu) ^ (((crc >> 6) ^ bit) ? 0x09u : 0u);
    }
    return (uint8_t)crc;
}

static uint16_t crc16(const uint8_t *p, unsigned n)
{
    uint32_t crc = 0u;
    for(unsigned i = 0u; i < n; i++)
    {
        crc ^= (uint32_t)p[i] << 8;
        for(unsigned k = 0u; k < 8u; k++) crc = (crc << 1) ^ ((crc & 0x8000u) ? 0x11021u : 0u);
    }
    return (uint16_t)crc;
}

static void put(uint8_t b) { if(out_n < sizeof(out)) out[out_n++] = b; }

static void put_block(const uint8_t *p, unsigned n, bool flip)
{
    const uint16_t crc = crc16(p, n);
    put(0xFFu); put(0xFEu);
    const unsigned at = out_n;
    for(unsigned i = 0u; i < n; i++) put(p[i]);
    if(flip) out[at + (n / 3u)] ^= 0x10u;
    put((uint8_t)(crc >> 8)); put((uint8_t)crc);
}

static void read_next(void)
{
    sd_sim.reads++;
    put_block(sd_sim_blocks[block % SD_SIM_BLOCKS], 512u, sd_sim.reads == sd_sim.flip_read);
    block++;
}

static void command(void)
{
    const uint8_t c = cmd[0] & 0x3Fu;
    const uint32_t arg = ((uint32_t)cmd[1] << 24) | ((uint32_t)cmd[2] << 16) |
                         ((uint32_t)cmd[3] << 8) | cmd[4];
    const uint8_t idle = ready ? 0u : 1u;
    const bool app = app_cmd;
    app_cmd = false;
    out_n = out_i = 0u;
    put(0xFFu);
    if((sd_sim.crc_on || (c == 0u) || (c == 8u)) &&
       (cmd[5] != (uint8_t)((crc7(cmd, 5u) << 1) | 1u)))
    {
        sd_sim.crc_errors++;
        put((uint8_t)(0x08u | idle));
        return;
    }
    state = IDLE;
    switch(c)
    {
    case 0: ready = false; reading = false; sd_sim.crc_on = false; put(1u); break;
    case 8: put(1u); put(0u); put(0u); put(1u); put(0xAAu); break;
    case 55: app_cmd = true; put(idle); break;
    case 41: if(app) ready = true; put(app ? 0u : 4u); break;
    case 58: put(idle); put(0xC0u); put(0xFFu); put(0x80u); put(0u); break;
    case 59:
        if(sd_sim.no_crc_command) { put((uint8_t)(4u | idle)); break; }
        sd_sim.crc_on = (arg & 1u) != 0u; put(idle); break;
    case 9:
    {
        uint8_t csd[16] = {0x40u, 0x0Eu, 0x00u, 0x32u, 0x5Bu, 0x59u};
        const uint32_t size = (SD_SIM_BLOCKS / 1024u) - 1u;
        csd[7] = (uint8_t)(size >> 16); csd[8] = (uint8_t)(size >> 8); csd[9] = (uint8_t)size;
        put(0u); put_block(csd, 16u, false); break;
    }
    case 12: reading = false; put(0xFFu); put(0u); break;
    case 17: block = arg; put(0u); read_next(); break;
    case 18: block = arg; reading = true; put(0u); read_next(); break;
    case 23: put(app ? 0u : 4u); break;
    case 24: block = arg; multi = false; state = WAIT_TOKEN; put(0u); break;
    case 25: block = arg; multi = true; state = WAIT_TOKEN; put(0u); break;
    default: put(app ? 0u : (uint8_t)(4u | idle)); break;
    }
}

static void block_done(void)
{
    sd_sim.writes++;
    if(sd_sim.writes == sd_sim.flip_write) data[100] ^= 0x04u;
    out_n = out_i = 0u;
    state = multi ? WAIT_TOKEN : IDLE;
    if(sd_sim.crc_on && (crc16(data, 512u) != (uint16_t)((data[512] << 8) | data[513])))
    {
        sd_sim.crc_errors++;
        put(0xEBu);
        return;
    }
    if((sd_sim.refuse_count != 0u) && (sd_sim.writes >= sd_sim.refuse_from) &&
       (sd_sim.writes < (sd_sim.refuse_from + sd_sim.refuse_count)))
    {
        put(0xEDu); /* write error */
        return;
    }
    memcpy(sd_sim_blocks[block % SD_SIM_BLOCKS], data, 512u);
    block++;
    put(0xE5u); put(0x00u); put(0x00u); /* accepted, then busy */
}

static uint8_t transfer(uint8_t in)
{
    if((++bytes % 1500u) == 0u) sd_sim_ms++; /* 13.5 MHz */
    if(sd_sim.absent || !selected) return 0xFFu;
    if(sd_sim.busy) return 0x00u;
    uint8_t answer = 0xFFu;
    if(out_i < out_n) answer = out[out_i++];
    else if(reading) { out_n = out_i = 0u; read_next(); }

    if(state == DATA)
    {
        data[data_n++] = in;
        if(data_n == 514u) block_done();
    }
    else if((state == WAIT_TOKEN) && (in == (multi ? 0xFCu : 0xFEu))) { state = DATA; data_n = 0u; }
    else if((state == WAIT_TOKEN) && multi && (in == 0xFDu)) state = IDLE;
    else if((cmd_n != 0u) || ((in & 0xC0u) == 0x40u))
    {
        cmd[cmd_n++] = in;
        if(cmd_n == 6u) { cmd_n = 0u; command(); }
    }
    return answer;
}

void sd_sim_reset(void)
{
    memset(&sd_sim, 0, sizeof(sd_sim));
    bytes = 0u;
    out_n = out_i = cmd_n = data_n = 0u;
    state = IDLE;
    multi = reading = selected = app_cmd = ready = false;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *tx,
                                          uint8_t *rx, uint16_t size, uint32_t timeout)
{
    (void)hspi; (void)timeout;
    for(uint16_t i = 0u; i < size; i++) rx[i] = transfer(tx[i]);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *hspi, const uint8_t *tx,
                                   uint16_t size, uint32_t timeout)
{
    (void)hspi; (void)timeout;
    for(uint16_t i = 0u; i < size; i++) (void)transfer(tx[i]);
    return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState on)
{
    (void)port; (void)pin;
    selected = (on == GPIO_PIN_RESET);
    if(!selected) cmd_n = 0u;
}

#ifndef SD_SIM_REAL_CLOCK
void HAL_Delay(uint32_t ms) { sd_sim_ms += ms; }
uint32_t HAL_GetTick(void) { return sd_sim_ms; }
#endif
