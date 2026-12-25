/**
* @file cli_storage.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief Commands for the SD card and the data logger.
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <string.h>
#include <stdio.h>
#include "drivers/storage/sdcard_service.h"
#include "app/logging/ecu_data_logger.h"
#include "app/logging/ecu_sd_command.h"
#include "app/logging/logger_guard.h"

int sdcard(int argc, char *argv[])
{
    sdcard_diag_t d; FRESULT r=FR_OK; uint32_t passed=0u;
    const char *sub=(argc>1)?argv[1]:"status";
    ecu_data_logger_diag_t logger_diag;
    ecu_data_logger_get_diag(&logger_diag);
    if((logger_diag.active || logger_diag.files_open) &&
       (!strcmp(sub,"write") || !strcmp(sub,"read") ||
        !strcmp(sub,"soak") || !strcmp(sub,"unmount")))
    {
        cli_printline(cli,"ERROR: stop the data logger before SD tests or unmount");
        return 1;
    }
    if((data->rtd_mode == RTD_ENABLED) && strcmp(sub,"status") && strcmp(sub,"unmount"))
    {
        cli_printline(cli,"Refused: ready-to-drive is on. Turn it off first.");
        return 1;
    }
    if(!strcmp(sub,"init")) r=ecu_data_logger_sd(LOGGER_SD_INIT,0u,NULL,NULL);
    else if(!strcmp(sub,"mount")) r=ecu_data_logger_sd(LOGGER_SD_MOUNT,0u,NULL,NULL);
    else if(!strcmp(sub,"unmount")) r=ecu_data_logger_sd(LOGGER_SD_UNMOUNT,0u,NULL,NULL);
    else if(!strcmp(sub,"write") || !strcmp(sub,"read")) r=ecu_data_logger_sd(LOGGER_SD_TEST,0u,NULL,NULL);
    else if(!strcmp(sub,"soak"))
    {
        uint32_t n = 100u;
        if((argc > 3) || ((argc > 2) && (!cli_parse_u32(argv[2], 10, &n) || (n < 1u) || (n > 1000u))))
        {
            cli_printline(cli,"ERROR: SD soak count must be 1..1000");
            return 1;
        }
        r=ecu_data_logger_sd(LOGGER_SD_SOAK,n,&passed,NULL);
        snprintf(outline,CLI_LINESZ,"SD soak passed:%lu/%lu",(unsigned long)passed,(unsigned long)n);
        cli_printline(cli,outline);
    }
    else if(strcmp(sub,"status")) { cli_printline(cli,"usage: sdcard status|init|mount|write|read|soak N|unmount"); return 1; }
    memset(&d,0,sizeof(d));
    if(ecu_data_logger_sd(LOGGER_SD_STATUS,0u,NULL,&d)!=FR_OK) { cli_printline(cli,"ERROR: the data logger is not running"); return 1; }
    snprintf(outline,CLI_LINESZ,"SD linked:%u init:%u mounted:%u dstat:0x%02X result:%s last_error:%s",(unsigned)d.linked,(unsigned)d.initialized,(unsigned)d.mounted,(unsigned)d.disk_status,sdcard_fresult_name(d.last_fresult),sdcard_fresult_name(d.last_error)); cli_printline(cli,outline);
    snprintf(outline,CLI_LINESZ,"SD proto stage:%s cmd0:%02X cmd8:%02X acmd:%02X cmd58/16:%02X type:0x%02X csd:%u crc:%u retries:%lu",USER_SPI_stage_name(d.protocol.stage),(unsigned)d.protocol.cmd0_r1,(unsigned)d.protocol.cmd8_r1,(unsigned)d.protocol.acmd41_or_cmd1_r1,(unsigned)d.protocol.cmd58_or_cmd16_r1,(unsigned)d.protocol.card_type,(unsigned)d.protocol.csd_valid,(unsigned)d.protocol.crc_on,(unsigned long)d.protocol.retries); cli_printline(cli,outline);
    snprintf(outline,CLI_LINESZ,"SD sectors:%lu ssize:%u eraseblk:%lu pass W/R:%lu/%lu fail:%lu",(unsigned long)d.sector_count,(unsigned)d.sector_size,(unsigned long)d.block_size,(unsigned long)d.write_pass,(unsigned long)d.read_pass,(unsigned long)d.failures); cli_printline(cli,outline);
    return (r==FR_OK)?0:1;
}

int log_cmd(int argc, char *argv[])
{
    ecu_data_logger_diag_t d;
    const char *sub = (argc > 1) ? argv[1] : "status";
    bool ok = true;

    if(!strcmp(sub, "start")) ok = ecu_data_logger_request_start();
    else if(!strcmp(sub, "stop")) ok = ecu_data_logger_request_stop();
    else if(!strcmp(sub, "flush")) ok = ecu_data_logger_request_flush();
    else if(!strcmp(sub, "new")) ok = ecu_data_logger_request_new_session();
    else if(!strcmp(sub, "rate"))
    {
        uint32_t rate = 0u;
        if((argc != 3) || !cli_parse_u32(argv[2], 10, &rate) || (rate > (uint32_t)UINT16_MAX))
        {
            ok = false;
        }
        else
        {
            ok = ecu_data_logger_set_rate((uint16_t)rate);
        }
    }
    else if(!strcmp(sub, "raw"))
    {
        if(argc < 3) ok = false;
        else if(!strcmp(argv[2], "on")) ecu_data_logger_set_raw(true);
        else if(!strcmp(argv[2], "off")) ecu_data_logger_set_raw(false);
        else ok = false;
    }
    else if(!strcmp(sub, "mark"))
    {
        uint32_t marker = 0u;
        if((argc != 3) || !cli_parse_u32(argv[2], 0, &marker))
        {
            ok = false;
        }
        else
        {
            ecu_data_logger_mark(marker);
        }
    }
#if ECU_LOGGER_CONTAINED
    else if(!strcmp(sub, "crash"))
    {
        static const char *const how[LOGGER_CRASHES] = {"write", "fwok", "mtren", "stack", "suspend", "delete", "hang"};
        uint32_t n = 0u;
        while((argc == 3) && (n < (uint32_t)LOGGER_CRASHES) && strcmp(argv[2], how[n])) n++;
        if((argc != 3) || (n >= (uint32_t)LOGGER_CRASHES) || (data->rtd_mode == RTD_ENABLED) ||
           !ecu_data_logger_crash((logger_crash_t)n))
        {
            cli_printline(cli, "usage: log crash write|fwok|mtren|stack|suspend|delete|hang, not while ready to drive");
            return 1;
        }
    }
#endif
    else if(strcmp(sub, "status"))
    {
        ok = false;
    }

    if(!ok)
    {
        cli_printline(cli, "usage: log status|start|stop|flush|new|rate N|raw on|off|mark N");
        return 1;
    }

    ecu_data_logger_get_diag(&d);
    snprintf(outline, CLI_LINESZ,
             "LOG enabled:%u active:%u files:%u auto:%u raw:%u session:%03u rate:%uHz",
             (unsigned)d.enabled, (unsigned)d.active, (unsigned)d.files_open,
             (unsigned)d.auto_start, (unsigned)d.raw_enabled,
             (unsigned)d.session_index, (unsigned)d.rate_hz);
    cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "LOG rows:%lu raw:%lu events:%lu ring:%u high:%lu drop:%lu",
             (unsigned long)d.decoded_rows, (unsigned long)d.raw_records,
             (unsigned long)d.event_rows, (unsigned)d.ring_used,
             (unsigned long)d.raw_high_water, (unsigned long)d.raw_dropped);
    cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "LOG writes_err:%lu restarts:%lu sync:%lu last_err:%s last_write_ms:%lu last_good_ms:%lu",
             (unsigned long)d.write_errors,
             (unsigned long)d.auto_stop_count,
             (unsigned long)d.sync_count,
             sdcard_fresult_name((FRESULT)d.last_error),
             (unsigned long)d.last_write_tick,
             (unsigned long)d.last_good_tick);
    cli_printline(cli, outline);
    logger_guard_fault_t crash;
    if(logger_guard_fault(&crash))
    {
        snprintf(outline, CLI_LINESZ, "LOG crashes:%lu%s pc:0x%08lX address:0x%08lX cfsr:0x%08lX",
                 (unsigned long)crash.faults, logger_guard_off() ? " (stays off)" : "",
                 (unsigned long)crash.pc, (unsigned long)crash.address, (unsigned long)crash.cfsr);
        cli_printline(cli, outline);
    }
    return 0;
}
