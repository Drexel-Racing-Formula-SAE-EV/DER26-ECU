/**
* @file cli_ams.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief The `ams` command: AMS status, `ams why`, cell info and AMS updates.
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/update/ecu_ams_flash.h"
#include "app/update/ecu_ams_link.h"
#include "app/cli/cli_internal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>

/* ---- `ams why`: decode existing AMS frames into a BMS_OK readiness list ----
 * Mirrors the AMS START->DISCHARGE / BMS_OK checks (error_task.c) as far as
 * the AMS publishes them. Observability only. */
static const char *const ams_why_state_names[] = {
	"NULL", "START", "CHARGE", "DISCHARGE", "BALANCE", "ERROR"};
static const char *const ams_why_vreason[] = {
	"none", "not_ready", "partial_scan", "stale_scan", "pec_failure",
	"open_wire", "implausible_cell", "ov_warning", "charge_stop", "ov_hard",
	"ov_severe", "uv_warning", "uv_soft", "uv_hard", "uv_severe",
	"hw_status_disagree", "hw_status_warning", "uv_hard_pending"};
static const char *const ams_why_treason[] = {
	"none", "not_ready", "partial_scan", "stale_scan", "invalid_sensor",
	"open_sensor", "short_sensor", "implausible_jump", "rate_rise_warning",
	"cold_charge_stop", "hot_charge_stop", "hot_warning", "hot_fan_max",
	"hot_hard", "hot_severe", "cold_warning"};
static const char *const ams_why_ireason[] = {
	"none", "sensor_not_ready", "sensor_adc_read", "sensor_implausible",
	"sensor_saturation", "sensor_channel_mismatch", "discharge_warning",
	"discharge_overcurrent", "discharge_fast_oc", "discharge_extreme",
	"charge_warning", "charge_overcurrent", "charge_fast_oc", "charge_extreme",
	"regen_warning", "regen_overcurrent", "regen_fast_oc", "regen_extreme",
	"regen_unexpected", "precharge_warning", "precharge_overcurrent",
	"precharge_fast_oc"};
#define AMS_WHY_NAME(tab, v) \
	(((unsigned)(v) < (sizeof(tab) / sizeof((tab)[0]))) ? (tab)[(v)] : "?")
#define AMS_WHY_BIT(v, n) ((((unsigned)(v)) >> (n)) & 1u)

static unsigned ams_why_blockers;

static void ams_why_line(bool ok, const char *label, const char *detail)
{
	snprintf(outline, CLI_LINESZ, "  [%s] %-12s %s", ok ? " OK " : "FAIL",
	         label, detail);
	cli_printline(cli, outline);
	if(!ok) ams_why_blockers++;
}

static int ams_why(const ams_t *a)
{
	char d[96];
	const uint32_t now = HAL_GetTick();
	const uint32_t age = (uint32_t)(now - a->diag_hb_rx_tick);
	ams_why_blockers = 0u;

	if((a->diag_seen_mask & 0x01u) == 0u)
	{
		cli_printline(cli, "AMS why: no AMS heartbeat (0x690) received yet");
		cli_printline(cli, "  check AMS power, CAN wiring/termination, 1 Mbit/s on both");
		ecu_ams_fw_print(cli);
		return 0;
	}
	snprintf(outline, CLI_LINESZ,
	         "AMS why: state:%s BMS_OK:%u inhibit:%u diag_age:%lums frames:%02X",
	         AMS_WHY_NAME(ams_why_state_names, a->diag_state),
	         AMS_WHY_BIT(a->diag_hb_flags, 0), AMS_WHY_BIT(a->diag_hb_flags, 7),
	         (unsigned long)age, (unsigned)a->diag_seen_mask);
	cli_printline(cli, outline);

	ams_why_line(age <= 2000u, "diag fresh",
	             (age <= 2000u) ? "AMS logger stream live" :
	             "AMS logger stale >2 s: values below are old");

	snprintf(d, sizeof(d), "valid:%u reason:%s latched:%s cells:%u/%u c_only:%u s_red_fault:%u",
	         AMS_WHY_BIT(a->diag_valid_flags, 0),
	         AMS_WHY_NAME(ams_why_vreason, a->diag_reasons[0]),
	         AMS_WHY_NAME(ams_why_vreason, a->diag_reasons[1]),
	         (unsigned)a->usable_cell_count, (unsigned)AMS_TOTAL_CELL_COUNT,
	         AMS_WHY_BIT(a->diag_adbms_state, 6), AMS_WHY_BIT(a->diag_adbms_state, 7));
	ams_why_line(AMS_WHY_BIT(a->diag_valid_flags, 0) &&
	             (a->diag_reasons[0] == 0u) &&
	             (a->usable_cell_count == AMS_TOTAL_CELL_COUNT),
	             "voltage", d);

	snprintf(d, sizeof(d), "valid:%u reason:%s pending:%s latched:%s temps:%u/%u",
	         AMS_WHY_BIT(a->diag_valid_flags, 2),
	         AMS_WHY_NAME(ams_why_treason, a->diag_reasons[2]),
	         AMS_WHY_NAME(ams_why_treason, a->diag_reasons[3]),
	         AMS_WHY_NAME(ams_why_treason, a->diag_reasons[4]),
	         (unsigned)a->usable_temp_count, (unsigned)AMS_TOTAL_TEMP_COUNT);
	ams_why_line(AMS_WHY_BIT(a->diag_valid_flags, 2) &&
	             (a->diag_reasons[2] == 0u) &&
	             (a->usable_temp_count == AMS_TOTAL_TEMP_COUNT),
	             "temperature", d);

	snprintf(d, sizeof(d), "valid:%u sensor_fault:%u fault:%u reason:%s latched:%s",
	         AMS_WHY_BIT(a->diag_valid_flags, 1),
	         AMS_WHY_BIT(a->diag_current_flags, 1),
	         AMS_WHY_BIT(a->diag_current_flags, 0),
	         AMS_WHY_NAME(ams_why_ireason, a->diag_reasons[5]),
	         AMS_WHY_NAME(ams_why_ireason, a->diag_reasons[6]));
	ams_why_line(AMS_WHY_BIT(a->diag_valid_flags, 1) &&
	             !AMS_WHY_BIT(a->diag_current_flags, 0) &&
	             !AMS_WHY_BIT(a->diag_current_flags, 5),
	             "current", d);

	/* 0x68B quality: 2/3 = calibrated. In the 60S wheels-up AMS the DHAB
	 * record must be applied before START can be left. */
	snprintf(d, sizeof(d), "quality:%u (%s)%s", (unsigned)a->current_quality,
	         (a->current_quality >= 2u) ? "record applied" : "NOT calibrated",
	         (a->current_quality >= 2u) ? "" :
	         " -> live DHAB zero vs record offsets? check AMS_DHAB_CAL_*");
	ams_why_line(a->current_diag_valid && (a->current_quality >= 2u),
	             "DHAB cal", d);

	snprintf(d, sizeof(d), "diag:%u config:%u status:%u open_wire:%u smb_ready:%u",
	         AMS_WHY_BIT(a->diag_adbms_flags, 0), AMS_WHY_BIT(a->diag_adbms_flags, 1),
	         AMS_WHY_BIT(a->diag_adbms_flags, 2), AMS_WHY_BIT(a->diag_adbms_flags, 3),
	         AMS_WHY_BIT(a->diag_adbms_state, 4));
	ams_why_line(!AMS_WHY_BIT(a->diag_adbms_flags, 0) &&
	             AMS_WHY_BIT(a->diag_adbms_state, 4), "ADBMS", d);

	ams_why_line(AMS_WHY_BIT(a->diag_hb_flags, 2), "IMD",
	             AMS_WHY_BIT(a->diag_hb_flags, 2) ? "IMD OK" : "IMD not OK/invalid");

	snprintf(d, sizeof(d), "hard:%u fuse:%u charger:%u task_hb:%u panic:%u",
	         AMS_WHY_BIT(a->diag_hb_flags, 3), AMS_WHY_BIT(a->diag_current_flags, 6),
	         AMS_WHY_BIT(a->diag_hb_flags, 5), AMS_WHY_BIT(a->diag_safety_flags, 5),
	         AMS_WHY_BIT(a->diag_safety_flags, 0));
	ams_why_line(!AMS_WHY_BIT(a->diag_hb_flags, 3) &&
	             !AMS_WHY_BIT(a->diag_current_flags, 6) &&
	             !AMS_WHY_BIT(a->diag_hb_flags, 5) &&
	             !AMS_WHY_BIT(a->diag_safety_flags, 5) &&
	             !AMS_WHY_BIT(a->diag_safety_flags, 0), "hard faults", d);

	ams_why_line(AMS_WHY_BIT(a->diag_watchdog_flags, 1), "watchdog",
	             AMS_WHY_BIT(a->diag_watchdog_flags, 1) ? "IWDG started" :
	             "IWDG not started (BMS_OK held low)");

	snprintf(d, sizeof(d), "AMS can_fault:%u logger_hb:%u (soft faults are diagnostic)",
	         AMS_WHY_BIT(a->diag_hb_flags, 6), AMS_WHY_BIT(a->diag_safety_flags, 6));
	ams_why_line(!AMS_WHY_BIT(a->diag_hb_flags, 4), "soft faults", d);

	{
		const float dcl = a->power_authority.discharge.current_limit_a;
		const int dcl_d = (dcl > 0.0f) ? (int)(dcl * 10.0f + 0.5f) : 0;
		snprintf(d, sizeof(d), "valid:%u discharge_auth:%u DCL:%d.%dA flags:%02X",
		         (unsigned)a->power_authority_valid,
		         (unsigned)a->power_authority.discharge.authorized,
		         dcl_d / 10, dcl_d % 10,
		         (unsigned)a->power_authority.discharge.flags);
	}
	ams_why_line(a->power_authority_valid &&
	             a->power_authority.discharge.authorized &&
	             (a->power_authority.discharge.current_limit_a > 0.0f),
	             "SoP / DCL", d);
	{
		static const char *const sop_names[29] = {
			"meas_invalid","estimator_invalid","current_uncal","current_polarity",
			"meas_stale","incomplete_topology","model_domain","soh_cap_prior",
			"soh_res_prior","current_uncertainty","ambient_proxy","balance_recovery",
			"discharge_inhibited","regen_inhibited","charge_inhibited","configuration",
			"numeric","zero_current_infeasible","slewed","fuse_shadow",
			"fuse_derated","mission_derated","mission_fallback","limp_home",
			"recovery_voltage","recovery_thermal","recovery_soc_hold",
			"recovery_current_path","estimator_unacquired"};
		if(a->diag_sop_seen & 0x01u)
		{
			snprintf(outline, CLI_LINESZ, "  SoP reason:0x%08lX", (unsigned long)a->diag_sop_reason);
			cli_printline(cli, outline);
			for(unsigned b = 0u; b < 29u; b++)
			{
				if(a->diag_sop_reason & (1UL << b))
				{
					snprintf(outline, CLI_LINESZ, "    - %s", sop_names[b]);
					cli_printline(cli, outline);
				}
			}
		}
		else
		{
			cli_printline(cli, "  SoP reason: 0x6C0 not received yet");
		}
		if(a->diag_sop_seen & 0x06u)
		{
			snprintf(outline, CLI_LINESZ,
			         "  fuse valid:%u auth:%u exhausted:%u util:%u.%04u reason:0x%04X",
			         (unsigned)(a->diag_fuse_flags & 1u), (unsigned)((a->diag_fuse_flags >> 1) & 1u),
			         (unsigned)((a->diag_fuse_flags >> 2) & 1u),
			         (unsigned)(a->diag_fuse_util / 10000u), (unsigned)(a->diag_fuse_util % 10000u),
			         (unsigned)a->diag_fuse_reason);
			cli_printline(cli, outline);
		}
	}

	ecu_ams_fw_print(cli);
	if(ams_why_blockers == 0u)
	{
		cli_printline(cli, AMS_WHY_BIT(a->diag_hb_flags, 0) ?
		              "AMS why: nothing blocking; BMS_OK is high" :
		              "AMS why: all published checks OK but BMS_OK low -> unpublished check "
		              "(balance-off verify, current mode, CAN authority, transition); wait 1 s");
	}
	else
	{
		snprintf(outline, CLI_LINESZ, "AMS why: %u item(s) FAIL above",
		         ams_why_blockers);
		cli_printline(cli, outline);
	}
	return 0;
}

/* 0x6C1: information only, segments and cells count from 0. */
static void ams_cell_info_print(const ams_t *ams)
{
	const uint32_t now = HAL_GetTick();
	const ams_cell_info_t info = ams_cell_info(ams, now);

	if(ams->cell_info_rx_count == 0u)
	{
		cli_printline(cli, "AMS cells: not sent by this AMS firmware");
		return;
	}
	if((uint32_t)(now - ams->last_cell_info_rx_tick) > AMS_CELL_INFO_TIMEOUT_MS)
	{
		snprintf(outline, CLI_LINESZ, "AMS cells: not known, last frame %lu ms ago",
		         (unsigned long)(now - ams->last_cell_info_rx_tick));
		cli_printline(cli, outline);
		return;
	}

	if(info.weak_charge_0p1pct < 0)
	{
		cli_printline(cli, "AMS weakest cell: not known yet");
	}
	else
	{
		snprintf(outline, CLI_LINESZ, "AMS weakest cell:%d.%d%% seg:%d cell:%d%s",
		         info.weak_charge_0p1pct / 10, info.weak_charge_0p1pct % 10,
		         info.weak_segment, info.weak_cell,
		         (info.weak_held == 1) ? " (from the last rest)" : "");
		cli_printline(cli, outline);
	}

	if(info.parallel_warning == 1)
	{
		snprintf(outline, CLI_LINESZ, "AMS parallel connection: WARNING seg:%d cell:%d",
		         info.parallel_segment, info.parallel_cell);
		cli_printline(cli, outline);
	}
	else
	{
		cli_printline(cli, (info.parallel_warning == 0) ?
		              "AMS parallel connection: no warning" :
		              "AMS parallel connection: not known yet");
	}

	if(info.chip_resets < 0)
	{
		cli_printline(cli, "AMS cell chips: not known yet");
	}
	else
	{
		snprintf(outline, CLI_LINESZ, "AMS cell chips: resets:%d chain restarts:%d",
		         info.chip_resets, info.chain_restarts);
		cli_printline(cli, outline);
	}
}

/* 0x6C2: information only. */
static void ams_chip_reset_print(const ams_t *ams)
{
	const ams_chip_reset_t r = ams_chip_reset(ams, HAL_GetTick());

	if(r.sequence < 0)
	{
		cli_printline(cli, (ams->chip_reset_rx_count == 0u) ?
		              "AMS chip recovery: not sent by this AMS firmware" :
		              "AMS chip recovery: not known, no new frame");
		return;
	}
	snprintf(outline, CLI_LINESZ, "AMS chip recovery: quiet:%d full:%d",
	         r.quiet_count, r.full_count);
	cli_printline(cli, outline);
	if(r.chip_mask != 0)
	{
		snprintf(outline, CLI_LINESZ, "  last: chips 0x%02X %s%s, %ld ms",
		         (unsigned)r.chip_mask, (r.full == 1) ? "full restart" : "quiet",
		         (r.bms_dropped == 1) ? ", BMS_OK dropped" : "", (long)r.duration_ms);
		cli_printline(cli, outline);
	}
}

int get_ams_status(int argc, char *argv[])
{
	ams_t snap;
	taskENTER_CRITICAL();
	memcpy(&snap, &data->board.ams, sizeof(snap));
	taskEXIT_CRITICAL();
	if((argc == 2) && !strcmp(argv[1], "why"))
	{
		return ams_why(&snap);
	}
	if((argc == 2) && !strcmp(argv[1], "image"))
	{
		return ecu_ams_image_print(cli);
	}
	if((argc >= 2) && !strcmp(argv[1], "flash"))
	{
		if(!ecu_ams_flash_agreed(cli, (argc == 3) && !strcmp(argv[2], "yes")))
		{
			return 0;
		}
		return ecu_ams_flash(data, ECU_AMS_FLASH_STORED);
	}
	if((argc == 2) && !strcmp(argv[1], "rescue"))
	{
		return ecu_ams_flash(data, ECU_AMS_FLASH_RESCUE);
	}
	if((argc == 2) && !strcmp(argv[1], "rollback"))
	{
		return ecu_ams_flash(data, ECU_AMS_FLASH_ROLLBACK);
	}
	if((argc == 2) && !strcmp(argv[1], "usb"))
	{
		return ecu_ams_flash(data, ECU_AMS_FLASH_USB);
	}
	if((argc == 2) && !strcmp(argv[1], "fw"))
	{
		ecu_ams_fw_print(cli);
		return 0;
	}
	if((argc >= 2) && !strcmp(argv[1], "cli"))
	{
		static char line[CLI_LINESZ];
		size_t used = 0u;
		if(argc == 2)
		{
			s_ams_session = true;
			cli_printline(cli, "Now talking to the AMS. Type `exit` to come back.");
			return 0;
		}
		line[0] = '\0';
		for(int i = 2; i < argc; i++)
		{
			used += (size_t)snprintf(&line[used], sizeof(line) - used, "%s%s",
			                         (i == 2) ? "" : " ", argv[i]);
			if(used >= sizeof(line)) return 1;
		}
		return ecu_ams_cli(cli, line);
	}
	(void)argv;

	snprintf(outline, CLI_LINESZ,
	         "AMS allow:%u stale:%u S/E/T:%u/%u/%u seq:%u seqfault:%u",
	         (unsigned)ams_allows_torque(&snap), (unsigned)snap.stale,
	         (unsigned)snap.compact_status_valid,
	         (unsigned)snap.compact_electrical_valid,
	         (unsigned)snap.compact_thermal_valid,
	         (unsigned)snap.compact_sequence,
	         (unsigned)snap.compact_sequence_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "AMS bms_ok:%u inhibit:%u flags:%02X/%02X thermal:%02X",
	         (unsigned)snap.bms_ok, (unsigned)snap.bms_inhibited,
	         (unsigned)snap.compact_status_flags,
	         (unsigned)snap.compact_fault_flags,
	         (unsigned)snap.thermal_flags);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "AMS V:%u.%uV I:%d.%uA cell:%u..%umV temp:%d..%d dC",
	         (unsigned)(snap.pack_voltage_0p1v / 10u),
	         (unsigned)(snap.pack_voltage_0p1v % 10u),
	         (int)(snap.pack_current_0p1a / 10),
	         (unsigned)((snap.pack_current_0p1a < 0 ? -snap.pack_current_0p1a : snap.pack_current_0p1a) % 10),
	         (unsigned)snap.min_cell_mv, (unsigned)snap.max_cell_mv,
	         (int)snap.min_temp_0p1c, (int)snap.max_temp_0p1c);
	cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "AMS detail complete:%u snap_gap:%lu incomplete:%lu phase_gap:%lu cell_gap:%lu temp_gap:%lu",
             (unsigned)snap.logger_snapshot_complete,
             (unsigned long)snap.logger_snapshot_gap_count,
             (unsigned long)snap.logger_incomplete_snapshot_count,
             (unsigned long)snap.logger_phase_gap_count,
             (unsigned long)snap.logger_cell_fragment_gap_count,
             (unsigned long)snap.logger_temp_fragment_gap_count);
    cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "AMS detail dup:%lu ooo:%lu src deadline:%u supersede:%u recover_drop:%u flags:0x%02X",
             (unsigned long)snap.logger_duplicate_fragment_count,
             (unsigned long)snap.logger_out_of_order_count,
             (unsigned)snap.tx_sched_protected_deadline_miss,
             (unsigned)snap.tx_sched_detail_superseded,
             (unsigned)snap.tx_sched_detail_recovery_discard,
             (unsigned)snap.tx_sched_flags);
    cli_printline(cli, outline);
	ams_cell_info_print(&snap);
	ams_chip_reset_print(&snap);
	return 0;
}
