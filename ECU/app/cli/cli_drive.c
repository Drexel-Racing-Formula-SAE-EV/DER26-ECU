/**
* @file cli_drive.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief Commands for the pedals, brakes, ready-to-drive, inverter, power limits, BSPD and lights.
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "shared/boot/dfu_shared.h"
#include "app/update/ecu_ams_link.h"
#include "app/cli/cli_internal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "board/stm32f767.h"

int get_cm200_status(int argc, char *argv[])
{
	cm200_t snap;
	ams_t ams_snap;

	taskENTER_CRITICAL();
	memcpy(&snap, &data->board.cm200, sizeof(snap));
	taskEXIT_CRITICAL();
	if((argc > 1) && (strcmp(argv[1], "echo") == 0))
	{
		const uint32_t total = snap.torque_echo_mismatch_total;
		snprintf(outline, CLI_LINESZ, "CM echo mismatches:%lu warning:%u (0.1 Nm, oldest first)",
		         (unsigned long)total, (unsigned)snap.torque_echo_warning);
		cli_printline(cli, outline);
		for(uint32_t i = (total > CM200_ECHO_LOG_LEN) ? (total - CM200_ECHO_LOG_LEN) : 0u; i < total; i++)
		{
			const cm200_echo_sample_t *e = &snap.echo_log[i % CM200_ECHO_LOG_LEN];
			snprintf(outline, CLI_LINESZ, "  %lums echo:%d last:%d prev:%d pending:%d fb:%d",
			         (unsigned long)e->ms, (int)e->echo_0p1nm, (int)e->last_0p1nm,
			         (int)e->previous_0p1nm, (int)e->pending_0p1nm, (int)e->feedback_0p1nm);
			cli_printline(cli, outline);
		}
		return 0;
	}

	taskENTER_CRITICAL();
	memcpy(&ams_snap, &data->board.ams, sizeof(ams_snap));
	taskEXIT_CRITICAL();

	snprintf(outline, CLI_LINESZ,
	         "CM feedback:%u torque_ready:%u fault:%u seen:%u latch S/R:%u/%u",
	         (unsigned)cm200_feedback_healthy(&snap),
	         (unsigned)cm200_allows_torque(&snap),
	         (unsigned)data->cm200_fault,
	         (unsigned)data->cm200_feedback_seen,
	         (unsigned)data->cm200_startup_timeout,
	         (unsigned)data->cm200_runtime_fault_latched);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM fresh A5/A7/AA/AB/AC/B1:%u/%u/%u/%u/%u/%u",
	         (unsigned)!snap.frame[CM200_FRAME_MOTOR_POSITION].stale,
	         (unsigned)!snap.frame[CM200_FRAME_VOLTAGE].stale,
	         (unsigned)!snap.frame[CM200_FRAME_INTERNAL_STATES].stale,
	         (unsigned)!snap.frame[CM200_FRAME_FAULTS].stale,
	         (unsigned)!snap.frame[CM200_FRAME_TORQUE_TIMER].stale,
	         (unsigned)!snap.frame[CM200_FRAME_TORQUE_CAPABILITY].stale);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM bus:%ddV AMS:%udV delta:%ddV check:%u mismatch:%u",
	         (int)snap.dc_bus_voltage_0p1v,
	         (unsigned)ams_snap.pack_voltage_0p1v,
	         (int)data->ams_cm200_voltage_delta_0p1v,
	         (unsigned)data->ams_cm200_voltage_crosscheck_valid,
	         (unsigned)data->ams_cm200_voltage_mismatch);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM speed:%drpm torque cmd/fb/cap:%d/%d/%d dNm",
	         (int)snap.motor_speed_rpm,
	         (int)snap.commanded_torque_0p1nm,
	         (int)snap.torque_feedback_0p1nm,
	         (int)snap.motor_torque_available_0p1nm);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM VSM:%u INV:%u CAN:%u torque_mode:%u lockout:%u enabled:%u",
	         (unsigned)snap.vsm_state,
	         (unsigned)snap.inverter_state,
	         (unsigned)snap.command_mode_can,
	         (unsigned)snap.torque_mode,
	         (unsigned)snap.inverter_enable_lockout,
	         (unsigned)snap.inverter_enabled);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM states mode:%02X enable:%02X limits:%02X BMS_active:%u",
	         (unsigned)snap.mode_states,
	         (unsigned)snap.enable_states,
	         (unsigned)snap.limit_states,
	         (unsigned)snap.bms_active);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM counter ecu/expected:%u/%u sync:%u mism:%u echo:%u mism:%u",
	         (unsigned)snap.last_command_counter,
	         (unsigned)snap.inverter_expected_counter,
	         (unsigned)snap.counter_synced,
	         (unsigned)snap.counter_mismatch_count,
	         (unsigned)snap.torque_echo_synced,
	         (unsigned)snap.torque_echo_mismatch_count);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM faults POST:0x%08lX RUN:0x%08lX timer:%lu timer_fault:%u",
	         (unsigned long)snap.post_faults,
	         (unsigned long)snap.run_faults,
	         (unsigned long)snap.power_on_timer,
	         (unsigned)snap.timer_reset_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM temp dC modules:%d/%d/%d coolant:%d motor:%d inv_hot:%d",
	         (int)snap.module_a_temp_0p1c,
	         (int)snap.module_b_temp_0p1c,
	         (int)snap.module_c_temp_0p1c,
	         (int)snap.coolant_temp_0p1c,
	         (int)snap.motor_temp_0p1c,
	         (int)snap.inverter_hotspot_temp_0p1c);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CM firmware project:%04X sw:%04X date:%04X/%u valid:%u",
	         (unsigned)snap.eeprom_project_code,
	         (unsigned)snap.software_version,
	         (unsigned)snap.date_mmdd,
	         (unsigned)snap.date_year,
	         (unsigned)snap.frame[CM200_FRAME_FIRMWARE].valid);
	cli_printline(cli, outline);
	return 0;
}

int get_power_status(int argc, char *argv[])
{
	int16_t target_torque_0p1nm;
	int16_t command_torque_0p1nm;
	uint8_t reason;
	uint8_t authority_state;
	uint16_t steady_calls;
	uint16_t transition_calls;
	uint16_t cells_evaluated;
	uint32_t deadline_overruns;
	uint32_t clamp_last_cycles;
	uint32_t clamp_max_cycles;
	uint32_t clamp_soft_overruns;
	uint32_t commit_count;
	uint32_t commit_last_cycles;
	uint32_t commit_max_cycles;
	uint32_t clamp_consecutive_overruns;
	bool clamp_overrun_fault;
	uint32_t residual_violations;
	uint32_t source_epoch;
	bool output_valid;
	bool residual_fault;
	ecu_torque_clamp_state_t clamp_state;
	ecu_current_prediction_snapshot_t prediction;
	bool calibration_qualified;
	uint32_t calibration_generation;
	int32_t predicted_min_0p1a;
	int32_t predicted_max_0p1a;
	int16_t ams_current_0p1a;
	uint32_t ams_current_can_age_ms;
	uint8_t ams_electrical_sequence;
	bool ams_current_fresh;

	(void)argc;
	(void)argv;

	taskENTER_CRITICAL();
	target_torque_0p1nm = data->cm200_target_torque_0p1nm;
	command_torque_0p1nm = data->cm200_command_torque_0p1nm;
	reason = data->torque_clamp_reason;
	authority_state = data->battery_authority_state;
	steady_calls = data->torque_clamp_steady_calls;
	transition_calls = data->torque_clamp_transition_calls;
	cells_evaluated = data->torque_clamp_cells_evaluated;
	deadline_overruns = data->torque_clamp_deadline_overrun_count;
	clamp_last_cycles = data->torque_clamp_last_cycles;
	clamp_max_cycles = data->torque_clamp_max_cycles;
	clamp_soft_overruns = data->torque_clamp_soft_overrun_count;
	commit_count = data->torque_commit_count;
	commit_last_cycles = data->torque_commit_last_cycles;
	commit_max_cycles = data->torque_commit_max_cycles;
	clamp_consecutive_overruns =
		data->torque_clamp_consecutive_overruns;
	clamp_overrun_fault = data->torque_clamp_overrun_fault;
	output_valid = data->torque_clamp_output_valid;
	residual_fault = data->current_model_residual_fault;
	residual_violations = data->current_residual_violation_count;
	source_epoch = data->current_source_epoch;
	clamp_state = data->torque_clamp_state;
	prediction = data->current_prediction;
	calibration_qualified = data->pack_current_calibration_runtime.qualified;
	calibration_generation = data->pack_current_calibration_runtime.generation;
	ams_current_0p1a = data->board.ams.pack_current_0p1a;
	ams_electrical_sequence = data->board.ams.compact_electrical_sequence;
	ams_current_can_age_ms = data->board.ams.compact_electrical_valid
		? (uint32_t)(HAL_GetTick() - data->board.ams.last_electrical_rx_tick)
		: UINT32_MAX;
	ams_current_fresh = data->board.ams.current_valid &&
		data->board.ams.compact_electrical_sane &&
		!data->board.ams.current_fault &&
		ams_current_can_age_ms <= AMS_COMPACT_STATUS_TIMEOUT_MS;
	taskEXIT_CRITICAL();

	predicted_min_0p1a = (int32_t)(prediction.predicted_pack_current_a.min_a * 10.0f);
	predicted_max_0p1a = (int32_t)(prediction.predicted_pack_current_a.max_a * 10.0f);

	snprintf(outline, CLI_LINESZ,
	         "PWR tgt:%d cmd:%d reason:%u auth:%u valid:%u",
	         (int)target_torque_0p1nm, (int)command_torque_0p1nm,
	         (unsigned)reason, (unsigned)authority_state,
	         (unsigned)output_valid);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR path:%u sign:%u phase:%u active:%u zero:%u calls:%u/%u cells:%u",
	         (unsigned)clamp_state.path_state,
	         (unsigned)clamp_state.last_nonzero_committed_sign,
	         (unsigned)clamp_state.monitor_phase,
	         (unsigned)clamp_state.transition.active,
	         (unsigned)clamp_state.physical_zero_confirmed,
	         (unsigned)steady_calls, (unsigned)transition_calls,
	         (unsigned)cells_evaluated);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR pred:%ld..%ld dA pred_valid:%u residual:%u/%lu epoch:%lu",
	         (long)predicted_min_0p1a, (long)predicted_max_0p1a,
	         (unsigned)prediction.valid, (unsigned)residual_fault,
	         (unsigned long)residual_violations, (unsigned long)source_epoch);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR AMS current_dA:%d fresh:%u CAN_age_ms:%lu electrical_seq:%u",
	         (int)ams_current_0p1a, (unsigned)ams_current_fresh,
	         (unsigned long)ams_current_can_age_ms,
	         (unsigned)ams_electrical_sequence);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR residual uncertainty_dA negative:%u positive:%u",
	         (unsigned)ECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A,
	         (unsigned)ECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR cal:%u gen:%lu hard:%lu soft:%lu consec:%lu fault:%u",
	         (unsigned)calibration_qualified,
	         (unsigned long)calibration_generation,
	         (unsigned long)deadline_overruns,
	         (unsigned long)clamp_soft_overruns,
	         (unsigned long)clamp_consecutive_overruns,
	         (unsigned)clamp_overrun_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR WCET cycles last/max:%lu/%lu us:%lu/%lu",
	         (unsigned long)clamp_last_cycles,
	         (unsigned long)clamp_max_cycles,
	         (unsigned long)stm32f767_cycles_to_us(clamp_last_cycles),
	         (unsigned long)stm32f767_cycles_to_us(clamp_max_cycles));
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "PWR commit count:%lu cycles last/max:%lu/%lu us:%lu/%lu",
	         (unsigned long)commit_count,
	         (unsigned long)commit_last_cycles,
	         (unsigned long)commit_max_cycles,
	         (unsigned long)stm32f767_cycles_to_us(commit_last_cycles),
	         (unsigned long)stm32f767_cycles_to_us(commit_max_cycles));
	cli_printline(cli, outline);
	return 0;
}

int get_bspd_status(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	snprintf(outline, CLI_LINESZ,
	         "BSPD net:BSPD_OK raw:%u decoded_fault:%u interface_3v3:%u",
	         (unsigned)data->bspd_ok_raw, (unsigned)data->bspd_fail,
	         (unsigned)ECU_BSPD_INTERFACE_3V3_VALIDATED);
	cli_printline(cli, outline);
	return 0;
}

int get_throttle(int argc, char *argv[])
{
	snprintf(outline, CLI_LINESZ, "throttle: %3d%%", data->throttle);
	cli_printline(cli, outline);
	return 0;
}

int apps_cmd(int argc, char *argv[])
{
	if((argc == 2) && !strcmp(argv[1], "reset"))
	{
		data->apps_sweep_reset_requested = true;
		data->bse_sweep_reset_requested = true;
		cli_printline(cli, "APPS + BSE sweep min/max reset");
		return 0;
	}
	if(argc != 1)
	{
		cli_printline(cli, "usage: apps | apps reset");
		return 1;
	}
	poten_t *a1 = &data->board.apps1;
	poten_t *a2 = &data->board.apps2;
	snprintf(outline, CLI_LINESZ, "APPS1 count:%u raw:%.1f%% cal 0%%:%u 100%%:%u",
	         (unsigned)a1->count, (double)poten_get_raw_percent(a1),
	         (unsigned)a1->min, (unsigned)a1->max);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "APPS2 count:%u raw:%.1f%% cal 0%%:%u 100%%:%u",
	         (unsigned)a2->count, (double)poten_get_raw_percent(a2),
	         (unsigned)a2->min, (unsigned)a2->max);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "sweep valid:%u APPS1 min:%u max:%u APPS2 min:%u max:%u",
	         (unsigned)data->apps_sweep_valid,
	         (unsigned)data->apps1_count_min, (unsigned)data->apps1_count_max,
	         (unsigned)data->apps2_count_min, (unsigned)data->apps2_count_max);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "BSE1 count:%u cal %u..%u  BSE2 count:%u cal %u..%u  fault range %u..%u bse_fault:%u",
	         (unsigned)data->board.bse1.count, (unsigned)data->board.bse1.min,
	         (unsigned)data->board.bse1.max, (unsigned)data->board.bse2.count,
	         (unsigned)data->board.bse2.min, (unsigned)data->board.bse2.max,
	         (unsigned)BSE_IMPLAUSIBILITY_MIN, (unsigned)BSE_IMPLAUSIBILITY_MAX,
	         (unsigned)data->bse_fault);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "sweep valid:%u BSE1 min:%u max:%u BSE2 min:%u max:%u",
	         (unsigned)data->bse_sweep_valid,
	         (unsigned)data->bse1_count_min, (unsigned)data->bse1_count_max,
	         (unsigned)data->bse2_count_min, (unsigned)data->bse2_count_max);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "pins: count*3.3/4095 V  APPS1 %.2fV APPS2 %.2fV BSE1 %.2fV BSE2 %.2fV",
	         (double)a1->count * 3.3 / 4095.0, (double)a2->count * 3.3 / 4095.0,
	         (double)data->board.bse1.count * 3.3 / 4095.0,
	         (double)data->board.bse2.count * 3.3 / 4095.0);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "throttle:%d%% split:%.1f%% apps_fault:%u window APPS1 %u..%u APPS2 %u..%u",
	         data->throttle,
	         (double)fabsf(poten_get_raw_percent(a1) - poten_get_raw_percent(a2)),
	         (unsigned)data->apps_fault,
	         (unsigned)APPS1_FAULT_MIN, (unsigned)APPS1_FAULT_MAX,
	         (unsigned)APPS2_FAULT_MIN, (unsigned)APPS2_FAULT_MAX);
	cli_printline(cli, outline);
	return 0;
}

static unsigned rtd_why_count;
static void rtd_why_item(bool ok, const char *what)
{
	if(ok) return;
	snprintf(outline, CLI_LINESZ, "  blocking: %s", what);
	cli_printline(cli, outline);
	rtd_why_count++;
}

int rtd_cmd(int argc, char *argv[])
{
	static const char *const names[] = {
		"AWAIT_HV", "AWAIT_BUTTON_RELEASE", "AWAIT_CONDITIONS",
		"BUZZING", "ENABLED"};
	(void)argc;
	(void)argv;
	const unsigned st = (unsigned)data->rtd_mode;
	snprintf(outline, CLI_LINESZ, "RTD state:%s hv:%u button:%u brake:%u mtr_ok:%u cm200_ready:%u",
	         (st < 5u) ? names[st] : "?", (unsigned)data->tsal,
	         (unsigned)data->rtd_button, (unsigned)data->rtd_brake_applied,
	         (unsigned)data->cascadia_ok, (unsigned)data->cm200_ready);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "RTD faults hard:%u apps:%u bse:%u bppc:%u ams:%u can:%u/%u/%u imd:%u bms:%u bspd:%u cm200:%u",
	         (unsigned)data->hard_fault, (unsigned)data->apps_fault,
	         (unsigned)data->bse_fault, (unsigned)data->bppc_fault,
	         (unsigned)data->ams_fault, (unsigned)data->canbus_fault,
	         (unsigned)data->canbus_rx_fault, (unsigned)data->canbus_tx_fault,
	         (unsigned)data->imd_fail, (unsigned)data->bms_fail,
	         (unsigned)data->bspd_fail,
	         (unsigned)(data->cm200_fault || !data->cm200_ready));
	cli_printline(cli, outline);

	rtd_why_count = 0u;
	rtd_why_item(data->tsal, "HV not up: CM200 bus voltage below 150 V or no CM200 data");
	if(st == (unsigned)RTD_AWAIT_BUTTON_FALSE)
		rtd_why_item(!data->rtd_button, "RTD button held: release it first");
	if(st != (unsigned)RTD_ENABLED)
	{
		rtd_why_item(data->rtd_brake_applied, (ECU_BSE_MISMATCH_WARN_ONLY && ECU_WHEELS_UP_60S) ? "press the brake: neither sensor is at 30%" : "RTD requires both brake sensors at 30% or more");
		rtd_why_item(data->cascadia_ok, "MTR_OK from CM200 not asserted");
	}
	rtd_why_item(!data->can_start_pending, "CAN has not started: bus busy or shorted, still trying");
	rtd_why_item(!data->hard_fault, "ECU hard fault (see 'fault', 'status')");
	rtd_why_item(!data->apps_fault, "APPS fault (see 'apps')");
	rtd_why_item(!data->bse_fault, "brake sensor fault (see 'brake')");
	rtd_why_item(!data->bppc_fault, "brake/throttle plausibility fault: lift throttle");
	rtd_why_item(!data->ams_health_fault, "AMS fault (see 'ams why')");
	rtd_why_item(data->ams_health_fault || ams_discharge_allowed(&data->board.ams),
	             "AMS limit 0 A, missing or old: no torque until it returns");
	rtd_why_item(!(data->canbus_fault || data->canbus_rx_fault || data->canbus_tx_fault),
	             "CAN fault (see 'can')");
	rtd_why_item(!data->imd_fail, "IMD fail input");
	rtd_why_item(!data->bms_fail, "BMS fail input (AMS BMS_OK low)");
	rtd_why_item(!data->bspd_fail, "BSPD fail input");
	rtd_why_item(!(data->cm200_fault || !data->cm200_ready),
	             "CM200 not ready/faulted, because:");
	const cm200_frame_health_t *temps = &data->board.cm200.frame[CM200_FRAME_TEMPERATURES_3];
	rtd_why_item(temps->valid && temps->sane && !temps->stale,
	             "CM200 temperature message 0x0A2 missing/old/bad: no torque");
	if(data->cm200_fault || !data->cm200_ready)
	{
		static cm200_t cm;
		static const struct { uint8_t frame; const char *name; } need[] = {
			{CM200_FRAME_MOTOR_POSITION, "CM200 speed message missing/old/bad"},
			{CM200_FRAME_VOLTAGE, "CM200 voltage message missing/old/bad"},
			{CM200_FRAME_INTERNAL_STATES, "CM200 state message missing/old/bad"},
			{CM200_FRAME_FAULTS, "CM200 fault message missing/old/bad"},
			{CM200_FRAME_TORQUE_TIMER, "CM200 torque/timer message missing/old/bad"},
			{CM200_FRAME_TORQUE_CAPABILITY, "CM200 torque capability message missing/old/bad"}};
		taskENTER_CRITICAL();
		cm = data->board.cm200;
		taskEXIT_CRITICAL();
		for(unsigned i = 0u; i < sizeof(need) / sizeof(need[0]); i++)
		{
			const cm200_frame_health_t *f = &cm.frame[need[i].frame];
			rtd_why_item(f->valid && f->sane && !f->stale, need[i].name);
		}
		rtd_why_item(!data->cm200_startup_timeout, "CM200 startup timeout latched: reset the ECU");
		rtd_why_item(!data->cm200_runtime_fault_latched, "CM200 fault latched: reset the ECU");
		rtd_why_item((cm.vsm_state >= 4u) && (cm.vsm_state <= 6u), "CM200 VSM state is not 4, 5 or 6");
		rtd_why_item(cm.forward_direction, "CM200 direction is not forward");
		rtd_why_item(cm.command_mode_can, "CM200 not in CAN command mode");
		rtd_why_item(cm.torque_mode, "CM200 not in torque mode");
		rtd_why_item(!cm.inverter_enable_lockout, "CM200 enable lockout");
		rtd_why_item((cm.post_faults == 0u) && (cm.run_faults == 0u), "CM200 POST/RUN fault");
		rtd_why_item(!cm.command_tx_stale, "ECU torque commands not going out");
		rtd_why_item(cm.counter_synced && !cm.counter_fault, "CM200 command counter not matching");
		rtd_why_item(cm.torque_echo_synced && !cm.torque_echo_fault, "CM200 torque echo not matching");
		rtd_why_item(cm.timer_observed_progress && !cm.timer_reset_fault, "CM200 timer not running/was reset");
	}
	if(data->bse_warning)
	{
		snprintf(outline, CLI_LINESZ, "  warning only: brake sensors %d%% / %d%% disagree or one is out of range",
		         (int)data->board.bse1.percent, (int)data->board.bse2.percent);
		cli_printline(cli, outline);
	}
	unsigned ams_contract;
	if(ecu_ams_contract_mismatch(&ams_contract))
	{
		snprintf(outline, CLI_LINESZ, "  warning only: AMS speaks CAN contract V%u, ECU V%u. Update both boards.",
		         ams_contract, (unsigned)DFU_CAN_CONTRACT);
		cli_printline(cli, outline);
	}
	if(data->hv_bms_warning)
	{
		snprintf(outline, CLI_LINESZ, "  warning only: inverter reads %d V while BMS_OK is low. A contactor may be stuck closed.",
		         (int)data->board.cm200.dc_bus_voltage_0p1v / 10);
		cli_printline(cli, outline);
	}
	if(data->board.cm200.torque_echo_warning)
	{
		cli_printline(cli, "  warning only: CM200 torque echo did not match (see 'cm200 echo')");
	}
	if(data->board.cm200.counter_warning)
	{
		cli_printline(cli, "  warning only: CM200 command counter did not match");
	}
	if(data->board.cm200.timer_warning)
	{
		cli_printline(cli, "  warning only: CM200 timer stopped or the CM200 restarted");
	}
	if(data->apps_warning)
	{
		snprintf(outline, CLI_LINESZ, "  warning only: pedal sensors %d%% / %d%% disagree, using the lower",
		         (int)(100.0f - data->board.apps1.percent), (int)(100.0f - data->board.apps2.percent));
		cli_printline(cli, outline);
	}
	if(rtd_why_count == 0u)
	{
		cli_printline(cli, (st == (unsigned)RTD_ENABLED) ? "RTD: ready to drive" :
		              (st == (unsigned)RTD_BUZZING) ? "RTD: buzzing, keep brake held 2 s" :
		              (st == (unsigned)RTD_AWAIT_BUTTON_FALSE) ? "RTD: release the button" :
		              "RTD: conditions OK, hold brake and press RTD");
	}
	return 0;
}

int char_cmd(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
#if ECU_MEASURED_CURRENT_LIMITER
	static const char *const reasons[] = {
		"none", "overcurrent", "measurement_lost", "input_invalid"};
	ecu_char_limiter_t l;
	der26_power_immediate_authority_t auth;
	memset(&auth, 0, sizeof(auth));
	taskENTER_CRITICAL();
	l = data->char_limiter;
	const uint32_t now = HAL_GetTick();
	const bool auth_valid = ams_get_immediate_power_authority(&data->board.ams, now, &auth);
	const uint32_t age = (uint32_t)(now - data->board.ams.last_electrical_rx_tick);
	const int16_t meas = data->board.ams.pack_current_0p1a;
	const int16_t fast = data->board.ams.fast_current_0p1a;
	const uint32_t fast_rx = data->board.ams.fast_current_rx_count;
	const uint32_t fast_age = (uint32_t)(now - data->board.ams.last_fast_current_rx_tick);
	const int16_t cmd = data->cm200_command_torque_0p1nm;
	const int16_t tgt = data->cm200_target_torque_0p1nm;
	taskEXIT_CRITICAL();
	const float eff = ecu_char_effective_limit_a(ECU_CHAR_CURRENT_LIMIT_A,
	                                             auth.discharge.current_limit_a);
	snprintf(outline, CLI_LINESZ,
	         "CHAR limit:%.1fNm cmd:%.1fNm req:%.1fNm ceiling:%.1fNm",
	         (double)l.torque_limit_nm, (double)cmd * 0.1, (double)tgt * 0.1,
	         (double)ECU_WHEELS_UP_MOTORING_CEILING_0P1NM * 0.1);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CHAR I:%.1fA age:%lums limit:%.1fA (%.0fA / DCL %.1fA) auth:%u dis:%u hold:%.1fA gain:%.2f",
	         (double)meas * 0.1, (unsigned long)age, (double)eff,
	         (double)ECU_CHAR_CURRENT_LIMIT_A,
	         (double)auth.discharge.current_limit_a, (unsigned)auth_valid,
	         (unsigned)auth.discharge.authorized,
	         (double)(eff * ECU_CHAR_TARGET_FRACTION), (double)l.gain);
	cli_printline(cli, outline);
	if(fast_rx == 0u)
	{
		cli_printline(cli, "CHAR fast current (0x68C): none, AMS older than r12; using the 100 ms average");
	}
	else
	{
		snprintf(outline, CLI_LINESZ, "CHAR fast I:%.1fA age:%lums rx:%lu %s",
		         (double)fast * 0.1, (unsigned long)fast_age,
		         (unsigned long)fast_rx,
		         l.using_fast ? "in use" : "NOT in use, on the 100 ms average");
		cli_printline(cli, outline);
	}
	snprintf(outline, CLI_LINESZ, "CHAR commands sent:%lu lost on the bus:%lu resent:%lu",
	         (unsigned long)data->board.canbus.tx_complete_count,
	         (unsigned long)data->board.canbus.tx_abort_count,
	         (unsigned long)data->board.canbus.tx_resend_count);
	cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "CHAR trip:%u reason:%s trips:%lu lost:%lu backoffs:%lu over:%lums (reset ECU to clear trip)",
	         (unsigned)l.fault_latched,
	         ((unsigned)l.fault_reason < 4u) ? reasons[l.fault_reason] : "?",
	         (unsigned long)l.trip_count, (unsigned long)l.lost_count,
	         (unsigned long)l.backoff_count,
	         (unsigned long)l.over_limit_ms);
	cli_printline(cli, outline);
#else
	cli_printline(cli, "this build has no measured-current limiter");
#endif
	return 0;
}

int get_brakelight(int argc, char *argv[])
{
	snprintf(outline, CLI_LINESZ, "brakelight: %s", data->brakelight ? "ON" : "OFF");
	cli_printline(cli, outline);
	return 0;
}

int get_brake(int argc, char *argv[])
{
	snprintf(outline, CLI_LINESZ, "brake: %3d%%", data->brake);
	cli_printline(cli, outline);
	return 0;
}

int ssa(int argc, char *argv[])
{
	int ret = 0;
	if(argc == 1)
	{
		snprintf(outline, CLI_LINESZ, "%d%%", (int)(TIM3->CCR4 * 100 / 65535));
		cli_printline(cli, outline);
	}
	else if(argc == 2)
	{
		int duty = 0;
		if(cli_parse_int_range(argv[1], 0, 100, &duty))
		{
			snprintf(outline, CLI_LINESZ, "setting ssa to %d%%", duty);
			cli_printline(cli, outline);
			set_ssa(duty);
			ret = 0;
		}
		else
		{
			cli_printline(cli, "ERROR: ssa duty must be an integer from 0 to 100");
			return 1;
		}
	}
	else
	{
		cli_printline(cli, "ERROR: too many arguments to ssa");
		return 1;
	}
	return ret;
}
