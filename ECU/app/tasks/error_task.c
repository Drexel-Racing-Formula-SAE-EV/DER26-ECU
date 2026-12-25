/**
 * @file error_task.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief
 * @version 0.1
 * @date 2023-09-28
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "app/update/ecu_dfu.h"
#include "main.h"
#include "app/logging/ecu_crash.h"
#include "app/logging/ecu_event_log.h"
#include "app/logging/ecu_pin_log.h"
#include "app/tasks/error_task.h"
#include "config/ecu_config.h"
#include "logic/faults/ecu_safety.h"
#include "app/logging/logger_guard.h"
#include "app/tasks/side_task_guard.h"
#include "drivers/task_wait.h"

/**
 * @brief Actual ERROR task function
 *
 * @param arg App_data struct pointer converted to void pointer
 */
void error_task_fn(void *arg);

static StaticTask_t error_task_tcb;
static StackType_t error_task_stack[ECU_STACK_ERROR_WORDS];
static TaskHandle_t error_task_handle = NULL;

TaskHandle_t error_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(error_task_handle == NULL)
    {
        error_task_handle = xTaskCreateStatic(error_task_fn,
            "ERROR task", ECU_STACK_ERROR_WORDS, (void *)data, ERR_PRIO | portPRIVILEGE_BIT,
            error_task_stack, &error_task_tcb);
    }
    return error_task_handle;
}

void error_task_fn(void *arg)
{
	app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    uint32_t entry;
    uint32_t stuck_tasks = 0u;
    uint32_t cascadia_enable_tick = 0u;
    uint32_t cascadia_off_tick = 0u;
    uint32_t rtd_trip_pulse_start = 0u;
    bool rtd_trip_pulse_active = false;
    uint32_t supervisor_start_tick = osKernelGetTickCount();
    ecu_discrete_filter_t imd_filter = {0};
    ecu_discrete_filter_t bms_filter = {0};
    ecu_discrete_filter_t bspd_filter = {0};
    ecu_discrete_filter_t mtr_fault_filter = {0};
    ecu_cm200_supervisor_t cm200_supervisor = {0};
    /* Starts tripped: Firmware_OK stays low at boot until AMS/CAN are healthy. */
    ecu_persistent_fault_t sdc_soft_filter;
    ecu_persistent_fault_init(&sdc_soft_filter, supervisor_start_tick);
    bool sdc_soft_tripped = true;
    ecu_persistent_fault_t hv_bms_filter = {0};
#if ECU_TEST_RELAXED
    bool inverter_seen_ready = false;
#endif

    ecu_discrete_filter_init(&imd_filter);
    ecu_discrete_filter_init(&bms_filter);
    ecu_discrete_filter_init(&bspd_filter);
    ecu_discrete_filter_init(&mtr_fault_filter);
    ecu_cm200_supervisor_init(&cm200_supervisor);

    /* cascadia_off_tick stays 0: every boot, whatever the reset cause, holds
     * the CM200 off for ECU_CM200_MIN_OFF_MS. The ECU's own power-on flag
     * does not say how long the CM200 has been off (quick LV off/on). */

    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {
        entry = osKernelGetTickCount();
        bool cascadia_enable_allowed;
        bool firmware_ok_allowed;
        bool raw_high;
        bool base_hard_fault;
        bool cm200_feedback_ready;
        bool cm200_torque_ready;
        bool cm200_immediate_fault;
        ecu_fault_inputs_t power_faults;
        ecu_fault_inputs_t shutdown_faults;
        ecu_fault_inputs_t cm200_power_faults;
        bool sdc_soft_now;
        uint32_t comms_now_ms;

        taskENTER_CRITICAL();
        /* Use a timestamp captured while CAN RX is masked.  A timestamp
         * sampled before this critical section can be older than a frame
         * accepted by the ISR immediately before masking, causing one-cycle
         * false stale detection through unsigned age arithmetic. */
        comms_now_ms = HAL_GetTick();
        ams_update_stale(&data->board.ams, comms_now_ms);
        data->ams_fault = !ams_allows_torque(&data->board.ams);
        data->ams_health_fault = !ams_health_ok(&data->board.ams);
        cm200_update_stale(&data->board.cm200, comms_now_ms);
        cm200_feedback_ready = cm200_feedback_healthy(&data->board.cm200);
        cm200_torque_ready = cm200_allows_torque(&data->board.cm200);
        cm200_immediate_fault = cm200_has_immediate_fault(&data->board.cm200);
        if(data->board.ams.compact_electrical_valid &&
           data->board.ams.compact_electrical_sane &&
           !data->board.ams.compact_electrical_stale &&
           data->board.cm200.frame[CM200_FRAME_VOLTAGE].valid &&
           data->board.cm200.frame[CM200_FRAME_VOLTAGE].sane &&
           !data->board.cm200.frame[CM200_FRAME_VOLTAGE].stale)
        {
            int32_t voltage_delta = (int32_t)data->board.cm200.dc_bus_voltage_0p1v -
                                    (int32_t)data->board.ams.pack_voltage_0p1v;
            data->ams_cm200_voltage_delta_0p1v = (int16_t)voltage_delta;
            data->ams_cm200_voltage_crosscheck_valid = true;
            data->ams_cm200_voltage_mismatch =
                ((voltage_delta > (int32_t)ECU_AMS_CM200_VOLTAGE_TOLERANCE_0P1V) ||
                 (voltage_delta < -(int32_t)ECU_AMS_CM200_VOLTAGE_TOLERANCE_0P1V));
        }
        else
        {
            data->ams_cm200_voltage_delta_0p1v = 0;
            data->ams_cm200_voltage_crosscheck_valid = false;
            data->ams_cm200_voltage_mismatch = false;
        }
        taskEXIT_CRITICAL();
        data->cm200_ready = cm200_torque_ready;
        if((uint32_t)(entry - supervisor_start_tick) >= 1000u)
        {
            stuck_tasks =
                (ecu_heartbeat_expired(data->apps_heartbeat_tick, entry, 500u) ? ECU_TASK_APPS : 0u) |
                (ecu_heartbeat_expired(data->bse_heartbeat_tick, entry, 500u) ? ECU_TASK_BSE : 0u) |
                (ecu_heartbeat_expired(data->bppc_heartbeat_tick, entry, 500u) ? ECU_TASK_BPPC : 0u) |
                (ecu_heartbeat_expired(data->rtd_heartbeat_tick, entry, 500u) ? ECU_TASK_RTD : 0u) |
                (ecu_heartbeat_expired(data->can_heartbeat_tick, entry, 500u) ? ECU_TASK_CAN : 0u) |
                (ecu_heartbeat_expired(data->cool_heartbeat_tick, entry, 1500u) ? ECU_TASK_COOL : 0u);
            data->task_heartbeat_fault = stuck_tasks != 0u;
        }
        data->canbus_fault = (data->canbus_rx_fault || data->canbus_tx_fault || data->canbus_hw_fault);

        raw_high = (HAL_GPIO_ReadPin(MTR_Fault_GPIO_Port, MTR_Fault_Pin) == GPIO_PIN_SET);
        const bool mtr_fault_raw = ECU_MTR_FAULT_ACTIVE_HIGH ? raw_high : !raw_high;
        data->cascadia_error = ecu_discrete_fault_update(&mtr_fault_filter,
                                                         mtr_fault_raw,
                                                         ECU_DISCRETE_ASSERT_SAMPLES,
                                                         ECU_DISCRETE_CLEAR_SAMPLES);

        raw_high = (HAL_GPIO_ReadPin(IMD_Fail_GPIO_Port, IMD_Fail_Pin) == GPIO_PIN_SET);
		data->imd_fail = ecu_discrete_fault_update(&imd_filter,
                                                    ECU_IMD_FAIL_ACTIVE_HIGH ? raw_high : !raw_high,
                                                    ECU_DISCRETE_ASSERT_SAMPLES,
                                                    ECU_DISCRETE_CLEAR_SAMPLES);

        raw_high = (HAL_GPIO_ReadPin(BMS_Fail_GPIO_Port, BMS_Fail_Pin) == GPIO_PIN_SET);
		data->bms_fail = ecu_discrete_fault_update(&bms_filter,
                                                    ECU_BMS_FAIL_ACTIVE_HIGH ? raw_high : !raw_high,
                                                    ECU_DISCRETE_ASSERT_SAMPLES,
                                                    ECU_DISCRETE_CLEAR_SAMPLES);

        data->bspd_ok_raw = (HAL_GPIO_ReadPin(BSPD_OK_GPIO_Port, BSPD_OK_Pin) == GPIO_PIN_SET);
		data->bspd_fail = ecu_discrete_fault_update(&bspd_filter,
                                                     ecu_bspd_raw_is_fault(data->bspd_ok_raw),
                                                     ECU_DISCRETE_ASSERT_SAMPLES,
                                                     ECU_DISCRETE_CLEAR_SAMPLES);

        data->hv_bms_warning = ecu_hv_bms_warning(&hv_bms_filter, data->bms_fail,
            data->board.cm200.dc_bus_voltage_0p1v,
            cm200_frame_age_ms(&data->board.cm200, CM200_FRAME_VOLTAGE, comms_now_ms),
            entry);

		/* No recent bus voltage is not proof that HV is off. */
		if(!data->tsal &&
		   (cm200_frame_age_ms(&data->board.cm200, CM200_FRAME_VOLTAGE, comms_now_ms) <= ECU_HV_MAX_AGE_MS) &&
		   !data->imd_fail && !data->bms_fail && !data->bspd_fail) set_ssa(100);
		else set_ssa(0);

//		data->hard_fault = (data->apps_fault ||
//				            data->bse_fault ||
//							data->coolant_fault ||
//							data->cascadia_error
//						    );
        base_hard_fault = (data->coolant_fault ||
                           data->torque_clamp_overrun_fault ||
                           /* ECU_TEST_RELAXED: goes to the CM200 supervisor. */
                           (data->cascadia_error && !ECU_TEST_RELAXED) ||
                           data->startup_fault ||
                           data->can_start_pending ||
                           data->task_heartbeat_fault);

        /* Missing CM200 feedback cannot prevent the ECU from initially
         * powering the controller, because the broadcasts may not exist until
         * Cascadia_ON is asserted.  A latched CM200 startup/runtime fault does
         * prevent another power attempt until MCU reset. */
        power_faults = (ecu_fault_inputs_t){
            .hard_fault = base_hard_fault,
            .apps_fault = data->apps_fault,
            .bse_fault = data->bse_fault,
            .bppc_fault = data->bppc_fault,
            .ams_fault = data->ams_fault,
            .canbus_fault = data->canbus_fault,
            .canbus_rx_fault = data->canbus_rx_fault,
            .canbus_tx_fault = data->canbus_tx_fault,
            .imd_fail = data->imd_fail,
            .bms_fail = data->bms_fail,
            .bspd_fail = data->bspd_fail,
            .cm200_fault = false,
        };

        if(data->rtd_trip_pulse_requested)
        {
            data->rtd_trip_pulse_requested = false;
            rtd_trip_pulse_active = true;
            rtd_trip_pulse_start = entry;
        }
        if(rtd_trip_pulse_active &&
           ((uint32_t)(entry - rtd_trip_pulse_start) >= ECU_RTD_TRIP_PULSE_MS))
        {
            rtd_trip_pulse_active = false;
        }

        /* CM200 LV power: soft faults (pedal plausibility, AMS/CAN comms,
         * SoP authority) already force zero torque through the torque gate.
         * Removing inverter power for them too power-cycled the CM200 on
         * every transient (POST gate/desat faults, 13 s restarts) and held it
         * off until the AMS SoC estimator had locked on. */
#if ECU_CM200_POWER_ON_SOFT_FAULTS
        cm200_power_faults = power_faults;
#else
        (void)power_faults;
        cm200_power_faults = (ecu_fault_inputs_t){ .hard_fault = base_hard_fault };
#endif
        cascadia_enable_allowed = (!ECU_OUTPUTS_INHIBITED &&
                                   !cm200_supervisor.startup_timeout_latched &&
                                   !cm200_supervisor.runtime_fault_latched &&
                                   !cm200_supervisor.power_off &&
                                   ecu_faults_clear(&cm200_power_faults));
        /* Sequence unchanged from the known-good DER26 build: MTR_EN, then
         * Cascadia_ON ECU_CM200_POWER_SEQUENCE_DELAY_MS later. Added: once
         * switched off, the CM200 stays off for ECU_CM200_MIN_OFF_MS before a
         * new sequence, counted from task start too, so an ECU reset always
         * gives the CM200 a full off period. Rapid off/on cycling (a flickering power fault) trips
         * the CM200 POST Hardware Gate/Desaturation fault (POST bit 0, VSM 7). */
        if(data->cascadia_en || data->cascadia_on)
        {
            cascadia_off_tick = entry;
        }
        if(cascadia_enable_allowed &&
           (data->cascadia_en ||
            ((uint32_t)(entry - cascadia_off_tick) >= ECU_CM200_MIN_OFF_MS)))
        {
            if(!data->cascadia_en)
            {
                set_cascadia_on(0);
                set_cascadia_enable(1);
                cascadia_enable_tick = entry;
            }
            else if((uint32_t)(entry - cascadia_enable_tick) >=
                    ECU_CM200_POWER_SEQUENCE_DELAY_MS)
            {
                set_cascadia_on(1);
            }
        }
        else
        {
            set_cascadia_on(0);
            set_cascadia_enable(0);
            cascadia_enable_tick = entry;
        }

        data->cm200_fault_now = cm200_immediate_fault || mtr_fault_raw;
        data->cm200_fault = ecu_cm200_supervisor_update(&cm200_supervisor,
                                                        data->cascadia_on,
                                                        cm200_feedback_ready,
                                                        cm200_immediate_fault ||
                                                        (data->cascadia_error && ECU_TEST_RELAXED),
                                                        entry);
        data->cm200_feedback_seen = cm200_supervisor.ever_ready;
        data->cm200_startup_timeout = cm200_supervisor.startup_timeout_latched;
        data->cm200_runtime_fault_latched = cm200_supervisor.runtime_fault_latched;

        if(data->cm200_startup_timeout || data->cm200_runtime_fault_latched ||
           cm200_supervisor.power_off)
        {
            set_cascadia_on(0);
            set_cascadia_enable(0);
        }

        data->hard_fault = (base_hard_fault ||
                            data->cm200_startup_timeout ||
                            data->cm200_runtime_fault_latched);
        data->soft_fault = (data->apps_fault ||
                            data->bse_fault ||
                            data->bppc_fault ||
                            data->cli_fault ||
                            data->acc_fault ||
                            data->canbus_fault ||
                            data->ams_fault ||
                            data->cm200_fault ||
                            data->current_model_residual_fault ||
                            data->dashboard_fault);

        /* Firmware_OK opens the shutdown circuit (AIRs). Hard faults, the
         * SDC discretes and the CM200 fault act immediately. AMS-health and
         * CAN faults act only after persisting ECU_SDC_SOFT_FAULT_PERSIST_MS,
         * so one bus error or a short AMS dropout zeroes torque without
         * dropping HV. Pedal plausibility is torque-only (rules require motor
         * power off, which the torque gate does). Missing SoP authority is a
         * limit, not a fault, and never opens the SDC. */
        sdc_soft_now = data->ams_health_fault ||
                       data->canbus_fault ||
                       data->canbus_rx_fault ||
                       data->canbus_tx_fault
#if ECU_SDC_ON_PEDAL_FAULTS
                       || data->apps_fault || data->bse_fault || data->bppc_fault
#endif
                       ;
        /* A flapping fault never shows ECU_SDC_SOFT_FAULT_RECOVER_MS of
         * continuous health, so it still trips and stays tripped. */
        sdc_soft_tripped = ecu_persistent_fault_update(&sdc_soft_filter,
                                                       sdc_soft_now,
                                                       entry,
                                                       ECU_SDC_SOFT_FAULT_PERSIST_MS,
                                                       ECU_SDC_SOFT_FAULT_RECOVER_MS)
#if ECU_TEST_RELAXED
            /* Lost AMS messages or CAN keep Firmware_OK low at start only. Later
             * they cut torque; the AMS opens the AIRs itself if it has to. */
            && sdc_soft_tripped
#endif
            ;
        data->sdc_soft_fault_tripped = sdc_soft_tripped;
        shutdown_faults = (ecu_fault_inputs_t){
            .hard_fault = data->hard_fault,
            .imd_fail = data->imd_fail,
            .bms_fail = data->bms_fail,
            .bspd_fail = data->bspd_fail,
            .cm200_fault = data->cm200_fault,
            .canbus_fault = sdc_soft_tripped,
        };
#if ECU_TEST_RELAXED
        /* HV stays on through an inverter fault while there are tries left. */
        inverter_seen_ready = inverter_seen_ready || !data->cm200_fault;
        shutdown_faults.cm200_fault = !inverter_seen_ready;
#endif

        firmware_ok_allowed = (!ECU_OUTPUTS_INHIBITED &&
                               !rtd_trip_pulse_active &&
                               ecu_faults_clear(&shutdown_faults));
        set_ecu_ok(firmware_ok_allowed);

        ecu_crash_alive(stuck_tasks, data->startup_fault, entry);
        logger_guard_poll(entry);
        side_task_guard_poll(data, entry);
        ecu_event_log_sample(data, stuck_tasks, comms_now_ms);
        ecu_pin_log_poll(comms_now_ms);
        if(!data->startup_fault && !data->task_heartbeat_fault)
        {
            ecu_watchdog_refresh();
        }
        ecu_dfu_poll(data);
        (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / ERR_FREQ));
    }
}
