/* Written by Tools/settings.py from config/settings.toml. Change it there.
 * Author: Mahad Faisal* (2026)
 * Included by ecu_config.h, after the switches of the build. */
#ifndef ECU_SETTINGS_H
#define ECU_SETTINGS_H
#ifndef ECU_TEST_RELAXED
#error "Include the config header of the board instead"
#endif

/* pedal */
#define ECU_WHEELS_UP_MOTORING_CEILING_0P1NM 1500            /* pedal.full_torque: 150 Nm */
#define MAXTRQ 200                                           /* pedal.full_torque_75: 200 Nm */
#define ECU_PEDAL_DEADBAND_PERCENT 8                         /* pedal.deadband: 8 % */
#define PLAUSIBILITY_THRESH 10                               /* pedal.mismatch: 10 % */
#define ECU_APPS_IMPLAUSIBILITY_LIMIT_MS 90u                 /* pedal.mismatch_time: 90 ms */
#ifndef ECU_APPS_MISMATCH_WARN_ONLY
#if ECU_WHEELS_UP_60S
#define ECU_APPS_MISMATCH_WARN_ONLY 1                        /* pedal.mismatch_warns: no, wheels_up yes */
#else
#define ECU_APPS_MISMATCH_WARN_ONLY 0
#endif
#endif
#define ECU_PEDAL_RELEASE_AFTER_MS 500u                      /* pedal.release_after_cut: 500 ms */

/* pedal_calibration */
#define APPS1_0 3183                                         /* pedal_calibration.sensor1_full: 3183 counts */
#define APPS1_100 3883                                       /* pedal_calibration.sensor1_released: 3883 counts */
#define APPS2_0 2148                                         /* pedal_calibration.sensor2_full: 2148 counts */
#define APPS2_100 3248                                       /* pedal_calibration.sensor2_released: 3248 counts */
#define APPS1_FAULT_MIN 3033                                 /* pedal_calibration.sensor1_fault_low: 3033 counts */
#define APPS1_FAULT_MAX 4040                                 /* pedal_calibration.sensor1_fault_high: 4040 counts */
#define APPS2_FAULT_MIN 1998                                 /* pedal_calibration.sensor2_fault_low: 1998 counts */
#define APPS2_FAULT_MAX 3453                                 /* pedal_calibration.sensor2_fault_high: 3453 counts */

/* brake */
#define BRAKE_LIGHT_THRESH 5                                 /* brake.light_on: 5 % */
#define ECU_RTD_BRAKE_MIN_PERCENT 30.0f                      /* brake.needed_to_start: 30 % */
#define ECU_BSE_IMPLAUSIBILITY_LIMIT_MS 90u                  /* brake.mismatch_time: 90 ms */
#ifndef ECU_BSE_MISMATCH_WARN_ONLY
#if !(ECU_WHEELS_UP_60S || ECU_DRIVE_60S)
#define ECU_BSE_MISMATCH_WARN_ONLY 0                         /* brake.mismatch_warns: yes, bench no */
#else
#define ECU_BSE_MISMATCH_WARN_ONLY 1
#endif
#endif
#define BSE1_MIN 421                                         /* brake.sensor1_released: 421 counts */
#define BSE1_MAX 1566                                        /* brake.sensor1_full: 1566 counts */
#define BSE2_MIN 420                                         /* brake.sensor2_released: 420 counts */
#define BSE2_MAX 1274                                        /* brake.sensor2_full: 1274 counts */
#define BSE_IMPLAUSIBILITY_MIN 100                           /* brake.fault_low: 100 counts */
#define BSE_IMPLAUSIBILITY_MAX 3000                          /* brake.fault_high: 3000 counts */

/* brake_and_pedal */
#define BPPC_BSE_THRESH 10                                   /* brake_and_pedal.brake: 10 % */
#define BPPC_APPS_H_THRESH 18                                /* brake_and_pedal.pedal: 18 % */
#define BPPC_APPS_L_THRESH 1                                 /* brake_and_pedal.pedal_clear: 1 % */
#define ECU_BPPC_SAMPLES 5u                                  /* brake_and_pedal.time: 50 ms */

/* torque */
#define ECU_TORQUE_RISE_STEP_0P1NM 100u                      /* torque.rise_rate: 1000 Nm/s */
#define ECU_TORQUE_FALL_STEP_0P1NM 200u                      /* torque.fall_rate: 2000 Nm/s */

/* current_limiter */
#if ECU_DRIVE_60S
#define ECU_CHAR_CURRENT_LIMIT_A 70.0f                       /* current_limiter.limit: 50 A, drive 70 A */
#else
#define ECU_CHAR_CURRENT_LIMIT_A 50.0f
#endif
#define ECU_CHAR_TARGET_FRACTION 0.95f                       /* current_limiter.aim: 0.95 of limit */
#define ECU_CHAR_OVER_FRACTION 0.7f                          /* current_limiter.back_off: 0.7 of limit */
#define ECU_CHAR_CLEAR_FRACTION 0.8f                         /* current_limiter.low_again: 0.8 of limit */
#define ECU_CHAR_LIMIT_RATE_UP_NM_S 500.0f                   /* current_limiter.rise_rate: 500 Nm/s */
#define ECU_CHAR_LIMIT_RATE_OVER_NM_S 500.0f                 /* current_limiter.over_rate: 500 Nm/s */
#define ECU_CHAR_LIMIT_HEADROOM_NM 10.0f                     /* current_limiter.headroom: 10 Nm */
#define ECU_CHAR_RESUME_MS 500u                              /* current_limiter.resume_time: 500 ms */
#define ECU_CHAR_SPEED_LEAD_S 0.06f                          /* current_limiter.motor_lag: 0.06 s */
#define ECU_CHAR_GAIN_START 0.75f                            /* current_limiter.gain_start: 0.75 W/W */
#define ECU_CHAR_GAIN_MIN 0.4f                               /* current_limiter.gain_min: 0.4 W/W */
#define ECU_CHAR_GAIN_MAX 0.95f                              /* current_limiter.gain_max: 0.95 W/W */
#define ECU_CHAR_GAIN_STEP 0.5f                              /* current_limiter.gain_step: 0.5 share */
#define ECU_CHAR_GAIN_MIN_LOAD 0.4f                          /* current_limiter.gain_min_load: 0.4 of limit */
#define ECU_CHAR_TRIP_TIME_MS 300u                           /* current_limiter.trip_time: 300 ms */
#define ECU_CHAR_TRIP_CLEAR_MS 1500u                         /* current_limiter.trip_clear: 1500 ms */

/* start */
#define ECU_RTD_BUZZ_TIME_MS 2000u                           /* start.buzzer: 2000 ms */
#define ECU_RTD_BUZZ_FAULT_MS 200u                           /* start.buzzer_fault: 200 ms */
#define ECU_HV_ON_0P1V 1500                                  /* start.hv_on: 150 V */
#define ECU_HV_OFF_0P1V 1200                                 /* start.hv_off: 120 V */
#if ECU_WHEELS_UP_60S
#define ECU_HV_MAX_AGE_MS 5000u                              /* start.hv_max_age: 2000 ms, wheels_up 5000 ms, test 5000 ms */
#elif ECU_TEST_RELAXED
#define ECU_HV_MAX_AGE_MS 5000u
#else
#define ECU_HV_MAX_AGE_MS 2000u
#endif
#define ECU_CM200_POWER_SEQUENCE_DELAY_MS 3000u              /* start.inverter_wait: 3000 ms */
#ifndef ECU_CM200_MIN_OFF_MS
#define ECU_CM200_MIN_OFF_MS 5000u                           /* start.inverter_min_off: 5000 ms */
#endif

/* fault_times */
#if ECU_WHEELS_UP_60S
#define ECU_RTD_FAULT_HOLD_MS 5000u                          /* fault_times.lose_ready: 2000 ms, wheels_up 5000 ms, test 5000 ms */
#elif ECU_TEST_RELAXED
#define ECU_RTD_FAULT_HOLD_MS 5000u
#else
#define ECU_RTD_FAULT_HOLD_MS 2000u
#endif
#define ECU_RTD_FAULT_RECOVER_MS 100u                        /* fault_times.lose_ready_recover: 100 ms */
#ifndef ECU_SDC_SOFT_FAULT_PERSIST_MS
#if ECU_WHEELS_UP_60S
#define ECU_SDC_SOFT_FAULT_PERSIST_MS 5000u                  /* fault_times.open_shutdown: 2000 ms, wheels_up 5000 ms */
#else
#define ECU_SDC_SOFT_FAULT_PERSIST_MS 2000u
#endif
#endif
#ifndef ECU_SDC_SOFT_FAULT_RECOVER_MS
#define ECU_SDC_SOFT_FAULT_RECOVER_MS 100u                   /* fault_times.open_shutdown_clear: 100 ms */
#endif
#define ECU_RTD_TRIP_PULSE_MS 100u                           /* fault_times.shutdown_pulse: 100 ms */
#if ECU_WHEELS_UP_60S
#define ECU_CM200_FEEDBACK_HOLD_MS 5000u                     /* fault_times.inverter_lost: 2000 ms, wheels_up 5000 ms, test 5000 ms */
#elif ECU_TEST_RELAXED
#define ECU_CM200_FEEDBACK_HOLD_MS 5000u
#else
#define ECU_CM200_FEEDBACK_HOLD_MS 2000u
#endif
#define ECU_CM200_STARTUP_GRACE_MS 10000u                    /* fault_times.inverter_first: 10000 ms */
#define ECU_CM200_LOST_MS 50u                                /* fault_times.inverter_release: 50 ms */
#define ECU_DISCRETE_ASSERT_SAMPLES 10u                      /* fault_times.fault_input: 100 ms */
#define ECU_DISCRETE_CLEAR_SAMPLES 25u                       /* fault_times.fault_input_clear: 250 ms */
#define ECU_RTD_ASSERT_SAMPLES 5u                            /* fault_times.hv_input: 100 ms */

/* inverter_retry */
#define ECU_CM200_FAULT_RETRIES 3u                           /* inverter_retry.tries: 3 times */
#define ECU_CM200_FAULT_CLEAR_MS 500u                        /* inverter_retry.clear: 500 ms */
#define ECU_CM200_FAULT_FORGET_MS 60000u                     /* inverter_retry.forget: 60000 ms */
#define ECU_CM200_FAULT_POWER_OFF_MS 2000u                   /* inverter_retry.power_off: 2000 ms */

/* warnings */
#define ECU_HV_BMS_WARN_0P1V 1000                            /* warnings.hv_after_bms_volts: 100 V */
#define ECU_HV_BMS_WARN_MS 5000u                             /* warnings.hv_after_bms_time: 5000 ms */
#define ECU_AMS_CM200_VOLTAGE_TOLERANCE_0P1V 200u            /* warnings.ams_inverter_volts: 20 V */

/* cooling */
#define ECU_COOLANT_PUMP_DEFAULT_PERCENT 100u                /* cooling.pump: 100 % */
#ifndef ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED
#if !(ECU_WHEELS_UP_60S || ECU_DRIVE_60S)
#define ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED 1        /* cooling.temp_sensors: no, bench yes */
#else
#define ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED 0
#endif
#endif
#ifndef ECU_COOLANT_FLOW_SENSOR_REQUIRED
#if !(ECU_WHEELS_UP_60S || ECU_DRIVE_60S)
#define ECU_COOLANT_FLOW_SENSOR_REQUIRED 1                   /* cooling.flow_sensor: no, bench yes */
#else
#define ECU_COOLANT_FLOW_SENSOR_REQUIRED 0
#endif
#endif
#define ECU_COOLING_MAX_FLUID_C 85.0f                        /* cooling.max_temp: 85 C */
#define ECU_COOLING_CLEAR_FLUID_C 80.0f                      /* cooling.clear_temp: 80 C */
#define ECU_COOLING_MAX_TEMP_DELTA_C 25.0f                   /* cooling.max_temp_rise: 25 C */
#define ECU_COOLING_MIN_FLOW_LPM 5.0f                        /* cooling.min_flow: 5 L/min */
#define ECU_COOLING_MAX_PRESSURE_PSI 40.0f                   /* cooling.max_pressure: 40 psi */
#define ECU_COOLING_TRIP_SAMPLES 3u                          /* cooling.trip_time: 600 ms */
#define ECU_COOLING_CLEAR_SAMPLES 10u                        /* cooling.clear_time: 2000 ms */
#define ECU_COOLING_STARTUP_SAMPLES 25u                      /* cooling.start_time: 5000 ms */

/* logging */
#ifndef ECU_DATA_LOGGER_DEFAULT_HZ
#define ECU_DATA_LOGGER_DEFAULT_HZ 10u                       /* logging.rate: 10 Hz */
#endif

#endif
