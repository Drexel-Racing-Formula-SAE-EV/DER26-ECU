/**
 * @file board.h
 * @author Cole Bardin (cab572@drexel.edu)
 * @brief 
 * @version 0.1
 * @date 2023-04-24
 * 
 * @copyright Copyright (c) 2023
 * 
 */

#ifndef __BOARD_H_
#define __BOARD_H_

#include <stdbool.h>

#include "ext_drivers/stm32f767.h"
#include "ext_drivers/poten.h"
#include "ext_drivers/pressure_sensor.h"
#include "ext_drivers/canbus.h"
#include "ext_drivers/cli.h"
#include "ext_drivers/mpu6050.h"
#include "ext_drivers/dashboard.h"
#include "ext_drivers/flow_sensor.h"
#include "ext_drivers/ntc.h"
#include "ext_drivers/pwm.h"
#include "ext_drivers/ams.h"
#include "ext_drivers/cm200.h"

/* APPS calibration. Throttle = 100 - mean(sensor %), so *_0 is the count at
 * FULL pedal and *_100 the count at RELEASED pedal (map clamps 0..100 %).
 *
 * PROVISIONAL (2026-12-13): only the released counts were measured
 * (APPS1 3918, APPS2 3303, pedal released). Released anchors sit 5 % of span
 * below those readings, so a released pedal clamps to 0 % throttle. Full-pedal
 * points assume the previous calibration's spans (APPS1 700, APPS2 1100
 * counts) and decreasing counts with travel. Fail-safe if wrong: travel in the
 * other direction clamps to 0 % or leaves the fault window; a different span
 * gives a sensor split and an APPS fault. Replace with a measured full-pedal
 * sweep (`apps` CLI) before any driving. */
#define APPS1_0 3183
#define APPS1_100 3883
#define APPS2_0 2148
#define APPS2_100 3248
/* Per-sensor fault windows (counts): ~150 below full, ~120-150 above released,
 * and below the 3.3 V rail (4095) so an open/pulled-up input still faults. */
#define APPS1_FAULT_MIN 3033
#define APPS1_FAULT_MAX 4040
#define APPS2_FAULT_MIN 1998
#define APPS2_FAULT_MAX 3453

// 0.12V - 1.8V * (3/2) resistor divider => 0.18V - 2.7V
#define BSE1_MIN 280 //Brake emulator min: 155 //Theoretical value (ADC max): 339
#define BSE1_MAX 1600 //Brake emulator max: 2240 //Theoretical value (ADC max): 1900
// 0.14V -1.8V *(3/2) => 0.21V - 2.7V
#define BSE2_MIN 280 //Brake emulator min: 175 //Theoretical value (ADC max): 810
#define BSE2_MAX 1200//Brake emulator max: 2250 //Theoretical value (ADC max): 2158
#define BSE_IMPLAUSIBILITY_MAX 3000
#define BSE_IMPLAUSIBILITY_MIN 100

// TODO: Calibrate
// 0.5V-4.5V Sensor output * 2/3 VDiv = 0.33V-3V * 4095 / 3.3V = 413Ct-3723Ct
#define COOL_PRESS_MIN 413
#define COOL_PRESS_MAX 3723

#define BSE1_ADC_CH 13
#define BSE2_ADC_CH 9
#define COOL_PRESS_ADC_CH 7
#define COOL_TEMP1_CH 15
#define COOL_TEMP2_CH 14

#define CM_CANBUS_ID 0x0C0

typedef struct {
	stm32f767_t stm32f767;
	poten_t apps1;
	poten_t apps2;
	pressure_sensor_t bse1;
	pressure_sensor_t bse2;
	pressure_sensor_t cool_pressure;
 	flow_sensor_t cool_flow;
 	ntc_t cool_temp1;
 	ntc_t cool_temp2;
 	pwm_t cool_pump;
 	canbus_t canbus;
	cli_t cli;
	mpu6050_t mpu6050;
	dashboard_t dashboard;
	pwm_t ssa;
	ams_t ams;
	cm200_t cm200;
} board_t;

void board_init(board_t *dev);

#endif
