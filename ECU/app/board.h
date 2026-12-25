/**
 * @file board.h
 * @author Mahad Faisal* (2026 changes)
 * @note First version by Cole Bardin (cab572@drexel.edu)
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

#include "board/stm32f767.h"
#include "drivers/sensors/poten.h"
#include "drivers/sensors/pressure_sensor.h"
#include "drivers/canbus.h"
#include "app/cli.h"
#include "drivers/sensors/mpu6050.h"
#include "drivers/outputs/dashboard.h"
#include "drivers/sensors/flow_sensor.h"
#include "drivers/outputs/pwm.h"
#include "drivers/ams_link/ams.h"
#include "drivers/cm200.h"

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
#define BSE1_ADC_CH 13
#define BSE2_ADC_CH 9

#define CM_CANBUS_ID 0x0C0

typedef struct {
	stm32f767_t stm32f767;
	poten_t apps1;
	poten_t apps2;
	pressure_sensor_t bse1;
	pressure_sensor_t bse2;
 	flow_sensor_t cool_flow;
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
void board_accelerometer_init(board_t *dev);

#endif
