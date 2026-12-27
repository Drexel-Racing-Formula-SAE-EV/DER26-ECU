/*
 * mpu6050.c
 *
 *  Created on: Feb 19, 2024
 *      Author: Mahad Faisal* (2026 changes)
 *      First version by: Cole Bardin & Azmain Yousuf
 */

#include "drivers/sensors/mpu6050.h"

const float GRYO_DIVS[4] = {131.0, 65.5, 32.8, 16.4};
const float ACC_DIVS[4] = {16384.0, 8192.0, 4096.0, 2048.0};

int mpu6050_init(mpu6050_t *dev, mpu6050_config_t *conf, I2C_HandleTypeDef *hi2c){
	uint8_t temp_data;
	HAL_StatusTypeDef ret = 0;

	if((dev == NULL) || (conf == NULL) || (hi2c == NULL) ||
	   ((unsigned)conf->gyro_scale >= 4u) || ((unsigned)conf->acc_scale >= 4u))
	{
		return HAL_ERROR;
	}

	dev->addr_7bit = conf->addr_7bit;
	dev->hi2c = hi2c;
	dev->temp = 0.0;
	dev->x_acc = 0.0;
	dev->y_acc = 0.0;
	dev->z_acc = 0.0;
	dev->x_gyro = 0.0;
	dev->y_gyro = 0.0;
	dev->z_gyro = 0.0;
	dev->gyro_div = GRYO_DIVS[conf->gyro_scale];
	dev->acc_div = ACC_DIVS[conf->acc_scale];

	ret |= HAL_I2C_IsDeviceReady(dev->hi2c, (dev->addr_7bit << 1), 3u, 50u);

	temp_data = conf->sample_rate_divisor;
	ret |= HAL_I2C_Mem_Write(dev->hi2c, (dev->addr_7bit << 1), REG_SMPLRT_DIV, I2C_MEMADD_SIZE_8BIT, &temp_data, 1, 50u);

	temp_data = conf->lowpass_filter;
	temp_data |= conf->external_sync << 3;
	ret |= HAL_I2C_Mem_Write(dev->hi2c, (dev->addr_7bit << 1), REG_CONFIG, I2C_MEMADD_SIZE_8BIT, &temp_data, 1, 50u);

	temp_data = conf->gyro_scale << 3;
	ret |= HAL_I2C_Mem_Write(dev->hi2c, (dev->addr_7bit << 1), REG_CONFIG_GYRO, I2C_MEMADD_SIZE_8BIT, &temp_data, 1, 50u);

	temp_data = conf->acc_scale << 3;
	ret |= HAL_I2C_Mem_Write(dev->hi2c, (dev->addr_7bit << 1), REG_CONFIG_ACC, I2C_MEMADD_SIZE_8BIT, &temp_data, 1, 50u);

	temp_data = conf->clock;
	ret |= HAL_I2C_Mem_Write(dev->hi2c, (dev->addr_7bit << 1), REG_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &temp_data, 1, 50u);

	return ret;
}

static int read_sample(mpu6050_t *dev, uint8_t reg, uint32_t timeout_ms){
	HAL_StatusTypeDef ret;
	uint8_t data[MPU6050_SAMPLE_BYTES] = {0};
	int16_t x_accR;
	int16_t y_accR;
	int16_t z_accR;
	int16_t tempR;
	int16_t x_gyroR;
	int16_t y_gyroR;
	int16_t z_gyroR;

	if((dev == NULL) || (dev->hi2c == NULL) || (dev->acc_div == 0.0f) || (dev->gyro_div == 0.0f))
	{
		return HAL_ERROR;
	}

	ret = HAL_I2C_Mem_Read(dev->hi2c, (dev->addr_7bit << 1), reg, I2C_MEMADD_SIZE_8BIT, data, MPU6050_SAMPLE_BYTES, timeout_ms);
	dev->error = ret;
    if(ret != HAL_OK)
    {
        return ret;
    }

    x_accR = (int16_t)(((uint16_t)data[0] << 8u) | data[1]);
    y_accR = (int16_t)(((uint16_t)data[2] << 8u) | data[3]);
    z_accR = (int16_t)(((uint16_t)data[4] << 8u) | data[5]);
    tempR = (int16_t)(((uint16_t)data[6] << 8u) | data[7]);
    x_gyroR = (int16_t)(((uint16_t)data[8] << 8u) | data[9]);
    y_gyroR = (int16_t)(((uint16_t)data[10] << 8u) | data[11]);
    z_gyroR = (int16_t)(((uint16_t)data[12] << 8u) | data[13]);
    dev->x_acc = (float)x_accR/ dev->acc_div;
    dev->y_acc = (float)y_accR / dev->acc_div;
    dev->z_acc = (float)z_accR / dev->acc_div;
    dev->x_gyro = (float)x_gyroR / dev->gyro_div;
    dev->y_gyro = (float)y_gyroR / dev->gyro_div;
    dev->z_gyro = (float)z_gyroR / dev->gyro_div;
    dev->temp = ((float)(tempR) / 340.0) + 36.53;

    return ret;
}

int mpu6050_read(mpu6050_t *dev){
	return read_sample(dev, ACCEL_XOUT_H, 200u);
}

int mpu6050_fifo_start(mpu6050_t *dev){
	/* Stop and empty it, then acceleration, temperature and rotation, then start it. */
	static const uint8_t setup[3][2] = {{REG_USER_CTRL, 0x04u}, {REG_FIFO_EN, 0xF8u}, {REG_USER_CTRL, 0x40u}};
	HAL_StatusTypeDef ret = HAL_OK;

	if((dev == NULL) || (dev->hi2c == NULL))
	{
		return HAL_ERROR;
	}
	for(uint32_t i = 0u; (i < 3u) && (ret == HAL_OK); i++)
	{
		uint8_t value = setup[i][1];
		ret = HAL_I2C_Mem_Write(dev->hi2c, (dev->addr_7bit << 1), setup[i][0], I2C_MEMADD_SIZE_8BIT, &value, 1, 50u);
	}
	dev->error = ret;
	return ret;
}

int mpu6050_fifo_count(mpu6050_t *dev, uint16_t *bytes){
	uint8_t data[2] = {0};

	if((dev == NULL) || (dev->hi2c == NULL) || (bytes == NULL))
	{
		return HAL_ERROR;
	}
	dev->error = HAL_I2C_Mem_Read(dev->hi2c, (dev->addr_7bit << 1), REG_FIFO_COUNT_H, I2C_MEMADD_SIZE_8BIT, data, 2, 50u);
	*bytes = (uint16_t)(((uint16_t)data[0] << 8u) | data[1]);
	return dev->error;
}

int mpu6050_fifo_read(mpu6050_t *dev){
	return read_sample(dev, REG_FIFO_R_W, 50u);
}
