/*
 * MPU6000.c
 *
 *  Created on: May 15, 2025
 *      Author: Konstantin
 */


#include "MPU6000/mpu6000.h"
#include "cmsis_os.h"

float32_t Accel[3] = {0};
float32_t AccelCalibr[3] = {0};
float32_t AccelShift[3] = {0.056719, -0.012215, -0.081367};
float32_t AccelM[3][3] = {
        {0.995481f, -0.001514f, -0.002081f},
        {-0.001514f, 0.989255f, 0.002514f},
        {-0.002081f, 0.002514f, 0.996747f}
    };
float32_t AccelFilter[3] = {0};


float32_t Gyro[3] = {0};
uint8_t who_am_i = 0;
float32_t GyroMean[3] = {0};
float32_t GyroFilter[3] = {0};



void who_am_I(SPI_HandleTypeDef *hspi) {
	uint8_t reg = 0x75 | 0x80;
	HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(hspi, &reg, 1, HAL_MAX_DELAY);
	HAL_SPI_Receive(hspi, &who_am_i, 1, HAL_MAX_DELAY);
	HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_SET);

}

static HAL_StatusTypeDef MPU6000_WriteReg(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t value) {
	HAL_StatusTypeDef ret;
	uint8_t data[2] = { reg, value };
	HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_RESET);
	ret = HAL_SPI_Transmit(hspi, data, 2, 100);
	HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_SET);
	HAL_Delay(10);
	return ret;
}

void MPU6000_Init(SPI_HandleTypeDef *hspi) {
	HAL_StatusTypeDef ret;
	ret = MPU6000_WriteReg(hspi, 0x6B, 0x80);
	if (ret != HAL_OK) {
			__HAL_SPI_DISABLE(hspi);
			__HAL_SPI_ENABLE(hspi);
		}
	ret = MPU6000_WriteReg(hspi, 0x6B, 0x00);
	if (ret != HAL_OK) {
		__HAL_SPI_DISABLE(hspi);
		__HAL_SPI_ENABLE(hspi);
	} // Сброс питания
	HAL_Delay(100);
	ret = MPU6000_WriteReg(hspi, 0x19, 0x00);
	if (ret != HAL_OK) {
		__HAL_SPI_DISABLE(hspi);
		__HAL_SPI_ENABLE(hspi);
	} // Sample Rate Divider (1 кГц)
	ret = MPU6000_WriteReg(hspi, 0x1A, 0x03);
	if (ret != HAL_OK) {
		__HAL_SPI_DISABLE(hspi);
		__HAL_SPI_ENABLE(hspi);
	} // DLPF = 44 Hz
	ret = MPU6000_WriteReg(hspi, 0x1B, 0x08);
	if (ret != HAL_OK) {
		__HAL_SPI_DISABLE(hspi);
		__HAL_SPI_ENABLE(hspi);
	} // Gyro ±500 °/s
	ret = MPU6000_WriteReg(hspi, 0x1C, 0x08);
	if (ret != HAL_OK) {
		__HAL_SPI_DISABLE(hspi);
		__HAL_SPI_ENABLE(hspi);
	} // Accel ±4g
}

void Accel_Read(SPI_HandleTypeDef *hspi) {
	HAL_StatusTypeDef ret;
	uint8_t tx[7] = { 0 };
	uint8_t rx[7] = { 0 };

	tx[0] = 0x3B | 0x80;  // Read, start from ACCEL_XOUT_H

	HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_RESET);
	ret = HAL_SPI_TransmitReceive(hspi, tx, rx, 7, 100);
	HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_SET);
	if (ret == HAL_OK) {
		// Распаковка данных
		Accel[0] = (((int16_t) (rx[1] << 8 | rx[2])) / 8192.0f) - AccelShift[0];
		Accel[1] = (((int16_t) (rx[3] << 8 | rx[4])) / 8192.0f) - AccelShift[1];
		Accel[2] = (((int16_t) (rx[5] << 8 | rx[6])) / 8192.0f) - AccelShift[2];
	} else {
		__HAL_SPI_DISABLE(hspi);
		osDelay(1);
		__HAL_SPI_ENABLE(hspi);
	}
}

void Gyro_ReadMean(SPI_HandleTypeDef *hspi) {
	HAL_StatusTypeDef ret;
	uint32_t i = 0;
	uint8_t tx[7] = { 0 };
	uint8_t rx[7] = { 0 };
	tx[0] = 0x43 | 0x80;

	while (i < 5000) {
		HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_RESET);
		ret = HAL_SPI_TransmitReceive(hspi, tx, rx, 7, 100);
		HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_SET);
		if (ret == HAL_OK) {
			// Распаковка данных
			GyroMean[0] += ((int16_t) (rx[1] << 8 | rx[2])) / 65.5f;
			GyroMean[1] += ((int16_t) (rx[3] << 8 | rx[4])) / 65.5f;
			GyroMean[2] += ((int16_t) (rx[5] << 8 | rx[6])) / 65.5f;
		} else {
			__HAL_SPI_DISABLE(hspi);
			osDelay(1);
			__HAL_SPI_ENABLE(hspi);
		}
		i++;
		osDelay(1);
	}
	GyroMean[0] = GyroMean[0] / i;
	GyroMean[1] = GyroMean[1] / i;
	GyroMean[2] = GyroMean[2] / i;
}

void Gyro_Read(SPI_HandleTypeDef *hspi) {
	HAL_StatusTypeDef ret;
	uint8_t tx[7] = { 0 };
	uint8_t rx[7] = { 0 };
	tx[0] = 0x43 | 0x80;

	HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_RESET);
	ret = HAL_SPI_TransmitReceive(hspi, tx, rx, 7, 100);
	HAL_GPIO_WritePin(SPI4_CS_GPIO_Port, SPI4_CS_Pin, GPIO_PIN_SET);
	if (ret == HAL_OK) {
		// Распаковка данных
		Gyro[0] = ((int16_t) (rx[1] << 8 | rx[2])) / 65.5f - GyroMean[0];
		Gyro[1] = ((int16_t) (rx[3] << 8 | rx[4])) / 65.5f - GyroMean[1];
		Gyro[2] = ((int16_t) (rx[5] << 8 | rx[6])) / 65.5f - GyroMean[2];
	} else {
		__HAL_SPI_DISABLE(hspi);
		osDelay(1);
		__HAL_SPI_ENABLE(hspi);
	}
}
