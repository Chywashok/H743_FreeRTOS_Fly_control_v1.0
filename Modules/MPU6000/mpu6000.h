/*
 * MPU6000.h
 *
 *  Created on: May 15, 2025
 *      Author: Konstantin
 */

#ifndef MPU6000_MPU6000_H_
#define MPU6000_MPU6000_H_
#include "main.h"
#include "arm_math.h"
extern void who_am_I(SPI_HandleTypeDef *hspi);
extern void MPU6000_Init(SPI_HandleTypeDef *hspi);
extern void Accel_Read(SPI_HandleTypeDef *hspi);
extern void Gyro_Read(SPI_HandleTypeDef *hspi);
extern void Gyro_ReadMean(SPI_HandleTypeDef *hspi);
extern float32_t Accel[3];
extern float32_t AccelCalibr[3];
extern float32_t AccelM[3][3];
extern float32_t Gyro[3];
extern float32_t AccelFilter[3];
extern float32_t GyroFilter[3];
#endif /* MPU6000_MPU6000_H_ */
