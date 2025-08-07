/*
 * qmc5883l.h
 *
 *  Created on: May 19, 2025
 *      Author: Konstantin
 */

#ifndef QMC5883L_QMC5883L_H_
#define QMC5883L_QMC5883L_H_
#include "main.h"
#include "arm_math.h"

extern void QMC5883L_ReadRawData(I2C_HandleTypeDef *i2c1);
extern void QMC5883L_Init(I2C_HandleTypeDef *i2c1);

extern float32_t Magnitometr[3];
extern float32_t MagnitM[3][3];
extern float32_t MagnitCalibr[3];
extern float32_t MagnitFilter[3];
#endif /* QMC5883L_QMC5883L_H_ */
