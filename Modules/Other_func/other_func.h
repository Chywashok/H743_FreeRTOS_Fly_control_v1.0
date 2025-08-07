/*
 * math_and_filter.h
 *
 *  Created on: May 19, 2025
 *      Author: Konstantin
 */

#ifndef OTHER_FUNC_OTHER_FUNC_H_
#define OTHER_FUNC_OTHER_FUNC_H_
#include "main.h"
#include "arm_math.h"
#include "SBUS/SBUS.h"
typedef float Vector3f[3];
typedef float Matrix3f[3][3];


extern void V3fTransform(Vector3f V, Matrix3f M, Vector3f Vres);
extern void PID();
extern void PWM_INIT(TIM_HandleTypeDef *htim);
extern void Parsing_uart(char buf[8]);

extern float32_t Kp, Ki, Kd;
extern uint8_t buffer[8];
extern float32_t PWM1, PWM2, PWM3, PWM4;


#endif /* OTHER_FUNC_OTHER_FUNC_H_ */
