/*
 * Filter.h
 *
 *  Created on: Jun 19, 2025
 *      Author: Konstantin
 */

#ifndef FILTER_FILTER_H_
#define FILTER_FILTER_H_

#include "arm_math.h"

extern void Filter_Init();
extern void Filter(float32_t *in_accel, float32_t *out_accel, float32_t *in_gyro, float32_t *out_gyro);
extern void EMA_Filter(float32_t *in, float32_t *out, uint8_t len, float32_t alpha);
#endif /* FILTER_FILTER_H_ */
