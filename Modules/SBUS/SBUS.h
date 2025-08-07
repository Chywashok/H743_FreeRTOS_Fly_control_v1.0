/*
 * SBUS.h
 *
 *  Created on: Jun 19, 2025
 *      Author: Konstantin
 */

#ifndef SBUS_SBUS_H_
#define SBUS_SBUS_H_
#include "main.h"


extern void Decoding_Channel();
extern void processSBUS();

typedef enum { DISARMED = 0, ARMED = 1 } ArmStatus;
extern volatile ArmStatus arm_state;   /* текущий статус */
extern volatile uint16_t  throttle;    /* газ 500-1000 */
extern uint8_t  SBUS_Buffer[25];
#endif /* SBUS_SBUS_H_ */
