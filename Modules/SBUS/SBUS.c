/*
 * SBUS.c
 *
 *  Created on: Jun 19, 2025
 *      Author: Konstantin
 */
#include "SBUS/SBUS.h"
#include "Other_func/other_func.h"
volatile ArmStatus arm_state = DISARMED;   /* ← здесь уже БЕЗ extern */
volatile uint16_t  throttle  = 500;
uint8_t  SBUS_Buffer[25]     = {0};
uint16_t CH[16] = {0};


void processSBUS()
{
	CH[0] = ((int16_t) SBUS_Buffer[1] >> 0 | ((int16_t) SBUS_Buffer[2] << 8)) & 0x07FF;
	CH[1] = ((int16_t) SBUS_Buffer[2] >> 3 | ((int16_t) SBUS_Buffer[3] << 5)) & 0x07FF;
	CH[2] = ((int16_t) SBUS_Buffer[3] >> 6 | ((int16_t) SBUS_Buffer[4] << 2)
			| (int16_t) SBUS_Buffer[5] << 10) & 0x07FF;
	CH[3] = ((int16_t) SBUS_Buffer[5] >> 1 | ((int16_t) SBUS_Buffer[6] << 7)) & 0x07FF;
	CH[4] = ((int16_t) SBUS_Buffer[6] >> 4 | ((int16_t) SBUS_Buffer[7] << 4)) & 0x07FF;
	CH[5] = ((int16_t) SBUS_Buffer[7] >> 7 | ((int16_t) SBUS_Buffer[8] << 1)
			| (int16_t) SBUS_Buffer[9] << 9) & 0x07FF;
	CH[6] = ((int16_t) SBUS_Buffer[9] >> 2 | ((int16_t) SBUS_Buffer[10] << 6)) & 0x07FF;
	CH[7] = ((int16_t) SBUS_Buffer[10] >> 5 | ((int16_t) SBUS_Buffer[11] << 3)) & 0x07FF;
	CH[8] = ((int16_t) SBUS_Buffer[12] << 0 | ((int16_t) SBUS_Buffer[13] << 8)) & 0x07FF;
	CH[9] = ((int16_t) SBUS_Buffer[13] >> 3 | ((int16_t) SBUS_Buffer[14] << 5)) & 0x07FF;
	CH[10] = ((int16_t) SBUS_Buffer[14] >> 6 | ((int16_t) SBUS_Buffer[15] << 2)
			| (int16_t) SBUS_Buffer[16] << 10) & 0x07FF;
	CH[11] = ((int16_t) SBUS_Buffer[16] >> 1 | ((int16_t) SBUS_Buffer[17] << 7)) & 0x07FF;
	CH[12] = ((int16_t) SBUS_Buffer[17] >> 4 | ((int16_t) SBUS_Buffer[18] << 4)) & 0x07FF;
	CH[13] = ((int16_t) SBUS_Buffer[18] >> 7 | ((int16_t) SBUS_Buffer[19] << 1)
			| (int16_t) SBUS_Buffer[20] << 9) & 0x07FF;
	CH[14] = ((int16_t) SBUS_Buffer[20] >> 2 | ((int16_t) SBUS_Buffer[21] << 6)) & 0x07FF;
	CH[15] = ((int16_t) SBUS_Buffer[21] >> 5 | ((int16_t) SBUS_Buffer[22] << 3)) & 0x07FF;

}


void Decoding_Channel()
{
	arm_state  = (CH[4] > 1500) ? ARMED : DISARMED;
	if(arm_state  == ARMED)
	{
		throttle = (CH[2] - 240.0) * (1000.0 - 500.0) / (1850.0 - 240.0) + 500.0;
	}
	else
	{
		throttle = 500;

	}
}
