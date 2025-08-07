/*
 * math_and_filter.c
 *
 *  Created on: May 19, 2025
 *      Author: Konstantin
 */


#include <Other_func/other_func.h>
#include <stdlib.h>
#include "MPU6000/mpu6000.h"
#include "SBUS/SBUS.h"
uint8_t buffer[8];
/* ─────────────  неизменяемые константы  ───────────── */
#define MIN_PWM     500.0f
#define MAX_PWM    1000.0f
static const float32_t dt      = 0.001f;   /* 1-кГц loop-time */
static const float32_t I_MAX   =  150.0f;
static const float32_t PID_MAX = 200.0f;

/* ─────────────  PID-коэффициенты (настройка по UART)  ───────────── */
float32_t Kp = 0.0f, Ki = 0.0f, Kd = 0.0f;            /* Roll / Pitch */
float32_t Kp_yaw = 0.0f, Ki_yaw = 0.0f, Kd_yaw = 0.0f; /* Yaw */

/* ─────────────  внутреннее состояние PID  ───────────── */
static float32_t I_roll = 0.0f,  I_pitch = 0.0f,  I_yaw = 0.0f;
static float32_t D_roll_f = 0.0f, D_pitch_f = 0.0f, D_yaw_f = 0.0f;
static float32_t err_roll_prev  = 0.0f,
                 err_pitch_prev = 0.0f,
                 err_yaw_prev   = 0.0f;

/* ─────────────  уставки и выходы  ───────────── */
float32_t setpoint_roll  = 0.0f, setpoint_pitch = 0.0f, setpoint_yaw = 0.0f;
float32_t PID_rate_roll  = 0.0f, PID_rate_pitch = 0.0f, PID_rate_yaw = 0.0f;

/* ─────────────  PWM-выходы  ───────────── */
float32_t PWM1 = MIN_PWM, PWM2 = MIN_PWM, PWM3 = MIN_PWM, PWM4 = MIN_PWM;

static inline void PID_Update(float32_t Kp, float32_t Ki, float32_t Kd,
                              float32_t setpoint, float32_t gyro,
                              float32_t *err_prev,
                              float32_t *I_term,
                              float32_t *D_filt,
                              float32_t *PID_out)
{
    /* 1. Ошибка скорости (°/с) */
    float32_t err = setpoint - gyro;

    /* 2. P-канал */
    float32_t P = Kp * err;

    /* 3. I-канал + анти-wind-up */
    *I_term += Ki * err * dt;
    	if (*I_term >  I_MAX) *I_term =  I_MAX;
    	if (*I_term < -I_MAX) *I_term = -I_MAX;

    /* 4. D-канал + EMA-фильтр (α = 0,3) */
    float32_t D = Kd * (err - *err_prev) / dt;
    *D_filt += (D - *D_filt) * 0.3f;

    /* 5. Суммируем и ограничиваем */
    *PID_out = P + *I_term + *D_filt;
    	if (*PID_out >  PID_MAX) *PID_out =  PID_MAX;
    	if (*PID_out < -PID_MAX) *PID_out = -PID_MAX;

    /* 6. Запоминаем ошибку */
    *err_prev = err;
}

void PWM_INIT(TIM_HandleTypeDef *htim)
{
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(htim, TIM_CHANNEL_4);
}

void Parsing_uart(char buf[8])
{
	char local_buff[5] = {0};
	if (buf[0] == 'P' && buf[1] == '2') {
		local_buff[0] = buf[3];
		local_buff[1] = buf[4];
		local_buff[2] = buf[5];
		local_buff[3] = buf[6];
		Kp = atof(local_buff);
	}
	if (buf[0] == 'D' && buf[1] == '2') {
		local_buff[0] = buf[3];
		local_buff[1] = buf[4];
		local_buff[2] = buf[5];
		local_buff[3] = buf[6];
		Kd = atof(local_buff);
	}
	if (buf[0] == 'I' && buf[1] == '2') {
			local_buff[0] = buf[3];
			local_buff[1] = buf[4];
			local_buff[2] = buf[5];
			local_buff[3] = buf[6];
			Ki = atof(local_buff);
	}
	if (buf[0] == 'Y' && buf[1] == 'p') {
				local_buff[0] = buf[3];
				local_buff[1] = buf[4];
				local_buff[2] = buf[5];
				local_buff[3] = buf[6];
				Kp_yaw = atof(local_buff);
		}
	if (buf[0] == 'Y' && buf[1] == 'i') {
				local_buff[0] = buf[3];
				local_buff[1] = buf[4];
				local_buff[2] = buf[5];
				local_buff[3] = buf[6];
				Ki_yaw = atof(local_buff);
		}
	if (buf[0] == 'Y' && buf[1] == 'd') {
				local_buff[0] = buf[3];
				local_buff[1] = buf[4];
				local_buff[2] = buf[5];
				local_buff[3] = buf[6];
				Kd_yaw = atof(local_buff);
		}
}


void PID()
{
	if (arm_state == ARMED) {
		/* ---------- обновляем три оси ---------- */
		PID_Update(Kp, Ki, Kd, setpoint_roll, GyroFilter[0], &err_roll_prev,
				&I_roll, &D_roll_f, &PID_rate_roll);
		PID_Update(Kp, Ki, Kd, setpoint_pitch, GyroFilter[1], &err_pitch_prev,
				&I_pitch, &D_pitch_f, &PID_rate_pitch);
		PID_Update(Kp_yaw, Ki_yaw, Kd_yaw, setpoint_yaw, GyroFilter[2],
				&err_yaw_prev, &I_yaw, &D_yaw_f, &PID_rate_yaw);

		PWM1 = throttle + PID_rate_roll - PID_rate_pitch + PID_rate_yaw;
		PWM2 = throttle - PID_rate_roll - PID_rate_pitch - PID_rate_yaw;
		PWM3 = throttle - PID_rate_roll + PID_rate_pitch + PID_rate_yaw;
		PWM4 = throttle + PID_rate_roll + PID_rate_pitch - PID_rate_yaw;

		if (PWM1 < 500)
			PWM1 = 500;
		if (PWM2 < 500)
			PWM2 = 500;
		if (PWM3 < 500)
			PWM3 = 500;
		if (PWM4 < 500)
			PWM4 = 500;
		if (PWM1 > 1000)
			PWM1 = 1000;
		if (PWM2 > 1000)
			PWM2 = 1000;
		if (PWM3 > 1000)
			PWM3 = 1000;
		if (PWM4 > 1000)
			PWM4 = 1000;
	}
	else {
		PWM1 = PWM2 = PWM3 = PWM4 = MIN_PWM;
	}

	TIM1->CCR1 = (uint32_t) PWM1;
	TIM1->CCR2 = (uint32_t) PWM2;
	TIM1->CCR3 = (uint32_t) PWM3;
	TIM1->CCR4 = (uint32_t) PWM4;
}

void V3fTransform(Vector3f V, Matrix3f M, Vector3f Vres)
{

	Vres[0] = V[0]*M[0][0] + V[1]*M[1][0] + V[2]*M[2][0];
	Vres[1] = V[0]*M[0][1] + V[1]*M[1][1] + V[2]*M[2][1];
	Vres[2] = V[0]*M[0][2] + V[1]*M[1][2] + V[2]*M[2][2];
}
