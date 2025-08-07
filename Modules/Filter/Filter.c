/*
 * Filter.c
 *
 *  Created on: Jun 19, 2025
 *      Author: Konstantin
 */

#include "Filter/Filter.h"


float32_t irrStateF32_Ax[8];
float32_t irrStateF32_Ay[8];
float32_t irrStateF32_Az[8];
float32_t irrStateF32_Gx[4];
float32_t irrStateF32_Gy[4];
float32_t irrStateF32_Gz[4];

arm_biquad_casd_df1_inst_f32 armIIRInstanceF32_Ax;
arm_biquad_casd_df1_inst_f32 armIIRInstanceF32_Ay;
arm_biquad_casd_df1_inst_f32 armIIRInstanceF32_Az;
arm_biquad_casd_df1_inst_f32 armIIRInstanceF32_Gx;
arm_biquad_casd_df1_inst_f32 armIIRInstanceF32_Gy;
arm_biquad_casd_df1_inst_f32 armIIRInstanceF32_Gz;


static float32_t iirCoeffF32_Accel[10] = {1,  2,  1,  1.893415601022500283079352811910212039948,  -0.908464412949295252452941440424183383584,
								 1,  2,  1,  1.778313488139435349921768647618591785431,  -0.792447471832947059056095895357429981232};
static float32_t iirCoeffF32_Gyro[5] = {1,  2,  1,  1.734725768809275203707898072025272995234,  -0.766006600943263893377377371507463976741};

static float32_t Gain_Accel = 0.003762202981698729766651956296641401423 * 0.003533495923377968916945235378079814836;
static float32_t Gain_Gyro = 0.007820208033497191499328060615425783908;



void Filter_Init()
{
	arm_biquad_cascade_df1_init_f32(&armIIRInstanceF32_Ax, 2, iirCoeffF32_Accel, irrStateF32_Ax);
	arm_biquad_cascade_df1_init_f32(&armIIRInstanceF32_Ay, 2, iirCoeffF32_Accel, irrStateF32_Ay);
	arm_biquad_cascade_df1_init_f32(&armIIRInstanceF32_Az, 2, iirCoeffF32_Accel, irrStateF32_Az);
	arm_biquad_cascade_df1_init_f32(&armIIRInstanceF32_Gx, 1, iirCoeffF32_Gyro, irrStateF32_Gx);
	arm_biquad_cascade_df1_init_f32(&armIIRInstanceF32_Gy, 1, iirCoeffF32_Gyro, irrStateF32_Gy);
	arm_biquad_cascade_df1_init_f32(&armIIRInstanceF32_Gz, 1, iirCoeffF32_Gyro, irrStateF32_Gz);
}
void Filter(float32_t *in_accel, float32_t *out_accel, float32_t *in_gyro, float32_t *out_gyro)
{
	arm_biquad_cascade_df1_f32(&armIIRInstanceF32_Ax, &in_accel[0], &out_accel[0], 1);
	arm_biquad_cascade_df1_f32(&armIIRInstanceF32_Ay, &in_accel[1], &out_accel[1], 1);
	arm_biquad_cascade_df1_f32(&armIIRInstanceF32_Az, &in_accel[2], &out_accel[2], 1);
	arm_biquad_cascade_df1_f32(&armIIRInstanceF32_Gx, &in_gyro[0], &out_gyro[0], 1);
	arm_biquad_cascade_df1_f32(&armIIRInstanceF32_Gy, &in_gyro[1], &out_gyro[1], 1);
	arm_biquad_cascade_df1_f32(&armIIRInstanceF32_Gz, &in_gyro[2], &out_gyro[2], 1);

	out_accel[0] *= Gain_Accel;
	out_accel[1] *= Gain_Accel;
	out_accel[2] *= Gain_Accel;
	out_gyro[0] *= Gain_Gyro;
	out_gyro[1] *= Gain_Gyro;
	out_gyro[2] *= Gain_Gyro;
}

void EMA_Filter(float32_t *in, float32_t *out, uint8_t len, float32_t alpha)
{
	if(alpha <= 0.0f|| alpha > 1.0f) return;

	for(int i = 0; i < len; i++)
	{
		out[i] += (in[i] - out[i]) * alpha;
	}
}

