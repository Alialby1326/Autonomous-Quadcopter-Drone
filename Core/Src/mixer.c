/*
 * mixer.c
 *
 *  See mixer.h for the motor layout and where each sign comes from.
 */

#include "mixer.h"

/* Rows are MOTOR_1..4; columns are the roll, pitch and yaw contributions. */
static const float MIX[MIXER_MOTORS][3] = {
	/*  roll   pitch   yaw */
	{ +1.0f, -1.0f, +1.0f },  /* MOTOR_1 front-left,  CW  */
	{ -1.0f, -1.0f, -1.0f },  /* MOTOR_2 front-right, CCW */
	{ -1.0f, +1.0f, +1.0f },  /* MOTOR_3 rear-right,  CW  */
	{ +1.0f, +1.0f, -1.0f },  /* MOTOR_4 rear-left,   CCW */
};

void Mixer_QuadX(float throttle, float roll, float pitch, float yaw,
                 float out[MIXER_MOTORS])
{
	for (int i = 0; i < MIXER_MOTORS; i++) {
		float v = throttle + MIX[i][0] * roll + MIX[i][1] * pitch + MIX[i][2] * yaw;
		out[i] = (v < 0.0f) ? 0.0f : (v > 1.0f) ? 1.0f : v;
	}
}
