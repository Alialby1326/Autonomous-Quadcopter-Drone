/*
 * pid.c
 *
 *  See pid.h.
 */

#include "pid.h"

static float clampf(float v, float limit)
{
	return (v < -limit) ? -limit : (v > limit) ? limit : v;
}

void Pid_Reset(Pid *pid)
{
	pid->integral = 0.0f;
}

float Pid_Update(Pid *pid, float setpoint, float measurement,
                 float measurement_rate, float dt)
{
	float error = setpoint - measurement;

	if (dt > 0.0f) {
		pid->integral = clampf(pid->integral + pid->ki * error * dt, pid->i_limit);
	}

	/* The error's rate of change is -measurement_rate while the setpoint
	 * holds still; using the measured rate directly is the "derivative on
	 * measurement" form. */
	return clampf(pid->kp * error + pid->integral - pid->kd * measurement_rate,
	              pid->out_limit);
}
