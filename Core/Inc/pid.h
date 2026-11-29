/*
 * pid.h
 *
 *  A basic PID controller with the three protections every flight PID needs:
 *
 *  - Derivative on measurement. The D term uses the measured rate (the gyro)
 *    rather than differentiating the error, so a setpoint step doesn't kick
 *    the output, and accelerometer noise isn't amplified by differentiation.
 *  - Integral clamp. The I term can't grow past i_limit, so holding the
 *    aircraft down (or a saturated motor) doesn't wind it up into a lurch.
 *  - Output clamp, to out_limit.
 *
 *  Pure math, no HAL: rpi_scripts/tests/test_firmware_math.py compiles this
 *  file on the host and tests it.
 */

#ifndef INC_PID_H_
#define INC_PID_H_

typedef struct {
	float kp, ki, kd;
	float i_limit;    /* |integral contribution| never exceeds this */
	float out_limit;  /* |output| never exceeds this */
	float integral;   /* state: the accumulated I contribution */
} Pid;

/* Clear the integral, e.g. while disarmed or after a sensor fault. */
void Pid_Reset(Pid *pid);

/*
 * One step. `measurement_rate` is d(measurement)/dt from a sensor that
 * measures it directly -- the gyro, for an angle loop -- or 0 to disable
 * the D term. dt in seconds; a non-positive dt skips the I term.
 */
float Pid_Update(Pid *pid, float setpoint, float measurement,
                 float measurement_rate, float dt);

#endif /* INC_PID_H_ */
