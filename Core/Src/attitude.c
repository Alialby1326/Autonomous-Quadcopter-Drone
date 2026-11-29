/*
 * attitude.c
 *
 *  See attitude.h. Mirrors rpi_scripts/droneviz/attitude.py function for
 *  function (accel_to_pitch_roll, mag_to_yaw, Smoothed, Complementary);
 *  change both together.
 */

#include "attitude.h"

#include <math.h>

#define RAD_TO_DEG   57.29577951f
#define DEG_TO_RAD   0.01745329252f
#define TILT_MAX_RAD 1.48352986f   /* 85 deg: keeps pitch away from the +-90 singularity */
#define MAG_MIN_UT   1.0f          /* below this there is no field data, not a small field */
#define G_MS2        9.80665f

static float clampf(float v, float lo, float hi)
{
	return (v < lo) ? lo : (v > hi) ? hi : v;
}

/* Wrap to (-pi, pi], so 179 deg and -179 deg are 2 deg apart, not 358. */
static float wrap_pi(float a)
{
	return atan2f(sinf(a), cosf(a));
}

/* Radians in, with yaw_valid deciding whether yaw is reported. */
static void to_degrees(float roll, float pitch, float yaw, uint8_t yaw_valid, Attitude *out)
{
	out->roll_deg = roll * RAD_TO_DEG;
	out->pitch_deg = pitch * RAD_TO_DEG;
	out->yaw_deg = yaw_valid ? yaw * RAD_TO_DEG : 0.0f;
	out->yaw_valid = yaw_valid;
}

/* -- math ---------------------------------------------------------------- */

/* At rest the accelerometer reads g * (-sin p, cos p sin r, cos p cos r):
 * ay/az gives roll exactly, and pitch comes from ax against the rest. */
static void accel_to_pitch_roll(const AttitudeSensors *s, float *pitch, float *roll)
{
	float p = atanf(-s->ax / (sqrtf(s->ay * s->ay + s->az * s->az) + 1e-9f));
	float r = atan2f(s->ay, s->az);
	*pitch = clampf(p, -TILT_MAX_RAD, TILT_MAX_RAD);
	*roll = clampf(r, -TILT_MAX_RAD, TILT_MAX_RAD);
}

/* Tilt-compensated compass. Undo roll then pitch (Ry(pitch) Rx(roll) m):
 * what's left differs from the world frame only by yaw, and its horizontal
 * part points north. Returns 0 when there is no field data. */
static uint8_t mag_to_yaw(const AttitudeSensors *s, float roll, float pitch, float *yaw)
{
	if (sqrtf(s->mx * s->mx + s->my * s->my + s->mz * s->mz) < MAG_MIN_UT) {
		return 0u;
	}
	float cr = cosf(roll), sr = sinf(roll);
	float cp = cosf(pitch), sp = sinf(pitch);
	float level_x = cp * s->mx + sp * (sr * s->my + cr * s->mz);
	float level_y = cr * s->my - sr * s->mz;
	*yaw = atan2f(-level_y, level_x);
	return 1u;
}

/* -- memoryless ---------------------------------------------------------- */

void Attitude_AccelTilt(const AttitudeSensors *s, Attitude *out)
{
	float pitch, roll;
	accel_to_pitch_roll(s, &pitch, &roll);
	to_degrees(roll, pitch, 0.0f, 0u, out);
}

void Attitude_AccelTiltMagYaw(const AttitudeSensors *s, Attitude *out)
{
	float pitch, roll, yaw = 0.0f;
	accel_to_pitch_roll(s, &pitch, &roll);
	uint8_t yaw_valid = mag_to_yaw(s, roll, pitch, &yaw);
	to_degrees(roll, pitch, yaw, yaw_valid, out);
}

/* -- low-pass ------------------------------------------------------------ */

void Attitude_LowPassReset(AttitudeLowPass *f)
{
	f->initialized = 0u;
}

void Attitude_LowPassUpdate(AttitudeLowPass *f, const Attitude *raw, float dt,
                            Attitude *out)
{
	if (!f->initialized || dt <= 0.0f) {
		f->state = *raw;
		f->initialized = 1u;
	} else {
		/* A time constant and the real dt, so it behaves the same at any
		 * loop rate. */
		float a = dt / (f->tau_s + dt);
		f->state.roll_deg += a * (raw->roll_deg - f->state.roll_deg);
		f->state.pitch_deg += a * (raw->pitch_deg - f->state.pitch_deg);
		f->state.yaw_deg = raw->yaw_deg;
		f->state.yaw_valid = raw->yaw_valid;
	}
	*out = f->state;
}

/* -- complementary ------------------------------------------------------- */

void Attitude_ComplementaryReset(AttitudeComplementary *f)
{
	f->initialized = 0u;
}

void Attitude_ComplementaryUpdate(AttitudeComplementary *f, const AttitudeSensors *s,
                                  float dt, Attitude *out)
{
	float ref_pitch, ref_roll, ref_yaw = 0.0f;
	accel_to_pitch_roll(s, &ref_pitch, &ref_roll);
	uint8_t ref_yaw_valid = mag_to_yaw(s, ref_roll, ref_pitch, &ref_yaw);

	if (!f->initialized || dt <= 0.0f) {
		f->roll = ref_roll;
		f->pitch = ref_pitch;
		f->yaw = ref_yaw;
		f->yaw_valid = ref_yaw_valid;
		f->initialized = 1u;
		to_degrees(f->roll, f->pitch, f->yaw, f->yaw_valid, out);
		return;
	}

	float roll = f->roll, pitch = f->pitch;
	float yaw = f->yaw_valid ? f->yaw : 0.0f;

	/* Body rates -> Z-Y-X Euler angle rates (rad/s). Singular at pitch
	 * +-90 deg, which the 85 deg clamp on the reference keeps us away from. */
	float p = s->gx * DEG_TO_RAD, q = s->gy * DEG_TO_RAD, r = s->gz * DEG_TO_RAD;
	float sr = sinf(roll), cr = cosf(roll);
	float cp = cosf(pitch), tp = tanf(pitch);
	roll += (p + sr * tp * q + cr * tp * r) * dt;
	pitch += (cr * q - sr * r) * dt;
	yaw += ((sr * q + cr * r) / cp) * dt;

	float a = dt / (f->tau_s + dt);  /* weight given to the reference this step */
	float a_norm = sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az) / G_MS2;
	if (fabsf(a_norm - 1.0f) <= ATTITUDE_ACCEL_TRUST_BAND) {
		roll += a * (ref_roll - roll);
		pitch += a * (ref_pitch - pitch);
		if (ref_yaw_valid) {
			yaw += a * wrap_pi(ref_yaw - yaw);
		}
	}

	f->roll = roll;
	f->pitch = pitch;
	f->yaw_valid = f->yaw_valid || ref_yaw_valid;
	f->yaw = f->yaw_valid ? wrap_pi(yaw) : 0.0f;
	to_degrees(f->roll, f->pitch, f->yaw, f->yaw_valid, out);
}
