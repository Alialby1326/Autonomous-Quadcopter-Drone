/*
 * attitude.c
 *
 *  See attitude.h. Mirrors accel_to_pitch_roll and mag_to_yaw in
 *  rpi_scripts/droneviz/attitude.py line for line; change both together.
 */

#include "attitude.h"

#include <math.h>

#define RAD_TO_DEG   57.29577951f
#define TILT_MAX_RAD 1.48352986f   /* 85 deg: keeps pitch away from the +-90 singularity */
#define MAG_MIN_UT   1.0f          /* below this there is no field data, not a small field */

static float clampf(float v, float lo, float hi)
{
	return (v < lo) ? lo : (v > hi) ? hi : v;
}

void Attitude_AccelTiltMagYaw(float ax, float ay, float az,
                              float mx, float my, float mz, Attitude *out)
{
	/* At rest the accelerometer reads g * (-sin p, cos p sin r, cos p cos r):
	 * ay/az gives roll exactly, and pitch comes from ax against the rest. */
	float pitch = atanf(-ax / (sqrtf(ay * ay + az * az) + 1e-9f));
	float roll = atan2f(ay, az);
	pitch = clampf(pitch, -TILT_MAX_RAD, TILT_MAX_RAD);
	roll = clampf(roll, -TILT_MAX_RAD, TILT_MAX_RAD);

	out->roll_deg = roll * RAD_TO_DEG;
	out->pitch_deg = pitch * RAD_TO_DEG;

	if (sqrtf(mx * mx + my * my + mz * mz) < MAG_MIN_UT) {
		out->yaw_deg = 0.0f;
		out->yaw_valid = 0u;
		return;
	}

	/* Undo roll then pitch (Ry(pitch) Rx(roll) m): what's left differs from
	 * the world frame only by yaw, and its horizontal part points north. */
	{
		float cr = cosf(roll), sr = sinf(roll);
		float cp = cosf(pitch), sp = sinf(pitch);
		float level_x = cp * mx + sp * (sr * my + cr * mz);
		float level_y = cr * my - sr * mz;
		out->yaw_deg = atan2f(-level_y, level_x) * RAD_TO_DEG;
		out->yaw_valid = 1u;
	}
}
