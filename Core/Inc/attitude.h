/*
 * attitude.h
 *
 *  Attitude from a single accelerometer + magnetometer reading: the C port of
 *  AccelTilt_MagYaw in rpi_scripts/droneviz/attitude.py. Roll and pitch come
 *  from gravity, yaw from a tilt-compensated compass. No gyro and no memory,
 *  so it is only right while the board isn't accelerating, and it is as noisy
 *  as the sensors. The complementary filter prototyped on the host is the
 *  intended replacement.
 *
 *  Conventions (CLAUDE.md "Frames"), all in degrees:
 *      roll  > 0  right bank          pitch > 0  nose down
 *      yaw   > 0  nose left of magnetic north (counter-clockwise from above)
 *
 *  Pure math, no HAL: rpi_scripts/tests/test_firmware_math.py compiles this
 *  file on the host and checks it against the Python version.
 */

#ifndef INC_ATTITUDE_H_
#define INC_ATTITUDE_H_

#include <stdint.h>

typedef struct {
	float roll_deg;
	float pitch_deg;
	float yaw_deg;      /* meaningful only when yaw_valid */
	uint8_t yaw_valid;  /* 0 when there is no magnetometer data */
} Attitude;

/* Accel in any consistent unit (m/s^2 here), mag in uT. */
void Attitude_AccelTiltMagYaw(float ax, float ay, float az,
                              float mx, float my, float mz, Attitude *out);

#endif /* INC_ATTITUDE_H_ */
