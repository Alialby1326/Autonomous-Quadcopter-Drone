/*
 * attitude.h
 *
 *  Attitude estimators: the C ports of every estimator in
 *  rpi_scripts/droneviz/attitude.py, so the one flying can be swapped for any
 *  other the host has compared it against.
 *
 *      Attitude_AccelTilt          roll and pitch from gravity       AccelTilt
 *      Attitude_AccelTiltMagYaw    + tilt-compensated compass yaw    AccelTilt_MagYaw
 *      AttitudeLowPass             first-order low-pass on another
 *                                  estimator's roll and pitch        Smoothed
 *      AttitudeComplementary       gyro integration pulled toward
 *                                  AccelTiltMagYaw                   Complementary
 *
 *  The first two are memoryless: right only while the board isn't
 *  accelerating, and as noisy as the sensors. The last two keep state, so
 *  each instance belongs to one stream of samples; zero it or call its Reset
 *  before first use.
 *
 *  Conventions (CLAUDE.md "Frames"), all in degrees:
 *      roll  > 0  right bank          pitch > 0  nose down
 *      yaw   > 0  nose left of magnetic north (counter-clockwise from above)
 *
 *  Pure math, no HAL: rpi_scripts/tests/test_firmware_math.py compiles this
 *  file on the host and checks every estimator against its Python twin.
 */

#ifndef INC_ATTITUDE_H_
#define INC_ATTITUDE_H_

#include <stdint.h>

/* One IMU reading, in the units the telemetry carries. Its own type rather
 * than MPU9250_Data, which would drag the HAL in. */
typedef struct {
	float ax, ay, az;  /* m/s^2 */
	float gx, gy, gz;  /* deg/s */
	float mx, my, mz;  /* uT; all zero when there is no magnetometer data */
} AttitudeSensors;

typedef struct {
	float roll_deg;
	float pitch_deg;
	float yaw_deg;      /* meaningful only when yaw_valid; 0 otherwise */
	uint8_t yaw_valid;  /* 0 when the estimator cannot observe yaw */
} Attitude;

/* Memoryless ------------------------------------------------------------- */

void Attitude_AccelTilt(const AttitudeSensors *s, Attitude *out);
void Attitude_AccelTiltMagYaw(const AttitudeSensors *s, Attitude *out);

/* Low-pass (Smoothed) ---------------------------------------------------- */

/* Filters roll and pitch with time constant tau_s; yaw passes straight
 * through. Feed it any estimator's output. */
typedef struct {
	float tau_s;
	uint8_t initialized;
	Attitude state;
} AttitudeLowPass;

void Attitude_LowPassReset(AttitudeLowPass *f);
void Attitude_LowPassUpdate(AttitudeLowPass *f, const Attitude *raw, float dt,
                            Attitude *out);

/* Complementary ---------------------------------------------------------- */

/* Integrates the gyro, then pulls the result toward Attitude_AccelTiltMagYaw
 * with time constant tau_s: the gyro wins over spans shorter than tau_s, the
 * references over longer ones. While |a| is more than ATTITUDE_ACCEL_TRUST_BAND
 * away from 1 g the board is accelerating, and it coasts on the gyro alone.
 * Yaw blends the short way round across +-180 deg. */
#define ATTITUDE_ACCEL_TRUST_BAND 0.15f

typedef struct {
	float tau_s;
	uint8_t initialized;
	uint8_t yaw_valid;
	float roll, pitch, yaw;  /* radians, so the integration never converts */
} AttitudeComplementary;

void Attitude_ComplementaryReset(AttitudeComplementary *f);
void Attitude_ComplementaryUpdate(AttitudeComplementary *f, const AttitudeSensors *s,
                                  float dt, Attitude *out);

#endif /* INC_ATTITUDE_H_ */
