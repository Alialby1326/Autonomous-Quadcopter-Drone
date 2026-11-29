/*
 * mixer.h
 *
 *  Quad-X mixer: collective throttle plus roll, pitch and yaw commands in,
 *  four motor throttles out. Seen from above, nose up the page:
 *
 *        MOTOR_1 (CW)    MOTOR_2 (CCW)           front
 *                  \      /
 *                    [  ]
 *                  /      \
 *        MOTOR_4 (CCW)   MOTOR_3 (CW)            rear
 *
 *  Spin directions are part of the contract: props must be fitted to match,
 *  or yaw control is reversed. The signs follow CLAUDE.md "Frames":
 *
 *      +roll  (right bank)  needs the LEFT motors (1, 4) up, right down
 *      +pitch (nose down)   needs the REAR motors (3, 4) up, front down
 *      +yaw   (nose left)   needs the CW motors (1, 3) up: a CW prop pushes the
 *                           frame CCW, and CCW seen from above is +yaw
 *
 *  Each output is clamped to 0..1. When a correction would push a motor past
 *  either end, the clamp silently loses part of it; handling that properly
 *  ("airmode") is a later refinement.
 *
 *  Pure math, no HAL: rpi_scripts/tests/test_firmware_math.py compiles this
 *  file on the host and tests the signs.
 */

#ifndef INC_MIXER_H_
#define INC_MIXER_H_

#define MIXER_MOTORS 4

/* throttle 0..1; roll/pitch/yaw are torque commands, roughly -1..1. out[i] is
 * MOTOR_1 + i. */
void Mixer_QuadX(float throttle, float roll, float pitch, float yaw,
                 float out[MIXER_MOTORS]);

#endif /* INC_MIXER_H_ */
