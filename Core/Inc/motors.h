/*
 *  motors.h
 *
 *  Four synchronized motor outputs on TIM3, in standard ESC PWM: a 1000-2000 us
 *  high pulse repeated at 400 Hz. 1000 us is zero throttle, 2000 us is full.
 *  All four channels share one counter, so their pulses start on the same tick.
 *
 *      MOTOR_1  TIM3_CH1  PA6
 *      MOTOR_2  TIM3_CH2  PA7
 *      MOTOR_3  TIM3_CH3  PB0
 *      MOTOR_4  TIM3_CH4  PB1
 *
 *  Which physical arm each one drives is set by the mixer (mixer.h).
 *
 *  Two signal scalings, chosen at init:
 *
 *      MOTOR_SIGNAL_ESC  throttle 0..1 -> 1000..2000 us pulse. On an LED that
 *                        is 40%..80% duty: never dark, because an ESC needs
 *                        the 1000 us pulse to arm and to stay stopped.
 *      MOTOR_SIGNAL_LED  throttle 0..1 -> 0..100% duty through a 2.2 gamma
 *                        curve, for LEDs standing in for the motors: zero
 *                        throttle is fully dark, and equal throttle steps
 *                        look like equal brightness steps (0.5 is 22% duty
 *                        but looks half-bright). Not a
 *                        valid ESC signal -- an ESC sees no pulse at zero and
 *                        will not arm.
 *
 *  This module configures TIM3, its pins and its clock itself.
 */

#ifndef INC_MOTORS_H_
#define INC_MOTORS_H_

#include "stm32f4xx_hal.h"

typedef enum {
	MOTOR_SIGNAL_ESC = 0,
	MOTOR_SIGNAL_LED
} MotorSignal;

typedef enum {
	MOTOR_1 = 0,
	MOTOR_2,
	MOTOR_3,
	MOTOR_4,
	MOTOR_COUNT
} Motor;

#define MOTOR_PULSE_MIN_US  1000u
#define MOTOR_PULSE_MAX_US  2000u

/* Configure TIM3 and start all four outputs at zero throttle in the given
 * signal scaling. Call once, after SystemClock_Config. Fails, leaving the pins
 * silent, if the timer clock cannot be divided down to exactly 1 MHz -- wrong
 * pulse widths are worse than none. */
HAL_StatusTypeDef Motors_Init(MotorSignal signal);

/* Throttle 0.0-1.0, clamped. Takes effect at the start of the next period,
 * never mid-pulse. */
void Motors_SetThrottle(Motor motor, float throttle);

/* All four to zero throttle. */
void Motors_StopAll(void);

#endif /* INC_MOTORS_H_ */
