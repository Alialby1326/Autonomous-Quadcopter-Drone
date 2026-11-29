/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
#include "attitude.h"
#include "imu.h"
#include "mixer.h"
#include "motors.h"
#include "pid.h"
#include "telemetry.h"
#include "timebase.h"

/* Private typedef -----------------------------------------------------------*/

/* Private define ------------------------------------------------------------*/

/* Control loop rate. The MPU9250 is configured for a 1 kHz internal sample
 * rate, so this can be raised well beyond 100 Hz once there is a PID loop
 * worth running faster -- check Telemetry_Dropped() afterwards to confirm the
 * link is still keeping up. */
#define LOOP_RATE_HZ    100u
#define LOOP_PERIOD_US  (1000000u / LOOP_RATE_HZ)

/*
 * BENCH TEST ONLY. When 1, the mixer output drives the motor pins at a fixed
 * BENCH_THROTTLE from boot, so the LEDs standing in for the motors show the
 * controller's corrections as brightness: tilt the board and the low side
 * brightens. The pins use MOTOR_SIGNAL_LED, so zero throttle is dark (an idled
 * controller turns the LEDs off) and brightness is gamma-corrected. It also
 * switches the gains to bench gains, below. There is no arming and no
 * failsafe. With ESCs and propellers attached this spins the motors up as
 * soon as the board boots, so set it to 0 before wiring ESCs; arming has to
 * replace it.
 */
#define BENCH_LED_OUTPUT  1
#define BENCH_THROTTLE    0.5f

#if BENCH_LED_OUTPUT
#warning "BENCH_LED_OUTPUT: motor pins driven at bench throttle with no arming -- LEDs only, never ESCs"
#endif

/*
 * Starting gains, not tuned: they need a real frame to tune against. Roll and
 * pitch hold level (degrees in, torque command out: 0.01 = 10 deg of error
 * gives 0.1); the D term damps with the gyro rate. Yaw holds zero turn rate
 * (deg/s in) rather than a heading, because the magnetometer isn't calibrated
 * yet and a heading hold would chase its errors.
 */
#if BENCH_LED_OUTPUT
/*
 * Bench gains: no integral and no yaw. On a desk nothing responds to a
 * correction, so an integral just winds up on the sensor offsets until it
 * hits its limit and stays there (a 4 deg lean pinned roll's), and the
 * yaw-rate loop lights a diagonal pair whenever the board is twisted by hand.
 * With P + D alone the LEDs show the current tilt and nothing else: all four
 * equal when level, front/rear or left/right split when tilted.
 */
#define RP_KI   0.0f
#define YAW_KP  0.0f
#define YAW_KI  0.0f
#else
#define RP_KI   0.005f
#define YAW_KP  0.003f
#define YAW_KI  0.001f
#endif

static Pid pid_roll  = { .kp = 0.01f,  .ki = RP_KI,  .kd = 0.0015f, .i_limit = 0.10f, .out_limit = 0.30f };
static Pid pid_pitch = { .kp = 0.01f,  .ki = RP_KI,  .kd = 0.0015f, .i_limit = 0.10f, .out_limit = 0.30f };
static Pid pid_yaw   = { .kp = YAW_KP, .ki = YAW_KI, .kd = 0.0f,    .i_limit = 0.05f, .out_limit = 0.15f };

/*
 * The flying estimator. tau_s is the gyro/accelerometer crossover: shorter
 * trusts the accelerometer sooner (noisier, fooled by vibration), longer
 * leans on the gyro (smoother, drifts further before being corrected). 0.5 s
 * matches the host's "complementary 0.5s", so a log can be checked against it.
 */
static AttitudeComplementary estimator = { .tau_s = 0.5f };

/* Private macro -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

MPU9250_Data imu;
Attitude attitude;              /* last estimate; held through an IMU error */
float motor_out[MIXER_MOTORS];  /* last mixer output, for the debugger */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* Private user code ---------------------------------------------------------*/

static void report_imu_status(IMU_Status status)
{
	switch (status) {
	case IMU_OK:
		Telemetry_Print("# imu ok\n");
		break;
	case IMU_ERR_WHOAMI:
		Telemetry_Print("# imu error: WHO_AM_I mismatch; not an MPU9250, or check SPI wiring\n");
		break;
	case IMU_ERR_MAG_WHOAMI:
		Telemetry_Print("# imu error: AK8963 not answering the MPU9250's I2C master; mag disabled\n");
		break;
	case IMU_ERR_BUS:
	default:
		Telemetry_Print("# imu error: SPI transfer failed\n");
		break;
	}
}

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */

  if (Timebase_Init() != HAL_OK)
  {
    Error_Handler();
  }
  if (Telemetry_Init() != HAL_OK)
  {
    Error_Handler();
  }

  Telemetry_Print("# drone_code boot\n");
#if BENCH_LED_OUTPUT
  Telemetry_Print("# BENCH_LED_OUTPUT: LED signal, no integral, no yaw -- never connect ESCs\n");
#endif
  Telemetry_Print("# I,t_us,roll,pitch,yaw,u_roll,u_pitch,u_yaw,ax,ay,az,gx,gy,gz,mx,my,mz,flags,exec_us"
                  "  (deg, torque cmd, m/s^2, deg/s, uT, us)\n");

  /* LEDs stand in for the ESCs on these pins until the motors are wired.
   * A failure leaves the outputs silent rather than halting, so the IMU
   * stream still runs and says why. */
  if (Motors_Init(BENCH_LED_OUTPUT ? MOTOR_SIGNAL_LED : MOTOR_SIGNAL_ESC) != HAL_OK)
  {
    Telemetry_Print("# motors error: TIM3 init failed; outputs off\n");
  }

  IMU_Status imu_status = IMU_Init(&imu);
  report_imu_status(imu_status);

  /* A missing magnetometer leaves accel and gyro working, so still calibrate
   * -- and still control, since roll, pitch and yaw rate don't need it. */
  uint8_t control_ok = (imu_status == IMU_OK || imu_status == IMU_ERR_MAG_WHOAMI);
  if (control_ok)
  {
    Telemetry_Print("# calibrating gyro, hold still\n");
    Telemetry_Service();
    if (IMU_CalibrateGyro(&imu) == IMU_OK)
    {
      Telemetry_Print("# gyro calibrated\n");
    }
    else
    {
      Telemetry_Print("# gyro calibration failed; bias left at zero\n");
    }
  }

  /* Infinite loop */

  /* Scheduling runs off the 1 MHz TIM5 counter rather than HAL_GetTick(),
   * whose 1 ms resolution is the same order as the loop period itself.
   * Timestamps are taken from the same counter and shipped with each sample,
   * so the host can see the real interval instead of assuming a nominal one.
   *
   * All the comparisons below are signed differences, which stay correct
   * across the counter's 32-bit wrap (about every 71 minutes). */
  uint32_t next_us = Timebase_Micros() + LOOP_PERIOD_US;

  /* How long the previous iteration was busy, from waking up to its last
   * telemetry call. Sent one line late because a line can't contain the
   * time it takes to format and queue itself. Compare it with
   * LOOP_PERIOD_US to see how much headroom the loop has. */
  uint32_t exec_us = 0u;
  uint32_t last_us = Timebase_Micros();

  while (1)
  {
      uint32_t now_us = Timebase_Micros();

      if ((int32_t)(now_us - next_us) < 0)
      {
          /* Time left over: keep the telemetry link fed and wait. */
          Telemetry_Service();
          continue;
      }

      uint8_t loop_flags = 0u;

      /* More than a full period late means the previous iteration overran.
       * Report it and resynchronize rather than trying to catch up, which
       * would run several iterations back to back with a meaningless dt. */
      if ((int32_t)(now_us - next_us) > (int32_t)LOOP_PERIOD_US)
      {
          loop_flags |= TLM_FLAG_LOOP_OVERRUN;
          next_us = now_us + LOOP_PERIOD_US;
      }
      else
      {
          next_us += LOOP_PERIOD_US;
      }

      IMU_ReadAll(&imu);

      /* dt from the real timestamps, not the nominal period: it is what the
       * PID's integral needs, and it stays right after an overrun. */
      float dt = (float)(now_us - last_us) * 1e-6f;
      last_us = now_us;

      TelemetryControl ctl = {0};

      if (!control_ok || (imu.flags & TLM_FLAG_IMU_ERROR))
      {
          /* No trustworthy sensor data: idle the outputs and let the
           * integrals start from zero once it comes back. The estimator
           * restarts too, from the accelerometer, rather than integrating
           * stale gyro readings across the gap. */
          Attitude_ComplementaryReset(&estimator);
          Pid_Reset(&pid_roll);
          Pid_Reset(&pid_pitch);
          Pid_Reset(&pid_yaw);
          Motors_StopAll();
      }
      else
      {
          const AttitudeSensors sensors = {
              .ax = imu.ax, .ay = imu.ay, .az = imu.az,
              .gx = imu.gx, .gy = imu.gy, .gz = imu.gz,
              .mx = imu.mx, .my = imu.my, .mz = imu.mz,
          };
          Attitude_ComplementaryUpdate(&estimator, &sensors, dt, &attitude);

          /* Setpoints are level and no rotation until there is an uplink.
           * The gyro feeds the D term directly: gx is the roll rate and gy
           * the pitch rate (exactly so near level). */
          ctl.u_roll  = Pid_Update(&pid_roll,  0.0f, attitude.roll_deg,  imu.gx, dt);
          ctl.u_pitch = Pid_Update(&pid_pitch, 0.0f, attitude.pitch_deg, imu.gy, dt);
          ctl.u_yaw   = Pid_Update(&pid_yaw,   0.0f, imu.gz, 0.0f, dt);

          Mixer_QuadX(BENCH_THROTTLE, ctl.u_roll, ctl.u_pitch, ctl.u_yaw, motor_out);
#if BENCH_LED_OUTPUT
          for (int i = 0; i < MIXER_MOTORS; i++)
          {
              Motors_SetThrottle((Motor)i, motor_out[i]);
          }
#endif
      }

      ctl.roll_deg = attitude.roll_deg;
      ctl.pitch_deg = attitude.pitch_deg;
      ctl.yaw_deg = attitude.yaw_deg;  /* 0 until the mag has given a reading */

      /* The write is a memcpy into a ring buffer drained by DMA; the float
       * formatting before it is the part exec_us is there to measure. */
      Telemetry_SendImu(now_us, &ctl, &imu, loop_flags, exec_us);
      Telemetry_Service();

      exec_us = Timebase_Micros() - now_us;
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
}
#endif /* USE_FULL_ASSERT */
