#ifndef CONTROL_MAIN_H
#define CONTROL_MAIN_H

#include "main.h"

/* PI controller parameters */
#define MOTOR_KP              0.0048482403f
#define MOTOR_KI              0.1448263238f
#define MOTOR_KAW             29.871936f

/* Control loop */
#define CONTROL_DT            0.005f
#define CONTROL_PERIOD_MS     5u

/* Motor parameters */
#define MOTOR_SUPPLY_VOLTAGE  6.0f
#define MOTOR_VOLTAGE_LIMIT   3.0f
#define MOTOR_GEAR_RATIO      20.0f

/* Encoder parameters */
#define ENCODER_CPR           28u
#define ENCODER_WINDOW        4u
#define ENCODER_SIGN          1.0f

#define TWO_PI                6.283185307f

/* PWM channel */
#define MOTOR_PWM_CHANNEL     TIM_CHANNEL_3

/* Experiment parameters */
#define TEST_DURATION_TICKS   3200u
#define TELEMETRY_PERIOD_MS   20u

/* Protection parameters */
#define STALL_TIMEOUT_TICKS   100u

void control_main(void);

#endif