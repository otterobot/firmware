#ifndef CONTROL_MAIN_H
#define CONTROL_MAIN_H
#include "main.h"
#define MOTOR_KP 0.0048482403f
#define MOTOR_KI 0.1448263238f
#define MOTOR_KAW 29.871936f
#define CONTROL_DT 0.005f
#define CONTROL_PERIOD_MS 5u
#define MOTOR_SUPPLY_VOLTAGE 6.0f
#define MOTOR_VOLTAGE_LIMIT 3.0f
#define MOTOR_GEAR_RATIO 20.0f
#define ENCODER_CPR 28u
#define ENCODER_WINDOW 4u
#define MOTOR_1_ENCODER_SIGN 1.0f
#define MOTOR_2_ENCODER_SIGN 1.0f
#define TWO_PI 6.283185307f
#define TEST_DURATION_MS 16000u
#define TELEMETRY_PERIOD_MS 20u
#define STALL_TIMEOUT_TICKS 100u
/* 1: motor 1 only; 2: motor 2 only; 3: both */
#define TEST_MODE 3u
void control_main(void);
#endif
