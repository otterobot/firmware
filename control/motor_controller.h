#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H
#include "main.h"
#include "pi_controller.h"
#include "speed_estimator.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    TIM_HandleTypeDef *encoder;
    TIM_HandleTypeDef *pwm;
    uint32_t pwm_channel;
    GPIO_TypeDef *ph_port;
    uint16_t ph_pin;
    GPIO_TypeDef *slp_port;
    uint16_t slp_pin;
    float encoder_sign;
} MotorConfig;

typedef struct {
    float reference, rpm, voltage, raw_voltage, integral;
    uint32_t count, ccr;
    uint8_t fault;
} MotorTelemetry;

typedef struct {
    MotorConfig hw;
    PI_Controller pi;
    SpeedEstimator speed;
    MotorTelemetry telemetry;
    uint32_t stall_ticks;
    bool driver_enabled;
} MotorController;

bool Motor_Init(MotorController *m, MotorConfig config);
void Motor_Update(MotorController *m, float reference);
void Motor_Stop(MotorController *m);
#endif
