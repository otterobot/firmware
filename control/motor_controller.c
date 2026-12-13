#include "motor_controller.h"
#include "control_main.h"
#include <math.h>

static void Motor_SetVoltage(MotorController *m, float voltage)
{
    voltage = fminf(MOTOR_VOLTAGE_LIMIT, fmaxf(0.0f, voltage));
    float duty = voltage / MOTOR_SUPPLY_VOLTAGE;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(m->hw.pwm);
    uint32_t ccr = (uint32_t)(duty * (float)(arr + 1u));
    __HAL_TIM_SET_COMPARE(m->hw.pwm, m->hw.pwm_channel, ccr);
    m->telemetry.voltage = voltage;
    m->telemetry.ccr = ccr;
}

void Motor_Stop(MotorController *m)
{
    HAL_GPIO_WritePin(m->hw.slp_port, m->hw.slp_pin, GPIO_PIN_RESET);
    Motor_SetVoltage(m, 0.0f);
    m->driver_enabled = false;
    m->stall_ticks = 0;
    PI_Reset(&m->pi);
    m->telemetry.reference = 0.0f;
    m->telemetry.integral = 0.0f;
    m->telemetry.raw_voltage = 0.0f;
    /* Preserve fault and measured speed. */
}

bool Motor_Init(MotorController *m, MotorConfig config)
{
    *m = (MotorController){0};
    m->hw = config;
    Motor_Stop(m);
    HAL_GPIO_WritePin(config.ph_port, config.ph_pin, GPIO_PIN_SET);
    if (__HAL_TIM_GET_AUTORELOAD(config.encoder) != UINT32_MAX)
        return false;
    if (HAL_TIM_Encoder_Start(config.encoder, TIM_CHANNEL_ALL) != HAL_OK)
        return false;
    __HAL_TIM_SET_COUNTER(config.encoder, 0u);
    if (HAL_TIM_PWM_Start(config.pwm, config.pwm_channel) != HAL_OK)
        return false;
    if (!PI_Init(&m->pi, MOTOR_KP, MOTOR_KI, MOTOR_KAW,
                 CONTROL_DT, 0.0f, MOTOR_VOLTAGE_LIMIT))
        return false;
    return SpeedEstimator_Init(&m->speed, ENCODER_CPR, CONTROL_DT,
                               ENCODER_WINDOW,
                               __HAL_TIM_GET_COUNTER(config.encoder));
}

void Motor_Update(MotorController *m, float reference)
{
    uint32_t count = __HAL_TIM_GET_COUNTER(m->hw.encoder);
    float omega = m->hw.encoder_sign * SpeedEstimator_Update(&m->speed, count);
    float rpm = omega * 60.0f / (TWO_PI * MOTOR_GEAR_RATIO);
    m->telemetry.count = count;
    m->telemetry.rpm = rpm;

    if (m->telemetry.fault || reference <= 0.0f) {
        Motor_Stop(m);
        return;
    }
    m->telemetry.reference = reference;
    if (rpm < -10.0f) {
        m->telemetry.fault = 1u;
        Motor_Stop(m);
        return;
    }
    if (!m->driver_enabled) {
        Motor_SetVoltage(m, 0.0f);
        HAL_GPIO_WritePin(m->hw.slp_port, m->hw.slp_pin, GPIO_PIN_SET);
        m->driver_enabled = true;
        return; /* Wait one 5 ms period for driver wake-up. */
    }
    float omega_ref = reference * TWO_PI * MOTOR_GEAR_RATIO / 60.0f;
    float voltage = PI_Update(&m->pi, omega_ref, omega);
    if (fabsf(rpm) < 5.0f && voltage > 1.0f) {
        if (++m->stall_ticks >= STALL_TIMEOUT_TICKS) {
            m->telemetry.fault = 2u;
            Motor_Stop(m);
            return;
        }
    } else {
        m->stall_ticks = 0;
    }
    Motor_SetVoltage(m, voltage);
    m->telemetry.integral = m->pi.integral;
    m->telemetry.raw_voltage = m->pi.raw_voltage;
}
