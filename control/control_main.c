#include "control_main.h"
#include "tim.h"
#include "pi_controller.h"
#include "speed_estimator.h"
#include "usart.h"

#include <stdio.h>
#include <math.h>

static PI_Controller motor_pi;
static SpeedEstimator motor_speed;

static float rpm_reference = 0.0f;

static volatile uint32_t telemetry_time_ms = 0;
static volatile float telemetry_rpm = 0.0f;
static volatile float telemetry_reference = 0.0f;
static volatile float telemetry_error = 0.0f;
static volatile float telemetry_voltage = 0.0f;
static volatile float telemetry_raw_voltage = 0.0f;
static volatile float telemetry_integral = 0.0f;
static volatile uint32_t telemetry_count = 0;
static volatile uint32_t telemetry_ccr = 0;

static volatile uint8_t motor_enabled = 0;
static volatile uint8_t motor_fault = 0;
static volatile uint8_t test_finished = 0;

static uint32_t control_ticks = 0;
static uint32_t stall_ticks = 0;
static uint8_t driver_enabled = 0;

static void Motor_SetVoltage(float voltage);
static void Motor_ControlUpdate(void);
static void Motor_Stop(void);


/**
 * @brief Automatic speed reference profile
 */
static float Motor_GetReference(uint32_t time_ms)
{
    if (time_ms < 1000u)
        return 0.0f;

    if (time_ms < 3000u)
        return 20.0f;

    if (time_ms < 5000u)
        return 50.0f;

    if (time_ms < 8000u)
        return 100.0f;

    if (time_ms < 11000u)
        return 150.0f;

    if (time_ms < 14000u)
        return 50.0f;

    return 0.0f;
}


/**
 * @brief Convert voltage command to PWM
 */
static void Motor_SetVoltage(float voltage)
{
    voltage = fmaxf(0.0f, voltage);
    voltage = fminf(MOTOR_VOLTAGE_LIMIT, voltage);

    float duty = voltage / MOTOR_SUPPLY_VOLTAGE;

    uint32_t arr =
        __HAL_TIM_GET_AUTORELOAD(&htim3);

    uint32_t compare =
        (uint32_t)(duty * (float)(arr + 1u));

    __HAL_TIM_SET_COMPARE(
        &htim3,
        MOTOR_PWM_CHANNEL,
        compare);
}


/**
 * @brief Disable motor driver
 */
static void Motor_DisableDriver(void)
{
    HAL_GPIO_WritePin(
        MOTOR_1_SLP_GPIO_Port,
        MOTOR_1_SLP_Pin,
        GPIO_PIN_RESET);

    Motor_SetVoltage(0.0f);

    driver_enabled = 0;
}


/**
 * @brief Stop motor and finish experiment
 */
static void Motor_Stop(void)
{
    motor_enabled = 0;

    Motor_DisableDriver();

    PI_Reset(&motor_pi);

    rpm_reference = 0.0f;

    telemetry_reference = 0.0f;
    telemetry_voltage = 0.0f;
    telemetry_raw_voltage = 0.0f;
    telemetry_integral = 0.0f;
    telemetry_ccr = 0;
    telemetry_error = -telemetry_rpm;

    test_finished = 1;
}


/**
 * @brief Motor speed control loop
 *        Called every 5 ms by TIM6
 */
static void Motor_ControlUpdate(void)
{
    if (!motor_enabled)
    {
        return;
    }

    /* Experiment timestamp */
    uint32_t time_ms =
        control_ticks * CONTROL_PERIOD_MS;

    control_ticks++;

    telemetry_time_ms = time_ms;

    /* Read encoder counter */
    uint32_t count =
        __HAL_TIM_GET_COUNTER(&htim2);

    /* Estimate motor shaft speed */
    float omega =
        ENCODER_SIGN *
        SpeedEstimator_Update(&motor_speed, count);

    /* Convert motor speed to gearbox RPM */
    float rpm =
        omega * 60.0f /
        (TWO_PI * MOTOR_GEAR_RATIO);

    telemetry_count = count;
    telemetry_rpm = rpm;

    /* Experiment timeout */
    if (time_ms >=
        TEST_DURATION_TICKS * CONTROL_PERIOD_MS)
    {
        Motor_Stop();
        return;
    }

    /* Wrong feedback direction */
    if (rpm < -10.0f)
    {
        motor_fault = 1;
        Motor_Stop();
        return;
    }

    /* Get current speed reference */
    rpm_reference = Motor_GetReference(time_ms);

    telemetry_reference = rpm_reference;
    telemetry_error = rpm_reference - rpm;

    /* Zero reference: disable drive and coast */
    if (rpm_reference <= 0.0f)
    {
        Motor_DisableDriver();

        PI_Reset(&motor_pi);

        stall_ticks = 0;

        telemetry_voltage = 0.0f;
        telemetry_raw_voltage = 0.0f;
        telemetry_integral = 0.0f;
        telemetry_ccr = 0;

        return;
    }

    /* Enable driver and allow one control period
       for wake-up before applying PWM */
    if (!driver_enabled)
    {
        Motor_SetVoltage(0.0f);

        HAL_GPIO_WritePin(
            MOTOR_1_SLP_GPIO_Port,
            MOTOR_1_SLP_Pin,
            GPIO_PIN_SET);

        driver_enabled = 1;

        return;
    }

    /* Convert reference RPM to motor rad/s */
    float omega_ref =
        rpm_reference *
        TWO_PI *
        MOTOR_GEAR_RATIO / 60.0f;

    /* PI controller */
    float voltage = PI_Update(
        &motor_pi,
        omega_ref,
        omega);

    /* Stall detection */
    if ((rpm_reference > 0.0f) &&
        (fabsf(rpm) < 5.0f) &&
        (voltage > 1.0f))
    {
        stall_ticks++;

        if (stall_ticks >= STALL_TIMEOUT_TICKS)
        {
            motor_fault = 2;
            Motor_Stop();
            return;
        }
    }
    else
    {
        stall_ticks = 0;
    }

    /* Update motor PWM */
    Motor_SetVoltage(voltage);

    /* Save telemetry */
    telemetry_voltage = voltage;
    telemetry_raw_voltage = motor_pi.raw_voltage;
    telemetry_integral = motor_pi.integral;

    telemetry_ccr =
        __HAL_TIM_GET_COMPARE(
            &htim3,
            MOTOR_PWM_CHANNEL);
}


/**
 * @brief Send telemetry over UART
 */
static void Motor_SendTelemetry(void)
{
    uint32_t time_ms;
    uint32_t count;
    uint32_t ccr;

    float rpm;
    float reference;
    float error;
    float voltage;
    float raw_voltage;
    float integral;

    uint8_t fault;

    /* Atomic telemetry snapshot */
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    time_ms = telemetry_time_ms;

    reference = telemetry_reference;
    rpm = telemetry_rpm;
    error = telemetry_error;

    voltage = telemetry_voltage;
    raw_voltage = telemetry_raw_voltage;
    integral = telemetry_integral;

    count = telemetry_count;
    ccr = telemetry_ccr;
    fault = motor_fault;

    __set_PRIMASK(primask);

    char buffer[256];

    int len = snprintf(
        buffer,
        sizeof(buffer),

        "%lu,%.2f,%.2f,%.2f,"
        "%.3f,%.3f,%.3f,%ld,%lu,%u\r\n",

        (unsigned long)time_ms,

        reference,
        rpm,
        error,

        voltage,
        raw_voltage,
        integral,

        (long)(int32_t)count,
        (unsigned long)ccr,
        (unsigned int)fault);

    if (len > 0 && len < (int)sizeof(buffer))
    {
        HAL_UART_Transmit(
            &huart2,
            (uint8_t *)buffer,
            (uint16_t)len,
            100);
    }
}


/**
 * @brief Main motor control application
 */
void control_main(void)
{
    /* Keep driver disabled during initialization */
    Motor_DisableDriver();

    /* Set forward direction */
    HAL_GPIO_WritePin(
        MOTOR_PH_GPIO_Port,
        MOTOR_PH_Pin,
        GPIO_PIN_SET);

    /* Start encoder timer */
    if (HAL_TIM_Encoder_Start(
            &htim2,
            TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    __HAL_TIM_SET_COUNTER(&htim2, 0);

    /* Start PWM */
    if (HAL_TIM_PWM_Start(
            &htim3,
            MOTOR_PWM_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    Motor_SetVoltage(0.0f);

    /* Initialize PI controller */
    if (!PI_Init(
            &motor_pi,
            MOTOR_KP,
            MOTOR_KI,
            MOTOR_KAW,
            CONTROL_DT,
            0.0f,
            MOTOR_VOLTAGE_LIMIT))
    {
        Error_Handler();
    }

    /* Initialize speed estimator */
    if (!SpeedEstimator_Init(
            &motor_speed,
            ENCODER_CPR,
            CONTROL_DT,
            ENCODER_WINDOW,
            __HAL_TIM_GET_COUNTER(&htim2)))
    {
        Error_Handler();
    }

    /* Wait before starting experiment */
    HAL_Delay(2000);

    /* Reset control state */
    control_ticks = 0;
    stall_ticks = 0;

    motor_fault = 0;
    test_finished = 0;

    rpm_reference = 0.0f;

    PI_Reset(&motor_pi);

    SpeedEstimator_Reset(
        &motor_speed,
        __HAL_TIM_GET_COUNTER(&htim2));

    /* Send CSV header */
    const char header[] =
        "time_ms,rpm_ref,rpm_measured,error_rpm,"
        "voltage,raw_voltage,integral,"
        "encoder_count,ccr,fault\r\n";

    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)header,
        sizeof(header) - 1u,
        100);

    /* Enable control loop */
    motor_enabled = 1;

    __HAL_TIM_SET_COUNTER(&htim6, 0);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);

    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    {
        Motor_Stop();
        Error_Handler();
    }

    uint32_t last_telemetry = HAL_GetTick();

    while (1)
    {
        if (test_finished)
        {
            HAL_TIM_Base_Stop_IT(&htim6);

            /* Send final telemetry sample */
            Motor_SendTelemetry();

            while (1)
            {
                HAL_Delay(100);
            }
        }

        uint32_t now = HAL_GetTick();

        if ((now - last_telemetry) >=
            TELEMETRY_PERIOD_MS)
        {
            last_telemetry = now;

            Motor_SendTelemetry();
        }

        HAL_Delay(1);
    }
}


/**
 * @brief Control timer interrupt callback
 */
void HAL_TIM_PeriodElapsedCallback(
    TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        Motor_ControlUpdate();
    }
}