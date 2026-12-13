#include "control_main.h"
#include "motor_controller.h"
#include "tim.h"
#include "usart.h"
#include <stdio.h>

static MotorController motor1, motor2;
static uint32_t control_ticks;
static volatile uint32_t experiment_time_ms;
static volatile bool test_finished;

static float Motor_1_GetReference(uint32_t t)
{
    if (t < 1000u)  return 0.0f;
    if (t < 3000u)  return 50.0f;
    if (t < 5000u)  return 50.0f;
    if (t < 8000u)  return 150.0f;
    if (t < 11000u) return 100.0f;
    if (t < 14000u) return 0.0f;

    return 0.0f;
}

static float Motor_2_GetReference(uint32_t t)
{
    if (t < 1000u)  return 0.0f;
    if (t < 3000u)  return 0.0f;
    if (t < 5000u)  return 100.0f;
    if (t < 8000u)  return 100.0f;
    if (t < 11000u) return 150.0f;
    if (t < 14000u) return 50.0f;

    return 0.0f;
}

static void StopTest(void)
{
    Motor_Stop(&motor1);
    Motor_Stop(&motor2);
    test_finished = true;
}

static void Control_Update(void)
{
    if (test_finished)
        return;

    uint32_t t = control_ticks++ * CONTROL_PERIOD_MS;

    experiment_time_ms = t;

    if (t >= TEST_DURATION_MS)
    {
        StopTest();
        return;
    }

    float ref1 = Motor_1_GetReference(t);
    float ref2 = Motor_2_GetReference(t);

    Motor_Update(&motor1, (TEST_MODE & 1u) ? ref1 : 0.0f);

    if (motor1.telemetry.fault)
    {
        StopTest();
        return;
    }

    Motor_Update(&motor2, (TEST_MODE & 2u) ? ref2 : 0.0f);

    if (motor2.telemetry.fault)
    {
        StopTest();
        return;
    }
}

static void SendTelemetry(void)
{
    MotorTelemetry a, b;
    uint32_t t;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    t = experiment_time_ms;
    a = motor1.telemetry;
    b = motor2.telemetry;
    __set_PRIMASK(primask);

    char buffer[256];
    int len = snprintf(buffer, sizeof(buffer),
                       "%lu,%.2f,%.2f,%.3f,%.3f,%.3f,%ld,%lu,%u,"
                       "%.2f,%.2f,%.3f,%.3f,%.3f,%ld,%lu,%u\r\n",
                       (unsigned long)t,
                       a.reference, a.rpm, a.voltage, a.raw_voltage, a.integral,
                       (long)(int32_t)a.count, (unsigned long)a.ccr, (unsigned)a.fault,
                       b.reference, b.rpm, b.voltage, b.raw_voltage, b.integral,
                       (long)(int32_t)b.count, (unsigned long)b.ccr, (unsigned)b.fault);
    if (len > 0 && len < (int)sizeof(buffer))
        HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)len, 100);
}

void control_main(void)
{
    HAL_GPIO_WritePin(MOTOR_1_SLP_GPIO_Port, MOTOR_1_SLP_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_2_SLP_GPIO_Port, MOTOR_2_SLP_Pin, GPIO_PIN_RESET);
    MotorConfig config1 = {
        .encoder = &htim2, .pwm = &htim3, .pwm_channel = TIM_CHANNEL_3, .ph_port = MOTOR_1_PH_GPIO_Port, .ph_pin = MOTOR_1_PH_Pin, .slp_port = MOTOR_1_SLP_GPIO_Port, .slp_pin = MOTOR_1_SLP_Pin, .encoder_sign = MOTOR_1_ENCODER_SIGN};
    MotorConfig config2 = {
        .encoder = &htim5, .pwm = &htim3, .pwm_channel = TIM_CHANNEL_4, .ph_port = MOTOR_2_PH_GPIO_Port, .ph_pin = MOTOR_2_PH_Pin, .slp_port = MOTOR_2_SLP_GPIO_Port, .slp_pin = MOTOR_2_SLP_Pin, .encoder_sign = MOTOR_2_ENCODER_SIGN};
    if (!Motor_Init(&motor1, config1) || !Motor_Init(&motor2, config2))
    {
        HAL_GPIO_WritePin(MOTOR_1_SLP_GPIO_Port, MOTOR_1_SLP_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_2_SLP_GPIO_Port, MOTOR_2_SLP_Pin, GPIO_PIN_RESET);
        Error_Handler();
        return;
    }

    HAL_GPIO_WritePin(
        MOTOR_2_PH_GPIO_Port,
        MOTOR_2_PH_Pin,
        GPIO_PIN_RESET);
    HAL_Delay(2000);
    SpeedEstimator_Reset(&motor1.speed, __HAL_TIM_GET_COUNTER(&htim2));
    SpeedEstimator_Reset(&motor2.speed, __HAL_TIM_GET_COUNTER(&htim5));
    control_ticks = 0;
    experiment_time_ms = 0;
    test_finished = false;
    const char header[] =
        "time_ms,m1_ref,m1_rpm,m1_voltage,m1_raw,m1_integral,m1_count,m1_ccr,m1_fault,"
        "m2_ref,m2_rpm,m2_voltage,m2_raw,m2_integral,m2_count,m2_ccr,m2_fault\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t *)header, sizeof(header) - 1u, 100);
    __HAL_TIM_SET_COUNTER(&htim6, 0u);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    {
        StopTest();
        Error_Handler();
        return;
    }
    uint32_t last = HAL_GetTick();
    while (1)
    {
        if (test_finished)
        {
            HAL_TIM_Base_Stop_IT(&htim6);
            SendTelemetry();
            while (1)
                HAL_Delay(100);
        }
        uint32_t now = HAL_GetTick();
        if (now - last >= TELEMETRY_PERIOD_MS)
        {
            last = now;
            SendTelemetry();
        }
        HAL_Delay(1);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
        Control_Update();
}
