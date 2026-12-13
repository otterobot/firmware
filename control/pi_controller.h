#ifndef PI_CONTROLLER_H
#define PI_CONTROLLER_H
#include <stdbool.h>
typedef struct {
    float kp, ki, kaw, dt, min_voltage, max_voltage;
    float integral, raw_voltage;
} PI_Controller;
bool PI_Init(PI_Controller *p, float kp, float ki, float kaw,
             float dt, float min_voltage, float max_voltage);
void PI_Reset(PI_Controller *p);
float PI_Update(PI_Controller *p, float reference, float measured);
#endif
