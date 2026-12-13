#include "pi_controller.h"
#include <math.h>
#include <stddef.h>
bool PI_Init(PI_Controller *p, float kp, float ki, float kaw,
             float dt, float min_voltage, float max_voltage)
{
    if (!p || !isfinite(kp) || !isfinite(ki) || !isfinite(kaw) ||
        !isfinite(dt) || !isfinite(min_voltage) || !isfinite(max_voltage) ||
        kp < 0 || ki < 0 || kaw < 0 || dt <= 0 ||
        min_voltage > 0 || max_voltage < 0 || min_voltage >= max_voltage ||
        kaw * dt > 1.0f) return false;
    *p = (PI_Controller){kp, ki, kaw, dt, min_voltage, max_voltage, 0, 0};
    return true;
}
void PI_Reset(PI_Controller *p)
{
    p->integral = 0.0f;
    p->raw_voltage = 0.0f;
}
float PI_Update(PI_Controller *p, float reference, float measured)
{
    const float error = reference - measured;
    const float candidate = p->integral + p->ki * p->dt * error;
    const float raw = p->kp * error + candidate;
    const float u = fminf(p->max_voltage, fmaxf(p->min_voltage, raw));
    p->integral = candidate + p->kaw * p->dt * (u - raw);
    p->raw_voltage = raw;
    return u;
}
