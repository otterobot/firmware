#include "speed_estimator.h"
#include <math.h>
#include <stddef.h>
#define TWO_PI 6.2831853071795864769f
bool SpeedEstimator_Init(SpeedEstimator *s, uint32_t counts_per_rev,
                         float dt, uint32_t window, uint32_t initial_count)
{
    if (!s || !counts_per_rev || !isfinite(dt) || dt <= 0 ||
        window == 0 || window > SPEED_MAX_WINDOW) return false;
    s->window = window;
    s->rad_per_count_per_second = TWO_PI / ((float)counts_per_rev * dt * (float)window);
    SpeedEstimator_Reset(s, initial_count);
    return true;
}
void SpeedEstimator_Reset(SpeedEstimator *s, uint32_t count)
{
    for (uint32_t j = 0; j < s->window; ++j) s->history[j] = count;
    s->index = 0;
}
float SpeedEstimator_Update(SpeedEstimator *s, uint32_t count)
{
    uint32_t delta = count - s->history[s->index];
    s->history[s->index] = count;
    s->index = (s->index + 1u) % s->window;
    /* Modular subtraction handles forward/reverse wrap without signed overflow.
       Requires absolute motion < 2^31 counts per measurement window. */
    int64_t signed_delta = delta <= INT32_MAX ? (int64_t)delta : (int64_t)delta - INT64_C(4294967296);
    return (float)signed_delta * s->rad_per_count_per_second;
}
