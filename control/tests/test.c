#include "pi_controller.h"
#include "speed_estimator.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void)
{
    PI_Controller p;
    assert(PI_Init(&p, .0048482403f, .1448263238f, 29.871936f, .005f, -6.f, 6.f));
    float u = PI_Update(&p, 314.159265f, 0.f);
    assert(fabsf(u - 1.7506375f) < .001f);
    for (int j=0;j<1000;j++) assert(PI_Update(&p, 1256.637f, 0.f) <= 6.f);
    assert(fabsf(p.integral) < 10.f);
    PI_Reset(&p); assert(p.integral == 0);
    SpeedEstimator s;
    assert(SpeedEstimator_Init(&s, 28, .005f, 4, 0));
    for (uint32_t j=1;j<=4;j++) u=SpeedEstimator_Update(&s, j*7);
    assert(fabsf(u-314.159265f)<.001f);
    SpeedEstimator_Reset(&s, UINT32_MAX-2);
    u=SpeedEstimator_Update(&s, 4);
    assert(fabsf(u-78.539816f)<.001f);
    SpeedEstimator_Reset(&s, 2);
    u=SpeedEstimator_Update(&s, UINT32_MAX-4);
    assert(fabsf(u+78.539816f)<.001f);
    puts("All tests passed");
}
