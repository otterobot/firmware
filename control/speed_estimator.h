#ifndef SPEED_ESTIMATOR_H
#define SPEED_ESTIMATOR_H
#include <stdint.h>
#include <stdbool.h>
#define SPEED_MAX_WINDOW 32u
typedef struct {
    uint32_t history[SPEED_MAX_WINDOW];
    uint32_t window, index;
    float rad_per_count_per_second;
} SpeedEstimator;
/* Counter must be free-running, 32-bit, ARR=UINT32_MAX. */
bool SpeedEstimator_Init(SpeedEstimator *s, uint32_t counts_per_rev,
                         float dt, uint32_t window, uint32_t initial_count);
void SpeedEstimator_Reset(SpeedEstimator *s, uint32_t count);
float SpeedEstimator_Update(SpeedEstimator *s, uint32_t count);
#endif
