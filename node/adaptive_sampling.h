#ifndef ADAPTIVE_SAMPLING_H
#define ADAPTIVE_SAMPLING_H

#include <stdint.h>
#include "config.h"
#include "types.h"

#define OUTLIER_STDDEV_MULTIPLIER 3.0f
#define MIN_VALID_SAMPLES_FOR_STATS 5

typedef struct {
    float moisture[SENSOR_COUNT];
    uint32_t timestamp;
    uint32_t interval_ms;
    uint8_t is_outlier;
} MoistureSample;

typedef struct {
    MoistureSample history[MOISTURE_HISTORY_SIZE];
    uint8_t history_index;
    uint8_t history_count;
    
    uint32_t current_interval;
    uint32_t next_wakeup_time;
    
    SamplingRate sampling_rate;
    
    float change_rate_10cm;
    float change_rate_30cm;
    float change_rate_50cm;
    float avg_change_rate;
    
    uint8_t consecutive_stable_count;
    uint8_t consecutive_rapid_count;
    
    float mean_10cm, mean_30cm, mean_50cm;
    float stddev_10cm, stddev_30cm, stddev_50cm;
    uint8_t outlier_count;
} AdaptiveSamplingState;

void AdaptiveSampling_Init(void);
void AdaptiveSampling_AddSample(float moisture_10cm, float moisture_30cm, float moisture_50cm, uint32_t timestamp);
uint32_t AdaptiveSampling_CalculateInterval(void);
void AdaptiveSampling_UpdateChangeRate(void);
SamplingRate AdaptiveSampling_GetRate(void);
uint32_t AdaptiveSampling_GetCurrentInterval(void);
uint8_t AdaptiveSampling_ShouldWakeUp(uint32_t current_time);
void AdaptiveSampling_SetNextWakeup(uint32_t current_time);
float AdaptiveSampling_GetAvgChangeRate(void);

float AdaptiveSampling_CalculateSlope(float* values, uint8_t count, uint32_t interval_ms);
float AdaptiveSampling_CalculateLinearRegression(float* x, float* y, uint8_t count);
uint8_t AdaptiveSampling_DetectTrend(float change_rate);

void AdaptiveSampling_CalculateStats(float* values, uint8_t count, float* mean, float* stddev);
uint8_t AdaptiveSampling_IsOutlier(float value, float mean, float stddev);
uint8_t AdaptiveSampling_FilterOutliers(float* values, float* times, uint8_t count, 
                                         float* filtered_values, float* filtered_times,
                                         uint8_t* filtered_count);
uint8_t AdaptiveSampling_GetOutlierCount(void);
void AdaptiveSampling_UpdateAllStats(void);

void AdaptiveSampling_EnterUltraLowPower(void);
void AdaptiveSampling_ExitUltraLowPower(void);
uint8_t AdaptiveSampling_IsInUltraLowPower(void);
void AdaptiveSampling_PrepareForStopMode(void);
void AdaptiveSampling_EnterStopMode(uint32_t duration_ms);

#endif
