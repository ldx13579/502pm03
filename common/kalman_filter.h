#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <stdint.h>
#include "config.h"
#include "types.h"

void Kalman_Init(KalmanFilter* kf, float initial_value, float process_noise, float measurement_noise);
float Kalman_Update(KalmanFilter* kf, float measurement);
void Kalman_Reset(KalmanFilter* kf, float initial_value);
float Kalman_GetEstimate(KalmanFilter* kf);
void Kalman_InitAll(void);
float Kalman_FilterMoisture(float raw_value, uint8_t sensor_index);
float Kalman_FilterTemperature(float raw_value);

void Kalman_SetResidualThreshold(KalmanFilter* kf, float threshold);
void Kalman_SetOutlierWeight(KalmanFilter* kf, float weight);
uint8_t Kalman_WasLastOutlier(KalmanFilter* kf);
uint8_t Kalman_GetOutlierCount(KalmanFilter* kf);
float Kalman_GetLastResidual(KalmanFilter* kf);

float Kalman_GetEffectiveR(KalmanFilter* kf);
float Kalman_GetBaseR(KalmanFilter* kf);
float Kalman_GetResidualRatio(KalmanFilter* kf);
void Kalman_SetAdaptiveScale(KalmanFilter* kf, float scale);
void Kalman_SetMaxRMultiplier(KalmanFilter* kf, float max_mult);

#endif
