#include "kalman_filter.h"
#include <string.h>

static KalmanFilter moisture_filters[SENSOR_COUNT];
static KalmanFilter temperature_filter;

void Kalman_Init(KalmanFilter* kf, float initial_value, float process_noise, float measurement_noise) {
    if (kf != NULL) {
        kf->x = initial_value;
        kf->P = 1.0f;
        kf->Q = process_noise;
        kf->R = measurement_noise;
    }
}

float Kalman_Update(KalmanFilter* kf, float measurement) {
    if (kf == NULL) {
        return measurement;
    }
    
    kf->P = kf->P + kf->Q;
    
    float K = kf->P / (kf->P + kf->R);
    
    kf->x = kf->x + K * (measurement - kf->x);
    
    kf->P = (1.0f - K) * kf->P;
    
    return kf->x;
}

void Kalman_Reset(KalmanFilter* kf, float initial_value) {
    if (kf != NULL) {
        kf->x = initial_value;
        kf->P = 1.0f;
    }
}

float Kalman_GetEstimate(KalmanFilter* kf) {
    if (kf != NULL) {
        return kf->x;
    }
    return 0.0f;
}

void Kalman_InitAll(void) {
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        Kalman_Init(&moisture_filters[i], 50.0f, KALMAN_PROCESS_NOISE, KALMAN_MEASUREMENT_NOISE);
    }
    Kalman_Init(&temperature_filter, 25.0f, 0.01f, 0.05f);
}

float Kalman_FilterMoisture(float raw_value, uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return raw_value;
    }
    return Kalman_Update(&moisture_filters[sensor_index], raw_value);
}

float Kalman_FilterTemperature(float raw_value) {
    return Kalman_Update(&temperature_filter, raw_value);
}
