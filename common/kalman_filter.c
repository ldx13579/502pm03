#include "kalman_filter.h"
#include <string.h>
#include <math.h>

static KalmanFilter moisture_filters[SENSOR_COUNT];
static KalmanFilter temperature_filter;
static float last_residual = 0.0f;
static uint8_t was_outlier = 0;

void Kalman_Init(KalmanFilter* kf, float initial_value, float process_noise, float measurement_noise) {
    if (kf != NULL) {
        kf->x = initial_value;
        kf->P = 1.0f;
        kf->Q = process_noise;
        kf->R = measurement_noise;
        kf->residual_threshold = KALMAN_RESIDUAL_THRESHOLD;
        kf->outlier_weight = KALMAN_OUTLIER_WEIGHT;
        kf->outlier_count = 0;
    }
}

float Kalman_Update(KalmanFilter* kf, float measurement) {
    if (kf == NULL) {
        return measurement;
    }
    
    kf->P = kf->P + kf->Q;
    
    float residual = measurement - kf->x;
    last_residual = residual;
    
    float abs_residual = fabs(residual);
    was_outlier = (abs_residual > kf->residual_threshold);
    
    float effective_K;
    if (was_outlier) {
        kf->outlier_count++;
        float reduced_R = kf->R / kf->outlier_weight;
        effective_K = kf->P / (kf->P + reduced_R);
        effective_K *= kf->outlier_weight;
    } else {
        effective_K = kf->P / (kf->P + kf->R);
    }
    
    if (was_outlier && kf->outlier_count > 10) {
        kf->outlier_count = 0;
        kf->x = measurement;
        kf->P = 1.0f;
        return kf->x;
    }
    
    kf->x = kf->x + effective_K * residual;
    
    kf->P = (1.0f - effective_K) * kf->P;
    
    if (kf->P < 0.001f) {
        kf->P = 0.001f;
    }
    
    return kf->x;
}

void Kalman_Reset(KalmanFilter* kf, float initial_value) {
    if (kf != NULL) {
        kf->x = initial_value;
        kf->P = 1.0f;
        kf->outlier_count = 0;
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

void Kalman_SetResidualThreshold(KalmanFilter* kf, float threshold) {
    if (kf != NULL && threshold > 0.0f) {
        kf->residual_threshold = threshold;
    }
}

void Kalman_SetOutlierWeight(KalmanFilter* kf, float weight) {
    if (kf != NULL && weight > 0.0f && weight <= 1.0f) {
        kf->outlier_weight = weight;
    }
}

uint8_t Kalman_WasLastOutlier(KalmanFilter* kf) {
    (void)kf;
    return was_outlier;
}

uint8_t Kalman_GetOutlierCount(KalmanFilter* kf) {
    if (kf != NULL) {
        return kf->outlier_count;
    }
    return 0;
}

float Kalman_GetLastResidual(KalmanFilter* kf) {
    (void)kf;
    return last_residual;
}
