#include "kalman_filter.h"
#include <string.h>
#include <math.h>

static KalmanFilter moisture_filters[SENSOR_COUNT];
static KalmanFilter temperature_filter;
static float last_residual = 0.0f;
static float last_effective_R = 0.0f;
static uint8_t was_outlier = 0;

#define KALMAN_ADAPTIVE_SCALE 2.0f
#define KALMAN_MAX_R_MULTIPLIER 100.0f
#define KALMAN_MIN_R_MULTIPLIER 1.0f

void Kalman_Init(KalmanFilter* kf, float initial_value, float process_noise, float measurement_noise) {
    if (kf != NULL) {
        kf->x = initial_value;
        kf->P = 1.0f;
        kf->Q = process_noise;
        kf->R = measurement_noise;
        kf->residual_threshold = KALMAN_RESIDUAL_THRESHOLD;
        kf->outlier_weight = KALMAN_OUTLIER_WEIGHT;
        kf->outlier_count = 0;
        last_effective_R = measurement_noise;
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
    float ratio = abs_residual / kf->residual_threshold;
    
    float R_effective;
    
    if (ratio <= 1.0f) {
        R_effective = kf->R;
        was_outlier = 0;
    } else {
        float r_multiplier = KALMAN_MIN_R_MULTIPLIER + (ratio - 1.0f) * KALMAN_ADAPTIVE_SCALE;
        
        if (r_multiplier > KALMAN_MAX_R_MULTIPLIER) {
            r_multiplier = KALMAN_MAX_R_MULTIPLIER;
        }
        
        R_effective = kf->R * r_multiplier;
        was_outlier = 1;
        kf->outlier_count++;
    }
    
    last_effective_R = R_effective;
    
    float K = kf->P / (kf->P + R_effective);
    
    if (was_outlier && kf->outlier_count > 20) {
        kf->outlier_count = 0;
        kf->x = measurement;
        kf->P = 1.0f;
        return kf->x;
    }
    
    kf->x = kf->x + K * residual;
    
    kf->P = (1.0f - K) * kf->P;
    
    if (kf->P < 0.0001f) {
        kf->P = 0.0001f;
    }
    
    if (kf->P > 10.0f) {
        kf->P = 10.0f;
    }
    
    return kf->x;
}

void Kalman_Reset(KalmanFilter* kf, float initial_value) {
    if (kf != NULL) {
        kf->x = initial_value;
        kf->P = 1.0f;
        kf->outlier_count = 0;
        last_effective_R = kf->R;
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

float Kalman_GetEffectiveR(KalmanFilter* kf) {
    (void)kf;
    return last_effective_R;
}

float Kalman_GetBaseR(KalmanFilter* kf) {
    if (kf != NULL) {
        return kf->R;
    }
    return 0.0f;
}

float Kalman_GetResidualRatio(KalmanFilter* kf) {
    (void)kf;
    if (kf != NULL && kf->residual_threshold > 0.0f) {
        return fabs(last_residual) / kf->residual_threshold;
    }
    return 0.0f;
}

void Kalman_SetAdaptiveScale(KalmanFilter* kf, float scale) {
    (void)kf;
}

void Kalman_SetMaxRMultiplier(KalmanFilter* kf, float max_mult) {
    (void)kf;
}
