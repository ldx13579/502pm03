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
        kf->R_base = measurement_noise;
        kf->R_current = measurement_noise;
        kf->residual_threshold = KALMAN_RESIDUAL_THRESHOLD;
        kf->outlier_weight = KALMAN_OUTLIER_WEIGHT;
        kf->outlier_count = 0;
        kf->residual_index = 0;
        memset(kf->residual_history, 0, sizeof(kf->residual_history));
    }
}

static float calculate_adaptive_R(float residual, float R_base, float threshold) {
    float abs_residual = fabs(residual);
    
    if (abs_residual <= threshold * 0.5f) {
        return R_base;
    }
    
    if (abs_residual > threshold) {
        float ratio = abs_residual / threshold;
        float scale_factor = 1.0f + (ratio - 1.0f) * 9.0f;
        return R_base * scale_factor;
    }
    
    float t = (abs_residual - threshold * 0.5f) / (threshold * 0.5f);
    float sigmoid_t = 1.0f / (1.0f + expf(-10.0f * (t - 0.5f)));
    float scale_factor = 1.0f + sigmoid_t * 4.0f;
    
    return R_base * scale_factor;
}

static float calculate_dynamic_gain(float residual, float threshold, float base_gain) {
    float abs_residual = fabs(residual);
    
    if (abs_residual <= threshold) {
        return base_gain;
    }
    
    float ratio = abs_residual / threshold;
    
    if (ratio > 5.0f) {
        ratio = 5.0f;
    }
    
    float weight = 1.0f / (1.0f + (ratio - 1.0f) * 4.0f);
    
    if (weight < 0.01f) {
        weight = 0.01f;
    }
    
    return base_gain * weight;
}

float Kalman_Update(KalmanFilter* kf, float measurement) {
    if (kf == NULL) {
        return measurement;
    }
    
    float predicted_x = kf->x;
    
    kf->P = kf->P + kf->Q;
    
    float residual = measurement - predicted_x;
    last_residual = residual;
    
    kf->residual_history[kf->residual_index] = residual;
    kf->residual_index = (kf->residual_index + 1) % 10;
    
    float abs_residual = fabs(residual);
    was_outlier = (abs_residual > kf->residual_threshold);
    
    if (was_outlier) {
        kf->outlier_count++;
    }
    
    kf->R_current = calculate_adaptive_R(residual, kf->R_base, kf->residual_threshold);
    
    float K_base = kf->P / (kf->P + kf->R_current);
    
    float effective_K = calculate_dynamic_gain(residual, kf->residual_threshold, K_base);
    
    if (kf->outlier_count > 5) {
        float residual_sum = 0.0f;
        for (uint8_t i = 0; i < 10; i++) {
            residual_sum += fabs(kf->residual_history[i]);
        }
        float avg_residual = residual_sum / 10.0f;
        
        if (avg_residual > kf->residual_threshold * 2.0f) {
            kf->x = measurement;
            kf->P = 1.0f;
            kf->R_current = kf->R_base;
            kf->outlier_count = 0;
            return kf->x;
        }
    }
    
    kf->x = kf->x + effective_K * residual;
    
    kf->P = (1.0f - effective_K) * kf->P;
    
    if (kf->P < 0.001f) {
        kf->P = 0.001f;
    }
    
    if (kf->P > 100.0f) {
        kf->P = 100.0f;
    }
    
    return kf->x;
}

void Kalman_Reset(KalmanFilter* kf, float initial_value) {
    if (kf != NULL) {
        kf->x = initial_value;
        kf->P = 1.0f;
        kf->R_current = kf->R_base;
        kf->outlier_count = 0;
        kf->residual_index = 0;
        memset(kf->residual_history, 0, sizeof(kf->residual_history));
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

float Kalman_GetCurrentR(KalmanFilter* kf) {
    if (kf != NULL) {
        return kf->R_current;
    }
    return 0.0f;
}

float Kalman_GetBaseR(KalmanFilter* kf) {
    if (kf != NULL) {
        return kf->R_base;
    }
    return 0.0f;
}

float Kalman_GetCovarianceP(KalmanFilter* kf) {
    if (kf != NULL) {
        return kf->P;
    }
    return 0.0f;
}
