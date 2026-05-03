#include "temperature_compensation.h"
#include <string.h>
#include <math.h>

static CalibrationParams sensor_calibration[SENSOR_COUNT];
static uint8_t dynamic_calibration_active = 0;
static float temperature_history[MAX_CALIBRATION_SAMPLES];
static uint8_t temp_history_index = 0;
static uint8_t temp_history_count = 0;

static void solve_linear_least_squares(float A[][3], float B[], float X[], uint8_t n);
static float calculate_temp_stability(void);

void TempComp_Init(void) {
    memset(sensor_calibration, 0, sizeof(sensor_calibration));
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        sensor_calibration[i].slope = 1.0f;
        sensor_calibration[i].intercept = 0.0f;
        sensor_calibration[i].temp_coefficient = 0.001f;
        sensor_calibration[i].last_temp = 25.0f;
        sensor_calibration[i].sample_count = 0;
        sensor_calibration[i].avg_temp_constant = 25.0f;
        sensor_calibration[i].is_temp_stable = 0;
        memset(sensor_calibration[i].raw_moisture, 0, sizeof(sensor_calibration[i].raw_moisture));
        memset(sensor_calibration[i].temperature, 0, sizeof(sensor_calibration[i].temperature));
        memset(sensor_calibration[i].reference_moisture, 0, sizeof(sensor_calibration[i].reference_moisture));
    }
    
    memset(temperature_history, 0, sizeof(temperature_history));
    temp_history_index = 0;
    temp_history_count = 0;
    dynamic_calibration_active = 0;
}

void TempComp_SetCalibrationParams(uint8_t sensor_index, CalibrationParams* params) {
    if (sensor_index < SENSOR_COUNT && params != NULL) {
        sensor_calibration[sensor_index].slope = params->slope;
        sensor_calibration[sensor_index].intercept = params->intercept;
        sensor_calibration[sensor_index].temp_coefficient = params->temp_coefficient;
    }
}

float TempComp_ApplyCompensation(float raw_moisture, float temperature, uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return raw_moisture;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    params->last_temp = temperature;
    
    if (dynamic_calibration_active) {
        temperature_history[temp_history_index] = temperature;
        temp_history_index = (temp_history_index + 1) % MAX_CALIBRATION_SAMPLES;
        if (temp_history_count < MAX_CALIBRATION_SAMPLES) {
            temp_history_count++;
        }
        
        float stability = calculate_temp_stability();
        if (stability < TEMP_COMP_CONSTANT_THRESHOLD) {
            params->is_temp_stable = 1;
        } else {
            params->is_temp_stable = 0;
        }
    }
    
    float temp_correction = params->temp_coefficient * (temperature - 25.0f);
    float compensated = params->slope * raw_moisture + params->intercept - temp_correction;
    
    if (compensated < 0.0f) compensated = 0.0f;
    if (compensated > 100.0f) compensated = 100.0f;
    
    return compensated;
}

void TempComp_PerformCalibration(float raw_values[], float reference_values[], float temperatures[], uint8_t count, uint8_t sensor_index) {
    if (count < 3 || sensor_index >= SENSOR_COUNT) {
        return;
    }
    
    float A[MAX_CALIBRATION_SAMPLES][3];
    float B[MAX_CALIBRATION_SAMPLES];
    float X[3];
    
    for (uint8_t i = 0; i < count; i++) {
        A[i][0] = raw_values[i];
        A[i][1] = 1.0f;
        A[i][2] = -(temperatures[i] - 25.0f);
        B[i] = reference_values[i];
    }
    
    solve_linear_least_squares(A, B, X, count);
    
    sensor_calibration[sensor_index].slope = X[0];
    sensor_calibration[sensor_index].intercept = X[1];
    sensor_calibration[sensor_index].temp_coefficient = X[2];
    
    if (sensor_calibration[sensor_index].slope < 0.1f) {
        sensor_calibration[sensor_index].slope = 0.1f;
    }
    if (sensor_calibration[sensor_index].slope > 10.0f) {
        sensor_calibration[sensor_index].slope = 10.0f;
    }
    if (sensor_calibration[sensor_index].temp_coefficient > 0.1f) {
        sensor_calibration[sensor_index].temp_coefficient = 0.1f;
    }
    if (sensor_calibration[sensor_index].temp_coefficient < -0.1f) {
        sensor_calibration[sensor_index].temp_coefficient = -0.1f;
    }
}

CalibrationParams* TempComp_GetCalibrationParams(uint8_t sensor_index) {
    if (sensor_index < SENSOR_COUNT) {
        return &sensor_calibration[sensor_index];
    }
    return NULL;
}

void TempComp_StartDynamicCalibration(void) {
    dynamic_calibration_active = 1;
    temp_history_index = 0;
    temp_history_count = 0;
    memset(temperature_history, 0, sizeof(temperature_history));
    
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        sensor_calibration[i].sample_count = 0;
        sensor_calibration[i].is_temp_stable = 0;
        memset(sensor_calibration[i].raw_moisture, 0, sizeof(sensor_calibration[i].raw_moisture));
        memset(sensor_calibration[i].temperature, 0, sizeof(sensor_calibration[i].temperature));
        memset(sensor_calibration[i].reference_moisture, 0, sizeof(sensor_calibration[i].reference_moisture));
    }
}

void TempComp_StopDynamicCalibration(void) {
    dynamic_calibration_active = 0;
}

uint8_t TempComp_AddCalibrationSample(float raw_moisture, float temperature, uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return 0;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    
    if (params->sample_count >= MAX_CALIBRATION_SAMPLES) {
        for (uint8_t i = 1; i < MAX_CALIBRATION_SAMPLES; i++) {
            params->raw_moisture[i - 1] = params->raw_moisture[i];
            params->temperature[i - 1] = params->temperature[i];
            params->reference_moisture[i - 1] = params->reference_moisture[i];
        }
        params->sample_count = MAX_CALIBRATION_SAMPLES - 1;
    }
    
    uint8_t idx = params->sample_count;
    params->raw_moisture[idx] = raw_moisture;
    params->temperature[idx] = temperature;
    params->reference_moisture[idx] = params->slope * raw_moisture + params->intercept;
    params->sample_count++;
    
    if (params->sample_count >= TEMP_COMP_MIN_SAMPLES) {
        return 1;
    }
    return 0;
}

uint8_t TempComp_IsConstantTemperature(float current_temp) {
    if (temp_history_count < TEMP_COMP_MIN_SAMPLES) {
        return 0;
    }
    
    float sum = 0.0f;
    float sum_sq = 0.0f;
    
    for (uint8_t i = 0; i < temp_history_count; i++) {
        sum += temperature_history[i];
        sum_sq += temperature_history[i] * temperature_history[i];
    }
    
    float mean = sum / temp_history_count;
    float variance = (sum_sq / temp_history_count) - (mean * mean);
    float std_dev = sqrtf(variance);
    
    float current_diff = fabs(current_temp - mean);
    
    if (std_dev < TEMP_COMP_CONSTANT_THRESHOLD && current_diff < TEMP_COMP_CONSTANT_THRESHOLD) {
        for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
            sensor_calibration[i].avg_temp_constant = mean;
            sensor_calibration[i].is_temp_stable = 1;
        }
        return 1;
    }
    
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        sensor_calibration[i].is_temp_stable = 0;
    }
    return 0;
}

static float calculate_temp_stability(void) {
    if (temp_history_count < TEMP_COMP_MIN_SAMPLES) {
        return 100.0f;
    }
    
    float sum = 0.0f;
    float sum_sq = 0.0f;
    
    for (uint8_t i = 0; i < temp_history_count; i++) {
        sum += temperature_history[i];
        sum_sq += temperature_history[i] * temperature_history[i];
    }
    
    float mean = sum / temp_history_count;
    float variance = (sum_sq / temp_history_count) - (mean * mean);
    return sqrtf(variance);
}

void TempComp_UpdateCoefficients(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    
    if (params->sample_count < TEMP_COMP_MIN_SAMPLES) {
        return;
    }
    
    if (!params->is_temp_stable) {
        return;
    }
    
    float A[MAX_CALIBRATION_SAMPLES][3];
    float B[MAX_CALIBRATION_SAMPLES];
    float X[3];
    
    for (uint8_t i = 0; i < params->sample_count; i++) {
        A[i][0] = params->raw_moisture[i];
        A[i][1] = 1.0f;
        A[i][2] = -(params->temperature[i] - 25.0f);
        B[i] = params->reference_moisture[i];
    }
    
    solve_linear_least_squares(A, B, X, params->sample_count);
    
    float new_slope = X[0];
    float new_intercept = X[1];
    float new_temp_coeff = X[2];
    
    if (fabs(new_slope) > 0.0001f && fabs(new_slope) < 100.0f) {
        params->slope = params->slope * 0.7f + new_slope * 0.3f;
    }
    
    if (fabs(new_intercept) < 50.0f) {
        params->intercept = params->intercept * 0.7f + new_intercept * 0.3f;
    }
    
    if (fabs(new_temp_coeff) < 1.0f) {
        params->temp_coefficient = params->temp_coefficient * 0.7f + new_temp_coeff * 0.3f;
    }
    
    if (params->slope < 0.1f) params->slope = 0.1f;
    if (params->slope > 10.0f) params->slope = 10.0f;
    if (params->temp_coefficient > 0.1f) params->temp_coefficient = 0.1f;
    if (params->temp_coefficient < -0.1f) params->temp_coefficient = -0.1f;
}

static void solve_linear_least_squares(float A[][3], float B[], float X[], uint8_t n) {
    if (n < 3) {
        X[0] = 1.0f;
        X[1] = 0.0f;
        X[2] = 0.001f;
        return;
    }
    
    float AtA[3][3] = {0};
    float AtB[3] = {0};
    
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = 0; j < 3; j++) {
            for (uint8_t k = 0; k < 3; k++) {
                AtA[j][k] += A[i][j] * A[i][k];
            }
            AtB[j] += A[i][j] * B[i];
        }
    }
    
    float aug[3][4];
    for (uint8_t i = 0; i < 3; i++) {
        for (uint8_t j = 0; j < 3; j++) {
            aug[i][j] = AtA[i][j];
        }
        aug[i][3] = AtB[i];
    }
    
    for (uint8_t col = 0; col < 3; col++) {
        uint8_t max_row = col;
        float max_val = fabs(aug[col][col]);
        
        for (uint8_t row = col + 1; row < 3; row++) {
            if (fabs(aug[row][col]) > max_val) {
                max_val = fabs(aug[row][col]);
                max_row = row;
            }
        }
        
        if (max_row != col) {
            for (uint8_t j = 0; j < 4; j++) {
                float temp = aug[col][j];
                aug[col][j] = aug[max_row][j];
                aug[max_row][j] = temp;
            }
        }
        
        float pivot = aug[col][col];
        if (fabs(pivot) < 0.0001f) {
            X[0] = 1.0f;
            X[1] = 0.0f;
            X[2] = 0.001f;
            return;
        }
        
        for (uint8_t j = col; j < 4; j++) {
            aug[col][j] /= pivot;
        }
        
        for (uint8_t row = 0; row < 3; row++) {
            if (row != col && fabs(aug[row][col]) > 0.0001f) {
                float factor = aug[row][col];
                for (uint8_t j = col; j < 4; j++) {
                    aug[row][j] -= factor * aug[col][j];
                }
            }
        }
    }
    
    for (uint8_t i = 0; i < 3; i++) {
        X[i] = aug[i][3];
    }
}

uint8_t TempComp_GetSampleCount(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return 0;
    }
    return sensor_calibration[sensor_index].sample_count;
}

uint8_t TempComp_IsTemperatureStable(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return 0;
    }
    return sensor_calibration[sensor_index].is_temp_stable;
}

float TempComp_GetConstantTemperature(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return 25.0f;
    }
    return sensor_calibration[sensor_index].avg_temp_constant;
}

void TempComp_ResetSamples(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    params->sample_count = 0;
    params->is_temp_stable = 0;
    memset(params->raw_moisture, 0, sizeof(params->raw_moisture));
    memset(params->temperature, 0, sizeof(params->temperature));
    memset(params->reference_moisture, 0, sizeof(params->reference_moisture));
}
