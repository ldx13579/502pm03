#include "temperature_compensation.h"
#include <string.h>
#include <math.h>

static CalibrationParams sensor_calibration[SENSOR_COUNT];
static uint8_t dynamic_calibration_active = 0;
static float temperature_history[CALIBRATION_SAMPLES];
static uint8_t temp_history_index = 0;
static uint8_t temp_history_count = 0;

void TempComp_Init(void) {
    memset(sensor_calibration, 0, sizeof(sensor_calibration));
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        sensor_calibration[i].slope = 1.0f;
        sensor_calibration[i].intercept = 0.0f;
        sensor_calibration[i].temp_coefficient = 0.001f;
        sensor_calibration[i].last_temp = 25.0f;
        
        sensor_calibration[i].history_index = 0;
        sensor_calibration[i].history_count = 0;
        memset(sensor_calibration[i].raw_history, 0, sizeof(sensor_calibration[i].raw_history));
        memset(sensor_calibration[i].temp_history, 0, sizeof(sensor_calibration[i].temp_history));
        memset(sensor_calibration[i].ref_history, 0, sizeof(sensor_calibration[i].ref_history));
        
        sensor_calibration[i].sample_count = 0;
        sensor_calibration[i].temp_sum = 0.0f;
        memset(sensor_calibration[i].reading_sum, 0, sizeof(sensor_calibration[i].reading_sum));
        
        sensor_calibration[i].long_term_mean_temp = 25.0f;
        sensor_calibration[i].long_term_mean_reading = 50.0f;
        sensor_calibration[i].long_term_sample_count = 0;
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
        temp_history_index = (temp_history_index + 1) % CALIBRATION_SAMPLES;
        if (temp_history_count < CALIBRATION_SAMPLES) {
            temp_history_count++;
        }
        
        TempComp_AddToHistory(raw_moisture, temperature, raw_moisture, sensor_index);
    }
    
    float temp_correction = params->temp_coefficient * (temperature - 25.0f);
    float compensated = params->slope * raw_moisture + params->intercept - temp_correction;
    
    if (compensated < 0.0f) compensated = 0.0f;
    if (compensated > 100.0f) compensated = 100.0f;
    
    return compensated;
}

void TempComp_PerformCalibration(float raw_values[], float reference_values[], float temperatures[], uint8_t count, uint8_t sensor_index) {
    if (count < 2 || sensor_index >= SENSOR_COUNT) {
        return;
    }
    
    float sum_x = 0.0f, sum_y = 0.0f, sum_xy = 0.0f, sum_x2 = 0.0f;
    float sum_temp = 0.0f, sum_temp_residual = 0.0f;
    float sum_temp_x = 0.0f, sum_temp_y = 0.0f;
    float avg_temp = 0.0f;
    
    for (uint8_t i = 0; i < count; i++) {
        sum_x += raw_values[i];
        sum_y += reference_values[i];
        sum_xy += raw_values[i] * reference_values[i];
        sum_x2 += raw_values[i] * raw_values[i];
        sum_temp += temperatures[i];
        sum_temp_x += temperatures[i] * raw_values[i];
        sum_temp_y += temperatures[i] * reference_values[i];
    }
    
    avg_temp = sum_temp / count;
    
    float slope_numerator = count * sum_xy - sum_x * sum_y;
    float slope_denominator = count * sum_x2 - sum_x * sum_x;
    
    if (fabs(slope_denominator) > 0.0001f) {
        sensor_calibration[sensor_index].slope = slope_numerator / slope_denominator;
    } else {
        sensor_calibration[sensor_index].slope = 1.0f;
    }
    
    sensor_calibration[sensor_index].intercept = (sum_y - sensor_calibration[sensor_index].slope * sum_x) / count;
    
    for (uint8_t i = 0; i < count; i++) {
        float predicted = sensor_calibration[sensor_index].slope * raw_values[i] + sensor_calibration[sensor_index].intercept;
        float residual = reference_values[i] - predicted;
        float temp_diff = temperatures[i] - avg_temp;
        sum_temp_residual += residual * temp_diff;
    }
    
    float temp_variance = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        float diff = temperatures[i] - avg_temp;
        temp_variance += diff * diff;
    }
    
    if (fabs(temp_variance) > 0.0001f) {
        sensor_calibration[sensor_index].temp_coefficient = sum_temp_residual / temp_variance;
    } else {
        sensor_calibration[sensor_index].temp_coefficient = 0.001f;
    }
    
    if (fabs(sensor_calibration[sensor_index].temp_coefficient) > 0.1f) {
        sensor_calibration[sensor_index].temp_coefficient = 0.001f;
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
        sensor_calibration[i].history_index = 0;
        sensor_calibration[i].history_count = 0;
        sensor_calibration[i].sample_count = 0;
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
    
    if (params->sample_count >= CALIBRATION_SAMPLES) {
        return 0;
    }
    
    params->temp_sum += temperature;
    params->reading_sum[sensor_index] += raw_moisture;
    params->sample_count++;
    
    if (params->sample_count >= TEMP_COMP_MIN_SAMPLES) {
        return 1;
    }
    return 0;
}

void TempComp_AddToHistory(float raw_value, float temp_value, float ref_value, uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    
    params->raw_history[params->history_index] = raw_value;
    params->temp_history[params->history_index] = temp_value;
    params->ref_history[params->history_index] = ref_value;
    
    params->history_index = (params->history_index + 1) % CALIBRATION_HISTORY_SIZE;
    
    if (params->history_count < CALIBRATION_HISTORY_SIZE) {
        params->history_count++;
    }
    
    float alpha = 0.01f;
    params->long_term_mean_temp = params->long_term_mean_temp * (1.0f - alpha) + temp_value * alpha;
    params->long_term_mean_reading = params->long_term_mean_reading * (1.0f - alpha) + raw_value * alpha;
    params->long_term_sample_count++;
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
        return 1;
    }
    
    return 0;
}

void TempComp_UpdateCoefficients(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    
    if (params->history_count < TEMP_COMP_MIN_SAMPLES) {
        return;
    }
    
    if (!TempComp_IsConstantTemperature(params->last_temp)) {
        return;
    }
    
    float sum_x = 0.0f, sum_y = 0.0f, sum_xy = 0.0f, sum_x2 = 0.0f;
    float sum_temp = 0.0f, sum_temp_residual = 0.0f;
    float avg_temp = 0.0f;
    
    uint8_t valid_count = 0;
    for (uint8_t i = 0; i < params->history_count; i++) {
        if (params->raw_history[i] > 0.0f) {
            sum_x += params->raw_history[i];
            sum_y += params->ref_history[i];
            sum_xy += params->raw_history[i] * params->ref_history[i];
            sum_x2 += params->raw_history[i] * params->raw_history[i];
            sum_temp += params->temp_history[i];
            valid_count++;
        }
    }
    
    if (valid_count < TEMP_COMP_MIN_SAMPLES) {
        return;
    }
    
    avg_temp = sum_temp / valid_count;
    
    float slope_numerator = valid_count * sum_xy - sum_x * sum_y;
    float slope_denominator = valid_count * sum_x2 - sum_x * sum_x;
    
    float new_slope, new_intercept, new_temp_coeff;
    
    if (fabs(slope_denominator) > 0.0001f) {
        new_slope = slope_numerator / slope_denominator;
    } else {
        new_slope = params->slope;
    }
    
    new_intercept = (sum_y - new_slope * sum_x) / valid_count;
    
    for (uint8_t i = 0; i < params->history_count; i++) {
        if (params->raw_history[i] > 0.0f) {
            float predicted = new_slope * params->raw_history[i] + new_intercept;
            float residual = params->ref_history[i] - predicted;
            float temp_diff = params->temp_history[i] - avg_temp;
            sum_temp_residual += residual * temp_diff;
        }
    }
    
    float temp_variance = 0.0f;
    for (uint8_t i = 0; i < params->history_count; i++) {
        if (params->raw_history[i] > 0.0f) {
            float diff = params->temp_history[i] - avg_temp;
            temp_variance += diff * diff;
        }
    }
    
    if (fabs(temp_variance) > 0.0001f) {
        new_temp_coeff = sum_temp_residual / temp_variance;
    } else {
        new_temp_coeff = params->temp_coefficient;
    }
    
    if (fabs(new_temp_coeff) > 0.1f) {
        new_temp_coeff = params->temp_coefficient;
    }
    
    if (new_slope < 0.5f || new_slope > 2.0f) {
        new_slope = params->slope;
    }
    
    if (fabs(new_intercept) > 20.0f) {
        new_intercept = params->intercept;
    }
    
    float alpha = 0.1f;
    params->slope = params->slope * (1.0f - alpha) + new_slope * alpha;
    params->intercept = params->intercept * (1.0f - alpha) + new_intercept * alpha;
    params->temp_coefficient = params->temp_coefficient * (1.0f - alpha) + new_temp_coeff * alpha;
}

void TempComp_UpdateAllFromLongTermMean(void) {
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        CalibrationParams* params = &sensor_calibration[i];
        
        if (params->long_term_sample_count < 50) {
            continue;
        }
        
        float expected_at_25 = params->slope * params->long_term_mean_reading + params->intercept;
        
        float temp_diff = params->long_term_mean_temp - 25.0f;
        if (fabs(temp_diff) > 1.0f) {
            float predicted_temp_coeff = (50.0f - expected_at_25) / (temp_diff * 100.0f);
            
            if (fabs(predicted_temp_coeff) < 0.1f && fabs(predicted_temp_coeff) > 0.0001f) {
                float alpha = 0.05f;
                params->temp_coefficient = params->temp_coefficient * (1.0f - alpha) + predicted_temp_coeff * alpha;
            }
        }
    }
}

uint8_t TempComp_GetSampleCount(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return 0;
    }
    return sensor_calibration[sensor_index].sample_count;
}

uint8_t TempComp_GetHistoryCount(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return 0;
    }
    return sensor_calibration[sensor_index].history_count;
}

void TempComp_ResetSamples(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    params->sample_count = 0;
    params->temp_sum = 0.0f;
    memset(params->reading_sum, 0, sizeof(params->reading_sum));
}

void TempComp_ResetHistory(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    params->history_index = 0;
    params->history_count = 0;
    memset(params->raw_history, 0, sizeof(params->raw_history));
    memset(params->temp_history, 0, sizeof(params->temp_history));
    memset(params->ref_history, 0, sizeof(params->ref_history));
}

float TempComp_GetLongTermMeanTemp(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return 25.0f;
    }
    return sensor_calibration[sensor_index].long_term_mean_temp;
}

float TempComp_GetLongTermMeanReading(uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return 50.0f;
    }
    return sensor_calibration[sensor_index].long_term_mean_reading;
}
