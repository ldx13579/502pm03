#include "temperature_compensation.h"
#include <string.h>
#include <math.h>

static CalibrationParams sensor_calibration[SENSOR_COUNT];

void TempComp_Init(void) {
    memset(sensor_calibration, 0, sizeof(sensor_calibration));
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        sensor_calibration[i].slope = 1.0f;
        sensor_calibration[i].intercept = 0.0f;
        sensor_calibration[i].temp_coefficient = 0.001f;
    }
}

void TempComp_SetCalibrationParams(uint8_t sensor_index, CalibrationParams* params) {
    if (sensor_index < SENSOR_COUNT && params != NULL) {
        memcpy(&sensor_calibration[sensor_index], params, sizeof(CalibrationParams));
    }
}

float TempComp_ApplyCompensation(float raw_moisture, float temperature, uint8_t sensor_index) {
    if (sensor_index >= SENSOR_COUNT) {
        return raw_moisture;
    }
    
    CalibrationParams* params = &sensor_calibration[sensor_index];
    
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
    float avg_temp = 0.0f;
    
    for (uint8_t i = 0; i < count; i++) {
        sum_x += raw_values[i];
        sum_y += reference_values[i];
        sum_xy += raw_values[i] * reference_values[i];
        sum_x2 += raw_values[i] * raw_values[i];
        sum_temp += temperatures[i];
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
    
    if (fabs(sum_temp) > 0.0001f) {
        sensor_calibration[sensor_index].temp_coefficient = sum_temp_residual / (sum_temp - count * avg_temp * avg_temp);
    } else {
        sensor_calibration[sensor_index].temp_coefficient = 0.001f;
    }
}

CalibrationParams* TempComp_GetCalibrationParams(uint8_t sensor_index) {
    if (sensor_index < SENSOR_COUNT) {
        return &sensor_calibration[sensor_index];
    }
    return NULL;
}
