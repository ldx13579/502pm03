#ifndef TEMPERATURE_COMPENSATION_H
#define TEMPERATURE_COMPENSATION_H

#include <stdint.h>
#include "config.h"
#include "types.h"

void TempComp_Init(void);
void TempComp_SetCalibrationParams(uint8_t sensor_index, CalibrationParams* params);
float TempComp_ApplyCompensation(float raw_moisture, float temperature, uint8_t sensor_index);
void TempComp_PerformCalibration(float raw_values[], float reference_values[], float temperatures[], uint8_t count, uint8_t sensor_index);
CalibrationParams* TempComp_GetCalibrationParams(uint8_t sensor_index);

void TempComp_StartDynamicCalibration(void);
void TempComp_StopDynamicCalibration(void);
uint8_t TempComp_AddCalibrationSample(float raw_moisture, float temperature, uint8_t sensor_index);
void TempComp_AddToHistory(float raw_value, float temp_value, float ref_value, uint8_t sensor_index);
uint8_t TempComp_IsConstantTemperature(float current_temp);
void TempComp_UpdateCoefficients(uint8_t sensor_index);
void TempComp_UpdateAllFromLongTermMean(void);
uint8_t TempComp_GetSampleCount(uint8_t sensor_index);
uint8_t TempComp_GetHistoryCount(uint8_t sensor_index);
void TempComp_ResetSamples(uint8_t sensor_index);
void TempComp_ResetHistory(uint8_t sensor_index);
float TempComp_GetLongTermMeanTemp(uint8_t sensor_index);
float TempComp_GetLongTermMeanReading(uint8_t sensor_index);

#endif
