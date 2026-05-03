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

#endif
