#ifndef STM8L_ADC_H
#define STM8L_ADC_H

#include <stdint.h>
#include "config.h"
#include "types.h"

void ADC_Init(void);
uint16_t ADC_ReadChannel(uint8_t channel);
float ADC_ConvertToVoltage(uint16_t adc_value);
float ADC_ReadMoisture(uint8_t depth);
float ADC_ReadTemperature(void);
void ADC_EnterLowPower(void);
void ADC_WakeUp(void);

#endif
