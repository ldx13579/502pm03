#include "stm8l_adc.h"
#include <stm8l15x.h>

static CalibrationParams sensor_calibration[SENSOR_COUNT] = {
    {1.0f, 0.0f, 0.001f},
    {1.0f, 0.0f, 0.001f},
    {1.0f, 0.0f, 0.001f}
};

void ADC_Init(void) {
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, ENABLE);
    ADC_DeInit(ADC1);
    ADC_Init(ADC1, ADC_ConversionMode_Single, ADC_Resolution_12Bit, ADC_Prescaler_2);
    ADC_Cmd(ADC1, ENABLE);
    ADC_TempSensorCmd(ADC1, ENABLE);
    ADC_VrefintCmd(ADC1, ENABLE);
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);
    ADC_ClearFlag(ADC1, ADC_FLAG_EOC);
}

uint16_t ADC_ReadChannel(uint8_t channel) {
    ADC_Channel_TypeDef adc_channel;
    switch (channel) {
        case 0: adc_channel = ADC_Channel_0; break;
        case 1: adc_channel = ADC_Channel_1; break;
        case 2: adc_channel = ADC_Channel_2; break;
        case 3: adc_channel = ADC_Channel_TempSensor; break;
        default: adc_channel = ADC_Channel_0; break;
    }
    ADC_ChannelConfig(ADC1, adc_channel, ADC_SampleTime_16Cycles);
    ADC_SoftwareStartConv(ADC1);
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);
    return ADC_GetConversionValue(ADC1);
}

float ADC_ConvertToVoltage(uint16_t adc_value) {
    float vref = 3.3f;
    return (float)adc_value * vref / (float)ADC_MAX_VALUE;
}

float ADC_ReadMoisture(uint8_t depth) {
    uint16_t adc_value = ADC_ReadChannel(depth);
    float voltage = ADC_ConvertToVoltage(adc_value);
    float moisture = (voltage - 1.0f) * 100.0f;
    if (moisture < 0.0f) moisture = 0.0f;
    if (moisture > 100.0f) moisture = 100.0f;
    return moisture;
}

float ADC_ReadTemperature(void) {
    uint16_t adc_value = ADC_ReadChannel(3);
    float voltage = ADC_ConvertToVoltage(adc_value);
    float temperature = (voltage - 0.76f) / 0.0025f + 25.0f;
    return temperature;
}

void ADC_EnterLowPower(void) {
    ADC_Cmd(ADC1, DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, DISABLE);
}

void ADC_WakeUp(void) {
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, ENABLE);
    ADC_Cmd(ADC1, ENABLE);
}
