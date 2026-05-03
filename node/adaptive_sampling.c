#include "adaptive_sampling.h"
#include <string.h>
#include <math.h>
#include <stm8l15x.h>

static AdaptiveSamplingState sampling_state;
static uint8_t ultra_low_power_mode = 0;

void AdaptiveSampling_Init(void) {
    memset(&sampling_state, 0, sizeof(AdaptiveSamplingState));
    
    sampling_state.current_interval = SAMPLING_INTERVAL_DEFAULT;
    sampling_state.sampling_rate = SAMPLING_MODERATE;
    sampling_state.consecutive_stable_count = 0;
    sampling_state.consecutive_rapid_count = 0;
    sampling_state.history_index = 0;
    sampling_state.history_count = 0;
    
    ultra_low_power_mode = 0;
}

void AdaptiveSampling_AddSample(float moisture_10cm, float moisture_30cm, float moisture_50cm, uint32_t timestamp) {
    uint8_t idx = sampling_state.history_index;
    
    sampling_state.history[idx].moisture[DEPTH_10CM] = moisture_10cm;
    sampling_state.history[idx].moisture[DEPTH_30CM] = moisture_30cm;
    sampling_state.history[idx].moisture[DEPTH_50CM] = moisture_50cm;
    sampling_state.history[idx].timestamp = timestamp;
    sampling_state.history[idx].interval_ms = sampling_state.current_interval;
    
    sampling_state.history_index = (sampling_state.history_index + 1) % MOISTURE_HISTORY_SIZE;
    
    if (sampling_state.history_count < MOISTURE_HISTORY_SIZE) {
        sampling_state.history_count++;
    }
    
    AdaptiveSampling_UpdateChangeRate();
    
    uint32_t new_interval = AdaptiveSampling_CalculateInterval();
    
    if (new_interval != sampling_state.current_interval) {
        sampling_state.current_interval = new_interval;
    }
}

void AdaptiveSampling_UpdateChangeRate(void) {
    if (sampling_state.history_count < 10) {
        sampling_state.change_rate_10cm = 0.0f;
        sampling_state.change_rate_30cm = 0.0f;
        sampling_state.change_rate_50cm = 0.0f;
        sampling_state.avg_change_rate = 0.0f;
        return;
    }
    
    uint8_t count = sampling_state.history_count;
    if (count > 24) count = 24;
    
    float values_10[24], values_30[24], values_50[24];
    float time_hours[24];
    
    uint8_t start_idx;
    if (sampling_state.history_index >= count) {
        start_idx = sampling_state.history_index - count;
    } else {
        start_idx = MOISTURE_HISTORY_SIZE - (count - sampling_state.history_index);
    }
    
    uint32_t first_timestamp = 0;
    for (uint8_t i = 0; i < count; i++) {
        uint8_t idx = (start_idx + i) % MOISTURE_HISTORY_SIZE;
        
        values_10[i] = sampling_state.history[idx].moisture[DEPTH_10CM];
        values_30[i] = sampling_state.history[idx].moisture[DEPTH_30CM];
        values_50[i] = sampling_state.history[idx].moisture[DEPTH_50CM];
        
        if (i == 0) {
            first_timestamp = sampling_state.history[idx].timestamp;
            time_hours[i] = 0.0f;
        } else {
            uint32_t diff_ms = sampling_state.history[idx].timestamp - first_timestamp;
            time_hours[i] = (float)diff_ms / (1000.0f * 3600.0f);
        }
    }
    
    sampling_state.change_rate_10cm = AdaptiveSampling_CalculateLinearRegression(time_hours, values_10, count);
    sampling_state.change_rate_30cm = AdaptiveSampling_CalculateLinearRegression(time_hours, values_30, count);
    sampling_state.change_rate_50cm = AdaptiveSampling_CalculateLinearRegression(time_hours, values_50, count);
    
    sampling_state.avg_change_rate = (fabs(sampling_state.change_rate_10cm) +
                                      fabs(sampling_state.change_rate_30cm) +
                                      fabs(sampling_state.change_rate_50cm)) / 3.0f;
}

float AdaptiveSampling_CalculateLinearRegression(float* x, float* y, uint8_t count) {
    if (count < 2) return 0.0f;
    
    float sum_x = 0.0f, sum_y = 0.0f, sum_xy = 0.0f, sum_x2 = 0.0f;
    
    for (uint8_t i = 0; i < count; i++) {
        sum_x += x[i];
        sum_y += y[i];
        sum_xy += x[i] * y[i];
        sum_x2 += x[i] * x[i];
    }
    
    float denominator = count * sum_x2 - sum_x * sum_x;
    
    if (fabs(denominator) < 0.0001f) {
        return 0.0f;
    }
    
    float slope = (count * sum_xy - sum_x * sum_y) / denominator;
    
    return slope;
}

float AdaptiveSampling_CalculateSlope(float* values, uint8_t count, uint32_t interval_ms) {
    if (count < 2) return 0.0f;
    
    float interval_hours = (float)interval_ms / (1000.0f * 3600.0f);
    
    float total_change = values[count - 1] - values[0];
    float total_time = interval_hours * (count - 1);
    
    if (fabs(total_time) < 0.001f) {
        return 0.0f;
    }
    
    return total_change / total_time;
}

uint8_t AdaptiveSampling_DetectTrend(float change_rate) {
    float abs_rate = fabs(change_rate);
    
    if (abs_rate < MOISTURE_CHANGE_THRESHOLD_LOW) {
        return SAMPLING_STABLE;
    } else if (abs_rate < MOISTURE_CHANGE_THRESHOLD_HIGH) {
        return SAMPLING_MODERATE;
    } else {
        return SAMPLING_RAPID;
    }
}

uint32_t AdaptiveSampling_CalculateInterval(void) {
    uint8_t trend = AdaptiveSampling_DetectTrend(sampling_state.avg_change_rate);
    uint32_t new_interval = sampling_state.current_interval;
    
    switch (trend) {
        case SAMPLING_STABLE:
            sampling_state.consecutive_stable_count++;
            sampling_state.consecutive_rapid_count = 0;
            
            if (sampling_state.consecutive_stable_count >= 3) {
                new_interval = SAMPLING_INTERVAL_MAX;
                sampling_state.sampling_rate = SAMPLING_STABLE;
            }
            break;
            
        case SAMPLING_MODERATE:
            sampling_state.consecutive_stable_count = 0;
            sampling_state.consecutive_rapid_count = 0;
            
            new_interval = SAMPLING_INTERVAL_DEFAULT;
            sampling_state.sampling_rate = SAMPLING_MODERATE;
            break;
            
        case SAMPLING_RAPID:
            sampling_state.consecutive_stable_count = 0;
            sampling_state.consecutive_rapid_count++;
            
            if (sampling_state.consecutive_rapid_count >= 2) {
                new_interval = SAMPLING_INTERVAL_MIN;
                sampling_state.sampling_rate = SAMPLING_RAPID;
            }
            break;
    }
    
    if (sampling_state.consecutive_stable_count > 6) {
        AdaptiveSampling_EnterUltraLowPower();
    }
    
    return new_interval;
}

SamplingRate AdaptiveSampling_GetRate(void) {
    return sampling_state.sampling_rate;
}

uint32_t AdaptiveSampling_GetCurrentInterval(void) {
    return sampling_state.current_interval;
}

float AdaptiveSampling_GetAvgChangeRate(void) {
    return sampling_state.avg_change_rate;
}

uint8_t AdaptiveSampling_ShouldWakeUp(uint32_t current_time) {
    if (current_time >= sampling_state.next_wakeup_time) {
        return 1;
    }
    return 0;
}

void AdaptiveSampling_SetNextWakeup(uint32_t current_time) {
    sampling_state.next_wakeup_time = current_time + sampling_state.current_interval;
}

void AdaptiveSampling_EnterUltraLowPower(void) {
    if (ultra_low_power_mode) return;
    
    ultra_low_power_mode = 1;
    
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOA, DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOB, DISABLE);
    
    PWR_PVDCmd(DISABLE);
    PWR_UltraLowPowerCmd(ENABLE);
    PWR_FastWakeUpCmd(ENABLE);
    
    CLK_SYSCLKDivConfig(CLK_SYSCLKDiv_8);
    
    if (ultra_low_power_mode) {
        sampling_state.current_interval = SAMPLING_INTERVAL_MAX;
    }
}

void AdaptiveSampling_ExitUltraLowPower(void) {
    if (!ultra_low_power_mode) return;
    
    ultra_low_power_mode = 0;
    
    CLK_SYSCLKDivConfig(CLK_SYSCLKDiv_1);
    
    PWR_UltraLowPowerCmd(DISABLE);
    PWR_PVDCmd(ENABLE);
    
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOA, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOB, ENABLE);
    
    sampling_state.consecutive_stable_count = 0;
}

uint8_t AdaptiveSampling_IsInUltraLowPower(void) {
    return ultra_low_power_mode;
}
