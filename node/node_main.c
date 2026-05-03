#include <stm8l15x.h>
#include "config.h"
#include "types.h"
#include "stm8l_adc.h"
#include "tdma_protocol.h"
#include "lora_module.h"
#include "adaptive_sampling.h"

#define NODE_ID 1

static void SystemClock_Config(void);
static void GPIO_Config(void);
static void delay_ms(uint32_t ms);
static void PrepareDataPacket(LoRaPacket* packet, float m10, float m30, float m50, float temp);
static uint32_t GetTimestampMs(void);
static void PrintSamplingStatus(void);
static void EnterStopModeAfterSampling(void);

static volatile uint32_t system_tick = 0;

void main(void) {
    SystemClock_Config();
    GPIO_Config();
    ADC_Init();
    TDMA_Init(NODE_ID);
    LoRa_Init();
    AdaptiveSampling_Init();
    
    while (1) {
        TDMA_WaitForMySlot();
        
        if (!TDMA_IsTransmissionAllowed()) {
            continue;
        }
        
        ADC_WakeUp();
        float moisture_10cm = ADC_ReadMoisture(DEPTH_10CM);
        float moisture_30cm = ADC_ReadMoisture(DEPTH_30CM);
        float moisture_50cm = ADC_ReadMoisture(DEPTH_50CM);
        float temperature = ADC_ReadTemperature();
        ADC_EnterLowPower();
        
        uint32_t timestamp = GetTimestampMs();
        AdaptiveSampling_AddSample(moisture_10cm, moisture_30cm, moisture_50cm, timestamp);
        
        PrintSamplingStatus();
        
        LoRaPacket packet;
        PrepareDataPacket(&packet, moisture_10cm, moisture_30cm, moisture_50cm, temperature);
        
        LoRa_WakeUp();
        LoRa_SendPacket(&packet);
        LoRa_EnterSleepMode();
        
        EnterStopModeAfterSampling();
    }
}

static void SystemClock_Config(void) {
    CLK_SYSCLKDivConfig(CLK_SYSCLKDiv_1);
    CLK_PeripheralClockConfig(CLK_Peripheral_TIM2, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_RTC, ENABLE);
    
    TIM2_DeInit();
    TIM2_TimeBaseInit(TIM2_Prescaler_1, TIM2_CounterMode_Up, 16000);
    TIM2_ITConfig(TIM2_IT_Update, ENABLE);
    TIM2_Cmd(ENABLE);
    enableInterrupts();
}

static void GPIO_Config(void) {
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOA, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOB, ENABLE);
    
    GPIO_Init(GPIOA, GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7, GPIO_Mode_Out_PP_High_Fast);
    GPIO_Init(GPIOB, GPIO_Pin_0, GPIO_Mode_Out_PP_High_Fast);
    GPIO_Init(GPIOB, GPIO_Pin_1, GPIO_Mode_In_PU_No_IT);
}

static void delay_ms(uint32_t ms) {
    uint32_t i, j;
    for (i = 0; i < ms; i++) {
        for (j = 0; j < 16000; j++);
    }
}

static uint32_t GetTimestampMs(void) {
    return system_tick;
}

static void PrintSamplingStatus(void) {
    SamplingRate rate = AdaptiveSampling_GetRate();
    uint32_t interval = AdaptiveSampling_GetCurrentInterval() / 60000;
    float change_rate = AdaptiveSampling_GetAvgChangeRate();
    uint8_t in_ulp = AdaptiveSampling_IsInUltraLowPower();
    uint8_t outlier_count = AdaptiveSampling_GetOutlierCount();
    
    printf("Sampling Status: ");
    switch (rate) {
        case SAMPLING_STABLE:
            printf("STABLE (interval: %u min)", (unsigned int)interval);
            break;
        case SAMPLING_MODERATE:
            printf("MODERATE (interval: %u min)", (unsigned int)interval);
            break;
        case SAMPLING_RAPID:
            printf("RAPID (interval: %u min)", (unsigned int)interval);
            break;
    }
    printf(", Avg Change Rate: %.3f %%/hour, ULP: %s, Outliers: %u\n",
           change_rate, in_ulp ? "Active" : "Inactive", (unsigned int)outlier_count);
}

static volatile uint8_t stop_mode_active = 0;
static volatile uint32_t stop_mode_ticks = 0;
static volatile uint8_t wakeup_reason = 0;

#define WAKEUP_REASON_TIMER 1
#define WAKEUP_REASON_SLOT  2

static void ConfigureStopModeTimer(uint32_t duration_ms) {
    uint16_t prescaler = 0;
    uint16_t reload_value = 0;
    
    if (duration_ms <= 65535) {
        prescaler = TIM2_Prescaler_16;
        reload_value = (uint16_t)(duration_ms * 1000);
    } else if (duration_ms <= 655350) {
        prescaler = TIM2_Prescaler_128;
        reload_value = (uint16_t)(duration_ms * 125);
    } else {
        prescaler = TIM2_Prescaler_1024;
        uint32_t ticks = duration_ms / 64;
        if (ticks > 65535) ticks = 65535;
        reload_value = (uint16_t)ticks;
    }
    
    TIM2_ITConfig(TIM2_IT_Update, DISABLE);
    TIM2_Cmd(DISABLE);
    
    TIM2_TimeBaseInit(prescaler, TIM2_CounterMode_Up, reload_value);
    
    TIM2_ClearITPendingBit(TIM2_IT_Update);
    TIM2_ITConfig(TIM2_IT_Update, ENABLE);
    
    TIM2_SelectInputTrigger(TIM2_TRGSelection_TIM5);
    TIM2_UpdateRequestConfig(TIM2_UpdateSource_Global);
}

static void ReinitializePeripheralsAfterWakeup(void) {
    CLK_SYSCLKDivConfig(CLK_SYSCLKDiv_1);
    
    PWR_UltraLowPowerCmd(DISABLE);
    PWR_PVDCmd(ENABLE);
    PWR_FastWakeUpCmd(DISABLE);
    
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOA, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOB, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, ENABLE);
    
    GPIO_Init(GPIOA, GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7, GPIO_Mode_Out_PP_High_Fast);
    GPIO_Init(GPIOB, GPIO_Pin_0, GPIO_Mode_Out_PP_High_Fast);
    GPIO_Init(GPIOB, GPIO_Pin_1, GPIO_Mode_In_PU_No_IT);
    
    ADC_DeInit();
    ADC_Init(ADC_ConversionMode_Single);
    ADC_Cmd(ENABLE);
    
    TIM2_DeInit();
    TIM2_TimeBaseInit(TIM2_Prescaler_1, TIM2_CounterMode_Up, 16000);
    TIM2_ITConfig(TIM2_IT_Update, ENABLE);
    TIM2_Cmd(ENABLE);
}

static void EnterStopModeAfterSampling(void) {
    uint32_t current_interval = AdaptiveSampling_GetCurrentInterval();
    uint32_t next_slot_ms = TDMA_SLOT_DURATION * TDMA_SLOT_COUNT;
    uint32_t sleep_duration = (current_interval < next_slot_ms) ? current_interval : next_slot_ms;
    
    printf("Entering stop mode for %u seconds...\n", (unsigned int)(sleep_duration / 1000));
    
    stop_mode_active = 1;
    stop_mode_ticks = sleep_duration;
    wakeup_reason = 0;
    
    AdaptiveSampling_PrepareForStopMode();
    
    ConfigureStopModeTimer(sleep_duration);
    
    ADC_EnterLowPower();
    LoRa_EnterSleepMode();
    
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, DISABLE);
    
    PWR_PVDCmd(DISABLE);
    PWR_UltraLowPowerCmd(ENABLE);
    PWR_FastWakeUpCmd(ENABLE);
    
    SamplingRate rate = AdaptiveSampling_GetRate();
    if (rate == SAMPLING_STABLE) {
        CLK_SYSCLKDivConfig(CLK_SYSCLKDiv_8);
    }
    
    TIM2_Cmd(ENABLE);
    
    enableInterrupts();
    halt();
    
    HandleWakeup();
}

static void HandleWakeup(void) {
    disableInterrupts();
    
    stop_mode_active = 0;
    
    ReinitializePeripheralsAfterWakeup();
    
    if (AdaptiveSampling_IsInUltraLowPower()) {
        AdaptiveSampling_ExitUltraLowPower();
    }
    
    enableInterrupts();
    
    printf("Woke up from stop mode. Reason: %s\n",
           wakeup_reason == WAKEUP_REASON_TIMER ? "Timer" : "Slot");
}

static void PrepareDataPacket(LoRaPacket* packet, float m10, float m30, float m50, float temp) {
    packet->preamble = DATA_PREAMBLE;
    packet->node_id = NODE_ID;
    packet->slot_id = TDMA_GetMySlot();
    packet->moisture_10cm = m10;
    packet->moisture_30cm = m30;
    packet->moisture_50cm = m50;
    packet->temperature = temp;
    packet->cycle_counter = TDMA_GetCycleCounter();
    packet->crc = LoRa_CalculateCRC((uint8_t*)packet, sizeof(LoRaPacket) - 2);
}

INTERRUPT_HANDLER(TIM2_UPD_OVF_TRG_BRK_IRQHandler, 19) {
    if (TIM2_GetITStatus(TIM2_IT_Update) != RESET) {
        TIM2_ClearITPendingBit(TIM2_IT_Update);
        
        if (stop_mode_active) {
            wakeup_reason = WAKEUP_REASON_TIMER;
        } else {
            TDMA_UpdateSlotCounter();
            system_tick++;
            
            if (TDMA_IsMySlot()) {
                wakeup_reason = WAKEUP_REASON_SLOT;
            }
        }
    }
}
