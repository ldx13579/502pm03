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
static void EnterUltraLowPowerMode(uint32_t duration_ms);
static void PrepareDataPacket(LoRaPacket* packet, float m10, float m30, float m50, float temp);
static uint32_t GetTimestampMs(void);
static void PrintSamplingStatus(void);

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
        
        uint32_t current_interval = AdaptiveSampling_GetCurrentInterval();
        if (current_interval >= SAMPLING_INTERVAL_MAX) {
            EnterUltraLowPowerMode(current_interval);
        }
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
    printf(", Avg Change Rate: %.3f %%/hour, ULP: %s\n",
           change_rate, in_ulp ? "Active" : "Inactive");
}

static void EnterUltraLowPowerMode(uint32_t duration_ms) {
    if (AdaptiveSampling_IsInUltraLowPower()) {
        return;
    }
    
    ADC_EnterLowPower();
    LoRa_EnterSleepMode();
    
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_TIM2, DISABLE);
    
    PWR_PVDCmd(DISABLE);
    PWR_UltraLowPowerCmd(ENABLE);
    PWR_FastWakeUpCmd(ENABLE);
    
    CLK_SYSCLKDivConfig(CLK_SYSCLKDiv_8);
    
    uint32_t remaining_ms = duration_ms;
    while (remaining_ms > 0 && !TDMA_IsMySlot()) {
        uint32_t sleep_block = 1000;
        if (remaining_ms < sleep_block) {
            sleep_block = remaining_ms;
        }
        
        wfi();
        remaining_ms -= sleep_block;
        system_tick += sleep_block;
    }
    
    CLK_SYSCLKDivConfig(CLK_SYSCLKDiv_1);
    PWR_UltraLowPowerCmd(DISABLE);
    PWR_PVDCmd(ENABLE);
    
    CLK_PeripheralClockConfig(CLK_Peripheral_TIM2, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_ADC1, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOA, ENABLE);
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
        TDMA_UpdateSlotCounter();
        system_tick++;
    }
}
