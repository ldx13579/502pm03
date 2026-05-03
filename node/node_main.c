#include <stm8l15x.h>
#include "config.h"
#include "types.h"
#include "stm8l_adc.h"
#include "tdma_protocol.h"
#include "lora_module.h"

#define NODE_ID 1

static void SystemClock_Config(void);
static void GPIO_Config(void);
static void delay_ms(uint32_t ms);
static void EnterLowPowerMode(void);
static void WakeUpFromLowPower(void);
static void PrepareDataPacket(LoRaPacket* packet, float m10, float m30, float m50, float temp);

void main(void) {
    SystemClock_Config();
    GPIO_Config();
    ADC_Init();
    TDMA_Init(NODE_ID);
    LoRa_Init();
    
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
        
        LoRaPacket packet;
        PrepareDataPacket(&packet, moisture_10cm, moisture_30cm, moisture_50cm, temperature);
        
        LoRa_WakeUp();
        LoRa_SendPacket(&packet);
        LoRa_EnterSleepMode();
        
        EnterLowPowerMode();
    }
}

static void SystemClock_Config(void) {
    CLK_SYSCLKDivConfig(CLK_SYSCLKDiv_1);
    CLK_PeripheralClockConfig(CLK_Peripheral_TIM2, ENABLE);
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

static void EnterLowPowerMode(void) {
    ADC_EnterLowPower();
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOA, DISABLE);
    
    PWR_PVDCmd(DISABLE);
    PWR_UltraLowPowerCmd(ENABLE);
    PWR_FastWakeUpCmd(ENABLE);
    
    while (!TDMA_IsMySlot()) {
        wfi();
    }
}

static void WakeUpFromLowPower(void) {
    PWR_UltraLowPowerCmd(DISABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOA, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, ENABLE);
    ADC_WakeUp();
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
