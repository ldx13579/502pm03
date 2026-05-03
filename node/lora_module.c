#include "lora_module.h"
#include <stm8l15x.h>
#include <string.h>

static const uint16_t CRC16_TABLE[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE
};

void LoRa_Init(void) {
    CLK_PeripheralClockConfig(CLK_Peripheral_SPI1, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOA, ENABLE);
    CLK_PeripheralClockConfig(CLK_Peripheral_GPIOB, ENABLE);
    
    GPIO_Init(GPIOA, GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7, GPIO_Mode_Out_PP_High_Fast);
    GPIO_Init(GPIOB, GPIO_Pin_0, GPIO_Mode_Out_PP_High_Fast);
    GPIO_Init(GPIOB, GPIO_Pin_1, GPIO_Mode_In_PU_No_IT);
    
    SPI_DeInit(SPI1);
    SPI_Init(SPI1, SPI_FirstBit_MSB, SPI_BaudRatePrescaler_2, SPI_Mode_Master,
             SPI_CPOL_Low, SPI_CPHA_1Edge, SPI_Direction_2Lines_FullDuplex,
             SPI_NSS_Soft, 0x07);
    SPI_Cmd(SPI1, ENABLE);
    
    GPIO_ResetBits(GPIOB, GPIO_Pin_0);
    delay_ms(10);
    GPIO_SetBits(GPIOB, GPIO_Pin_0);
    delay_ms(100);
    
    LoRa_SetFrequency(LORA_FREQUENCY);
    LoRa_SetPower(17);
}

void LoRa_SetFrequency(float frequency) {
    uint32_t freq = (uint32_t)(frequency * 1000000.0f / 32.0f);
    uint8_t reg = 0x06;
    
    GPIO_ResetBits(GPIOB, GPIO_Pin_0);
    SPI_SendData(SPI1, reg | 0x80);
    SPI_SendData(SPI1, (freq >> 16) & 0xFF);
    SPI_SendData(SPI1, (freq >> 8) & 0xFF);
    SPI_SendData(SPI1, freq & 0xFF);
    GPIO_SetBits(GPIOB, GPIO_Pin_0);
}

void LoRa_SetPower(uint8_t power) {
    if (power > 20) power = 20;
    uint8_t pa_config = 0x80 | (power - 2);
    
    GPIO_ResetBits(GPIOB, GPIO_Pin_0);
    SPI_SendData(SPI1, 0x09 | 0x80);
    SPI_SendData(SPI1, pa_config);
    GPIO_SetBits(GPIOB, GPIO_Pin_0);
}

void LoRa_SendPacket(LoRaPacket* packet) {
    packet->crc = LoRa_CalculateCRC((uint8_t*)packet, sizeof(LoRaPacket) - 2);
    
    GPIO_ResetBits(GPIOB, GPIO_Pin_0);
    SPI_SendData(SPI1, 0x00 | 0x80);
    for (uint8_t i = 0; i < sizeof(LoRaPacket); i++) {
        SPI_SendData(SPI1, ((uint8_t*)packet)[i]);
        while (SPI_GetFlagStatus(SPI1, SPI_FLAG_BSY) == SET);
    }
    GPIO_SetBits(GPIOB, GPIO_Pin_0);
    
    delay_ms(50);
}

uint8_t LoRa_ReceivePacket(LoRaPacket* packet, uint32_t timeout) {
    uint32_t start_time = TIM2_GetCounter();
    
    while ((TIM2_GetCounter() - start_time) < timeout) {
        if (LoRa_IsDataAvailable()) {
            GPIO_ResetBits(GPIOB, GPIO_Pin_0);
            SPI_SendData(SPI1, 0x00);
            for (uint8_t i = 0; i < sizeof(LoRaPacket); i++) {
                SPI_SendData(SPI1, 0x00);
                while (SPI_GetFlagStatus(SPI1, SPI_FLAG_BSY) == SET);
                ((uint8_t*)packet)[i] = SPI_ReceiveData(SPI1);
            }
            GPIO_SetBits(GPIOB, GPIO_Pin_0);
            
            if (packet->preamble == SYNC_PREAMBLE || packet->preamble == DATA_PREAMBLE) {
                uint16_t calculated_crc = LoRa_CalculateCRC((uint8_t*)packet, sizeof(LoRaPacket) - 2);
                if (calculated_crc == packet->crc) {
                    return 1;
                }
            }
        }
        wfi();
    }
    return 0;
}

void LoRa_EnterSleepMode(void) {
    GPIO_ResetBits(GPIOB, GPIO_Pin_0);
    SPI_SendData(SPI1, 0x01 | 0x80);
    SPI_SendData(SPI1, 0x00);
    GPIO_SetBits(GPIOB, GPIO_Pin_0);
}

void LoRa_WakeUp(void) {
    GPIO_ResetBits(GPIOB, GPIO_Pin_0);
    SPI_SendData(SPI1, 0x01 | 0x80);
    SPI_SendData(SPI1, 0x01);
    GPIO_SetBits(GPIOB, GPIO_Pin_0);
    delay_ms(10);
}

uint8_t LoRa_IsDataAvailable(void) {
    return GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_1);
}

uint16_t LoRa_CalculateCRC(uint8_t* data, uint8_t length) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < length; i++) {
        crc = (crc << 8) ^ CRC16_TABLE[((crc >> 8) ^ data[i]) & 0xFF];
    }
    return crc;
}
