#ifndef LORA_MODULE_H
#define LORA_MODULE_H

#include <stdint.h>
#include "config.h"
#include "types.h"

void LoRa_Init(void);
void LoRa_SetFrequency(float frequency);
void LoRa_SetPower(uint8_t power);
void LoRa_SendPacket(LoRaPacket* packet);
uint8_t LoRa_ReceivePacket(LoRaPacket* packet, uint32_t timeout);
void LoRa_EnterSleepMode(void);
void LoRa_WakeUp(void);
uint8_t LoRa_IsDataAvailable(void);
uint16_t LoRa_CalculateCRC(uint8_t* data, uint8_t length);

#endif
