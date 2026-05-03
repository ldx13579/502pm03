#ifndef TDMA_PROTOCOL_H
#define TDMA_PROTOCOL_H

#include <stdint.h>
#include "config.h"
#include "types.h"

void TDMA_Init(uint8_t node_id);
uint8_t TDMA_GetCurrentSlot(void);
uint8_t TDMA_GetMySlot(void);
void TDMA_WaitForMySlot(void);
uint8_t TDMA_IsMySlot(void);
void TDMA_UpdateSlotCounter(void);
uint32_t TDMA_GetCycleStartTime(void);

#endif
