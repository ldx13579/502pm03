#ifndef TDMA_PROTOCOL_H
#define TDMA_PROTOCOL_H

#include <stdint.h>
#include "config.h"
#include "types.h"

typedef enum {
    SYNC_STATE_UNSYNCED = 0,
    SYNC_STATE_LISTENING = 1,
    SYNC_STATE_SYNCED = 2,
    SYNC_STATE_MASTER = 3
} SyncState;

void TDMA_Init(uint8_t node_id);
uint8_t TDMA_GetCurrentSlot(void);
uint8_t TDMA_GetMySlot(void);
void TDMA_WaitForMySlot(void);
uint8_t TDMA_IsMySlot(void);
void TDMA_UpdateSlotCounter(void);
uint32_t TDMA_GetCycleStartTime(void);

SyncState TDMA_GetSyncState(void);
void TDMA_ProcessSyncPacket(SyncPacket* packet);
void TDMA_ProcessDataPacketForSync(LoRaPacket* packet);
void TDMA_SendSyncFrame(void);
uint32_t TDMA_GetCycleCounter(void);
void TDMA_AdjustSlotOffset(int32_t offset_ms);
uint8_t TDMA_IsTransmissionAllowed(void);
void TDMA_SetGuardTime(uint16_t ms);

#endif
