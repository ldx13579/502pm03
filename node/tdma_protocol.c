#include "tdma_protocol.h"
#include <stm8l15x.h>
#include <string.h>
#include "lora_module.h"

static uint8_t my_node_id = 0;
static uint8_t my_slot_id = 0;
static volatile uint8_t current_slot = 0;
static volatile uint32_t slot_timer = 0;
static volatile uint32_t cycle_start_time = 0;
static volatile uint32_t cycle_counter = 0;
static volatile SyncState sync_state = SYNC_STATE_UNSYNCED;
static uint16_t guard_time = TDMA_GUARD_TIME;
static volatile int32_t slot_offset = 0;
static uint32_t last_sync_cycle = 0;

void TDMA_Init(uint8_t node_id) {
    my_node_id = node_id;
    my_slot_id = node_id % TDMA_SLOT_COUNT;
    current_slot = 0;
    slot_timer = 0;
    cycle_counter = 0;
    sync_state = SYNC_STATE_LISTENING;
    slot_offset = 0;
    last_sync_cycle = 0;
    
    CLK_PeripheralClockConfig(CLK_Peripheral_TIM2, ENABLE);
    TIM2_DeInit();
    TIM2_TimeBaseInit(TIM2_Prescaler_1, TIM2_CounterMode_Up, 16000);
    TIM2_ITConfig(TIM2_IT_Update, ENABLE);
    TIM2_Cmd(ENABLE);
    enableInterrupts();
}

uint8_t TDMA_GetCurrentSlot(void) {
    return current_slot;
}

uint8_t TDMA_GetMySlot(void) {
    return my_slot_id;
}

void TDMA_WaitForMySlot(void) {
    if (sync_state == SYNC_STATE_UNSYNCED) {
        sync_state = SYNC_STATE_LISTENING;
    }
    
    while (!TDMA_IsMySlot() || !TDMA_IsTransmissionAllowed()) {
        if (sync_state == SYNC_STATE_LISTENING) {
            LoRaPacket packet;
            SyncPacket sync_pkt;
            
            if (LoRa_IsDataAvailable()) {
                if (LoRa_ReceivePacket(&packet, 100)) {
                    if (packet.preamble == SYNC_PREAMBLE) {
                        memcpy(&sync_pkt, &packet, sizeof(SyncPacket));
                        TDMA_ProcessSyncPacket(&sync_pkt);
                    } else if (packet.preamble == DATA_PREAMBLE) {
                        TDMA_ProcessDataPacketForSync(&packet);
                    }
                }
            }
        }
        wfi();
    }
}

uint8_t TDMA_IsMySlot(void) {
    if (slot_offset > 0) {
        if (slot_timer < (uint32_t)slot_offset) {
            return 0;
        }
    }
    
    uint8_t effective_slot = current_slot;
    return (effective_slot == my_slot_id);
}

void TDMA_UpdateSlotCounter(void) {
    slot_timer++;
    
    uint32_t effective_slot_duration = TDMA_SLOT_DURATION;
    if (slot_offset < 0) {
        effective_slot_duration += (uint32_t)(-slot_offset);
    }
    
    if (slot_timer >= effective_slot_duration) {
        slot_timer = 0;
        slot_offset = 0;
        current_slot = (current_slot + 1) % TDMA_SLOT_COUNT;
        if (current_slot == 0) {
            cycle_counter++;
            cycle_start_time = TIM2_GetCounter();
            
            if (sync_state == SYNC_STATE_MASTER) {
                TDMA_SendSyncFrame();
            }
            
            if (sync_state == SYNC_STATE_SYNCED && 
                (cycle_counter - last_sync_cycle) > 10) {
                sync_state = SYNC_STATE_LISTENING;
            }
        }
    }
}

uint32_t TDMA_GetCycleStartTime(void) {
    return cycle_start_time;
}

SyncState TDMA_GetSyncState(void) {
    return sync_state;
}

void TDMA_ProcessSyncPacket(SyncPacket* packet) {
    if (packet == NULL || packet->preamble != SYNC_PREAMBLE) {
        return;
    }
    
    uint16_t calculated_crc = LoRa_CalculateCRC((uint8_t*)packet, sizeof(SyncPacket) - 2);
    if (calculated_crc != packet->crc) {
        return;
    }
    
    int32_t received_slot = packet->source_slot;
    int32_t time_diff = (int32_t)slot_timer - (TDMA_SLOT_DURATION / 2);
    
    if (time_diff > (int32_t)guard_time || time_diff < -(int32_t)guard_time) {
        slot_offset = -time_diff;
    }
    
    current_slot = (received_slot + 1) % TDMA_SLOT_COUNT;
    if (current_slot == 0) {
        cycle_counter = packet->cycle_counter + 1;
    } else {
        cycle_counter = packet->cycle_counter;
    }
    
    sync_state = SYNC_STATE_SYNCED;
    last_sync_cycle = cycle_counter;
}

void TDMA_ProcessDataPacketForSync(LoRaPacket* packet) {
    if (packet == NULL || packet->preamble != DATA_PREAMBLE) {
        return;
    }
    
    int32_t received_slot = packet->slot_id;
    int32_t expected_slot = (received_slot + 1) % TDMA_SLOT_COUNT;
    int32_t time_diff = (int32_t)slot_timer - (TDMA_SLOT_DURATION / 2);
    
    if (current_slot != expected_slot) {
        current_slot = expected_slot;
        if (time_diff > (int32_t)guard_time || time_diff < -(int32_t)guard_time) {
            slot_offset = -time_diff;
        }
    }
    
    if (sync_state != SYNC_STATE_SYNCED) {
        sync_state = SYNC_STATE_SYNCED;
        last_sync_cycle = cycle_counter;
    }
}

void TDMA_SendSyncFrame(void) {
    SyncPacket sync_pkt;
    sync_pkt.preamble = SYNC_PREAMBLE;
    sync_pkt.sync_type = 0;
    sync_pkt.source_slot = my_slot_id;
    sync_pkt.cycle_counter = cycle_counter;
    sync_pkt.crc = LoRa_CalculateCRC((uint8_t*)&sync_pkt, sizeof(SyncPacket) - 2);
    
    LoRaPacket lora_pkt;
    memcpy(&lora_pkt, &sync_pkt, sizeof(SyncPacket));
    LoRa_SendPacket(&lora_pkt);
}

uint32_t TDMA_GetCycleCounter(void) {
    return cycle_counter;
}

void TDMA_AdjustSlotOffset(int32_t offset_ms) {
    slot_offset = offset_ms;
}

uint8_t TDMA_IsTransmissionAllowed(void) {
    if (slot_timer < guard_time) {
        return 0;
    }
    if (slot_timer > (TDMA_SLOT_DURATION - guard_time)) {
        return 0;
    }
    return 1;
}

void TDMA_SetGuardTime(uint16_t ms) {
    guard_time = ms;
}

INTERRUPT_HANDLER(TIM2_UPD_OVF_TRG_BRK_IRQHandler, 19) {
    if (TIM2_GetITStatus(TIM2_IT_Update) != RESET) {
        TIM2_ClearITPendingBit(TIM2_IT_Update);
        TDMA_UpdateSlotCounter();
    }
}
