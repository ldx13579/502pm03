#include "tdma_protocol.h"
#include <stm8l15x.h>

static uint8_t my_node_id = 0;
static uint8_t my_slot_id = 0;
static volatile uint8_t current_slot = 0;
static volatile uint32_t slot_timer = 0;
static volatile uint32_t cycle_start_time = 0;

void TDMA_Init(uint8_t node_id) {
    my_node_id = node_id;
    my_slot_id = node_id % TDMA_SLOT_COUNT;
    current_slot = 0;
    slot_timer = 0;
    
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
    while (!TDMA_IsMySlot()) {
        wfi();
    }
}

uint8_t TDMA_IsMySlot(void) {
    return (current_slot == my_slot_id);
}

void TDMA_UpdateSlotCounter(void) {
    slot_timer++;
    if (slot_timer >= TDMA_SLOT_DURATION) {
        slot_timer = 0;
        current_slot = (current_slot + 1) % TDMA_SLOT_COUNT;
        if (current_slot == 0) {
            cycle_start_time = TIM2_GetCounter();
        }
    }
}

uint32_t TDMA_GetCycleStartTime(void) {
    return cycle_start_time;
}

INTERRUPT_HANDLER(TIM2_UPD_OVF_TRG_BRK_IRQHandler, 19) {
    if (TIM2_GetITStatus(TIM2_IT_Update) != RESET) {
        TIM2_ClearITPendingBit(TIM2_IT_Update);
        TDMA_UpdateSlotCounter();
    }
}
