#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include "config.h"
#include "types.h"
#include "node_manager.h"
#include "data_interpolation.h"
#include "../common/temperature_compensation.h"
#include "../common/kalman_filter.h"

static volatile int running = 1;

void signal_handler(int sig) {
    running = 0;
    printf("\nStopping gateway...\n");
}

static void simulate_lora_receive(LoRaPacket* packet);
static void process_received_data(LoRaPacket* packet);
static void display_menu(void);
static void handle_user_input(char choice);

int main(void) {
    signal(SIGINT, signal_handler);
    
    printf("=== LoRa Gateway for Soil Moisture Monitoring ===\n");
    printf("Initializing components...\n");
    
    NodeManager_Init();
    Interpolation_Init();
    TempComp_Init();
    Kalman_InitAll();
    
    printf("Initialization complete.\n");
    printf("System ready to receive data from nodes.\n");
    
    char choice;
    while (running) {
        printf("\n--- Main Menu ---\n");
        printf("1. Simulate receiving data\n");
        printf("2. Display all nodes\n");
        printf("3. Generate vertical profile for a node\n");
        printf("4. Generate horizontal profile\n");
        printf("5. Show calibration parameters\n");
        printf("6. Exit\n");
        printf("Enter choice: ");
        
        if (scanf(" %c", &choice) != 1) {
            continue;
        }
        
        handle_user_input(choice);
    }
    
    printf("Gateway stopped.\n");
    return 0;
}

static void simulate_lora_receive(LoRaPacket* packet) {
    static uint8_t node_counter = 0;
    
    node_counter = (node_counter % NODE_COUNT) + 1;
    
    packet->preamble = 0xAA;
    packet->node_id = node_counter;
    packet->slot_id = node_counter - 1;
    
    float base_moisture = 30.0f + (float)(rand() % 4000) / 100.0f;
    float temp_variation = (float)(rand() % 100) / 100.0f - 0.5f;
    
    packet->moisture_10cm = base_moisture + (float)(rand() % 100) / 10.0f;
    packet->moisture_30cm = base_moisture + 5.0f + (float)(rand() % 100) / 10.0f;
    packet->moisture_50cm = base_moisture + 10.0f + (float)(rand() % 100) / 10.0f;
    packet->temperature = 25.0f + temp_variation;
    
    packet->crc = 0xABCD;
    
    printf("\nSimulated data from Node %d:\n", packet->node_id);
    printf("  10cm: %.2f%%, 30cm: %.2f%%, 50cm: %.2f%%\n",
           packet->moisture_10cm, packet->moisture_30cm, packet->moisture_50cm);
    printf("  Temperature: %.2f°C\n", packet->temperature);
}

static void process_received_data(LoRaPacket* packet) {
    float filtered_10cm = Kalman_FilterMoisture(packet->moisture_10cm, DEPTH_10CM);
    float filtered_30cm = Kalman_FilterMoisture(packet->moisture_30cm, DEPTH_30CM);
    float filtered_50cm = Kalman_FilterMoisture(packet->moisture_50cm, DEPTH_50CM);
    float filtered_temp = Kalman_FilterTemperature(packet->temperature);
    
    float compensated_10cm = TempComp_ApplyCompensation(filtered_10cm, filtered_temp, DEPTH_10CM);
    float compensated_30cm = TempComp_ApplyCompensation(filtered_30cm, filtered_temp, DEPTH_30CM);
    float compensated_50cm = TempComp_ApplyCompensation(filtered_50cm, filtered_temp, DEPTH_50CM);
    
    LoRaPacket processed_packet = *packet;
    processed_packet.moisture_10cm = compensated_10cm;
    processed_packet.moisture_30cm = compensated_30cm;
    processed_packet.moisture_50cm = compensated_50cm;
    processed_packet.temperature = filtered_temp;
    
    NodeManager_UpdateNode(&processed_packet);
    
    printf("Processed data (Kalman + TempComp):\n");
    printf("  10cm: %.2f%%, 30cm: %.2f%%, 50cm: %.2f%%\n",
           compensated_10cm, compensated_30cm, compensated_50cm);
}

static void handle_user_input(char choice) {
    switch (choice) {
        case '1': {
            LoRaPacket packet;
            simulate_lora_receive(&packet);
            process_received_data(&packet);
            break;
        }
        case '2':
            NodeManager_PrintAllNodes();
            break;
        case '3': {
            uint8_t node_id;
            printf("Enter node ID (1-%d): ", NODE_COUNT);
            if (scanf("%hhu", &node_id) == 1 && node_id >= 1 && node_id <= NODE_COUNT) {
                VerticalDroughtProfile profile;
                Interpolation_GenerateVerticalProfile(node_id, &profile);
                Interpolation_PrintVerticalProfile(&profile);
            }
            break;
        }
        case '4': {
            HorizontalWaterPotential profile;
            Interpolation_GenerateHorizontalProfile(&profile);
            Interpolation_PrintHorizontalProfile(&profile);
            break;
        }
        case '5': {
            printf("\n=== Calibration Parameters ===\n");
            for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
                CalibrationParams* params = TempComp_GetCalibrationParams(i);
                if (params != NULL) {
                    printf("Sensor %d (%dcm):\n", i, (i + 1) * 20 - 10);
                    printf("  Slope: %.4f\n", params->slope);
                    printf("  Intercept: %.4f\n", params->intercept);
                    printf("  Temp Coefficient: %.6f\n", params->temp_coefficient);
                }
            }
            break;
        }
        case '6':
            running = 0;
            break;
        default:
            printf("Invalid choice. Please try again.\n");
            break;
    }
}
