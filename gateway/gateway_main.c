#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <math.h>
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
static void show_drought_index(uint8_t node_id);
static void show_spline_curve(void);
static void test_dynamic_calibration(void);
static void test_kalman_residual(void);

int main(void) {
    signal(SIGINT, signal_handler);
    
    printf("=== LoRa Gateway for Soil Moisture Monitoring (Enhanced) ===\n");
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
        printf("4. Generate horizontal profile (with spline curve)\n");
        printf("5. Show drought index for a node\n");
        printf("6. Show calibration parameters\n");
        printf("7. Test dynamic temperature calibration\n");
        printf("8. Test Kalman filter residual detection\n");
        printf("9. Exit\n");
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
    static float base_moisture[NODE_COUNT] = {35.0f, 40.0f, 30.0f, 45.0f};
    
    node_counter = (node_counter % NODE_COUNT) + 1;
    
    float temp_variation = (float)(rand() % 200) / 100.0f - 1.0f;
    float noise_10cm = (float)(rand() % 200) / 100.0f - 1.0f;
    float noise_30cm = (float)(rand() % 200) / 100.0f - 1.0f;
    float noise_50cm = (float)(rand() % 200) / 100.0f - 1.0f;
    
    packet->preamble = DATA_PREAMBLE;
    packet->node_id = node_counter;
    packet->slot_id = node_counter - 1;
    packet->cycle_counter = 100 + (rand() % 100);
    
    packet->moisture_10cm = base_moisture[node_counter - 1] + noise_10cm;
    packet->moisture_30cm = base_moisture[node_counter - 1] + 5.0f + noise_30cm;
    packet->moisture_50cm = base_moisture[node_counter - 1] + 10.0f + noise_50cm;
    packet->temperature = 25.0f + temp_variation;
    
    packet->crc = LoRa_CalculateCRC((uint8_t*)packet, sizeof(LoRaPacket) - 2);
    
    printf("\nSimulated data from Node %d:\n", packet->node_id);
    printf("  Slot ID: %d, Cycle: %u\n", packet->slot_id, packet->cycle_counter);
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
    
    DroughtIndex_AddHistory(packet->node_id, compensated_10cm, compensated_30cm, compensated_50cm);
    
    printf("Processed data (Kalman + TempComp):\n");
    printf("  10cm: %.2f%%, 30cm: %.2f%%, 50cm: %.2f%%\n",
           compensated_10cm, compensated_30cm, compensated_50cm);
    
    DroughtLevel level = DroughtIndex_GetLevel(packet->node_id);
    printf("  Drought Level: %s\n", DroughtIndex_GetLevelString(level));
}

static void show_drought_index(uint8_t node_id) {
    NodeInfo* node = NodeManager_GetNodeInfo(node_id);
    if (node == NULL || !node->is_active) {
        printf("Node %d is not active or not found.\n", node_id);
        return;
    }
    
    float avg_moisture = 0.0f;
    float avg_historical = 0.0f;
    float avg_stddev = 0.0f;
    
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        avg_moisture += node->last_data.moisture[i];
        avg_historical += DroughtIndex_GetAverage(node_id, i);
        avg_stddev += DroughtIndex_GetStdDev(node_id, i);
    }
    
    avg_moisture /= SENSOR_COUNT;
    avg_historical /= SENSOR_COUNT;
    avg_stddev /= SENSOR_COUNT;
    
    float spi_value = (avg_moisture - avg_historical) / avg_stddev;
    DroughtLevel level = DroughtIndex_GetLevel(node_id);
    
    DroughtIndex index;
    index.node_id = node_id;
    index.spi_value = spi_value;
    index.level = level;
    index.average_moisture = avg_moisture;
    
    DroughtIndex_Print(&index);
    
    printf("\nHistorical Statistics:\n");
    printf("  Average Moisture (Historical): %.2f%%\n", avg_historical);
    printf("  Standard Deviation: %.2f\n", avg_stddev);
    printf("  Current SPI: %.2f\n", spi_value);
}

static void show_spline_curve(void) {
    HorizontalWaterPotential profile;
    Interpolation_GenerateHorizontalProfile(&profile);
    
    if (profile.node_count < 2) {
        printf("Need at least 2 active nodes for spline interpolation.\n");
        return;
    }
    
    Interpolation_PrintHorizontalProfile(&profile);
    
    if (profile.node_count >= 2) {
        printf("\n=== Detailed Spline Curves ===\n");
        
        SplineCurve curve_10, curve_30, curve_50;
        float start_x = profile.position[0];
        float end_x = profile.position[profile.node_count - 1];
        
        Spline_GenerateCurve(&profile.spline_10cm, &curve_10, start_x, end_x, 30);
        Spline_GenerateCurve(&profile.spline_30cm, &curve_30, start_x, end_x, 30);
        Spline_GenerateCurve(&profile.spline_50cm, &curve_50, start_x, end_x, 30);
        
        printf("\nComparative Water Potential at All Depths:\n");
        printf("Position (m) | 10cm (kPa) | 30cm (kPa) | 50cm (kPa)\n");
        printf("-------------|-----------|-----------|-----------\n");
        
        for (uint8_t i = 0; i < curve_10.count; i++) {
            printf("%13.2f | %9.2f | %9.2f | %9.2f\n",
                   curve_10.x[i], curve_10.y[i], curve_30.y[i], curve_50.y[i]);
        }
    }
}

static void test_dynamic_calibration(void) {
    printf("\n=== Testing Dynamic Temperature Calibration ===\n");
    
    TempComp_StartDynamicCalibration();
    
    printf("Adding calibration samples at constant temperature (25°C)...\n");
    
    for (uint8_t i = 0; i < TEMP_COMP_MIN_SAMPLES + 2; i++) {
        float temp = 25.0f + (float)(rand() % 10) / 100.0f;
        float moisture = 45.0f + (float)(rand() % 20) / 100.0f;
        
        uint8_t ready = TempComp_AddCalibrationSample(moisture, temp, DEPTH_10CM);
        
        printf("  Sample %d: Temp=%.2f°C, Moisture=%.2f%%, Ready=%s\n",
               i + 1, temp, moisture, ready ? "Yes" : "No");
    }
    
    uint8_t is_constant = TempComp_IsConstantTemperature(25.0f);
    printf("\nTemperature stability check: %s\n", is_constant ? "Constant" : "Varying");
    
    TempComp_UpdateCoefficients(DEPTH_10CM);
    
    CalibrationParams* params = TempComp_GetCalibrationParams(DEPTH_10CM);
    if (params != NULL) {
        printf("\nUpdated Calibration Parameters (10cm sensor):\n");
        printf("  Slope: %.4f\n", params->slope);
        printf("  Intercept: %.4f\n", params->intercept);
        printf("  Temperature Coefficient: %.6f\n", params->temp_coefficient);
        printf("  Sample Count: %d\n", params->sample_count);
    }
    
    TempComp_StopDynamicCalibration();
    TempComp_ResetSamples(DEPTH_10CM);
    printf("\nDynamic calibration test completed.\n");
}

static void test_kalman_residual(void) {
    printf("\n=== Testing Kalman Filter with Dynamic Observation Noise ===\n");
    printf("=== Adaptive R based on Residual/Threshold Ratio ===\n\n");
    
    KalmanFilter test_filter;
    Kalman_Init(&test_filter, 50.0f, 0.01f, 0.1f);
    Kalman_SetResidualThreshold(&test_filter, KALMAN_RESIDUAL_THRESHOLD);
    
    printf("Initial estimate: %.2f\n", Kalman_GetEstimate(&test_filter));
    printf("Base R (measurement noise): %.4f\n", KALMAN_MEASUREMENT_NOISE);
    printf("Residual threshold: %.1f\n", KALMAN_RESIDUAL_THRESHOLD);
    printf("Adaptive scale: %.1f\n", 2.0f);
    printf("Max R multiplier: %.1f\n\n", 100.0f);
    
    printf("Formula: R_effective = R_base * (1 + (ratio - 1) * scale) when ratio > 1\n");
    printf("Where: ratio = |residual| / threshold\n\n");
    
    float test_values[] = {50.2f, 50.5f, 49.8f, 52.0f, 56.0f, 45.0f, 65.0f, 51.0f, 50.5f};
    uint8_t test_count = 9;
    
    printf("----------------------------------------------------------------\n");
    printf("Input   | Output  | Residual | Ratio | R_base  | R_eff   | Outlier\n");
    printf("----------------------------------------------------------------\n");
    
    for (uint8_t i = 0; i < test_count; i++) {
        float result = Kalman_Update(&test_filter, test_values[i]);
        float residual = Kalman_GetLastResidual(&test_filter);
        float ratio = Kalman_GetResidualRatio(&test_filter);
        float R_base = Kalman_GetBaseR(&test_filter);
        float R_eff = Kalman_GetEffectiveR(&test_filter);
        uint8_t was_outlier = Kalman_WasLastOutlier(&test_filter);
        
        printf("%6.2f  | %6.2f  | %8.2f  | %5.2f | %7.4f | %7.4f | %s\n",
               test_values[i], result, residual, ratio, R_base, R_eff, 
               was_outlier ? "Yes" : "No");
    }
    
    printf("----------------------------------------------------------------\n");
    
    printf("\nAnalysis:\n");
    printf("- When ratio <= 1: R_effective = R_base (normal operation)\n");
    printf("- When ratio > 1:  R_effective increases with residual magnitude\n");
    printf("- Larger residuals → larger R_effective → smaller Kalman gain K\n");
    printf("- This means outliers have less impact on the estimate\n");
    
    printf("\nFinal estimate: %.2f\n", Kalman_GetEstimate(&test_filter));
    printf("Total outliers detected: %d\n", Kalman_GetOutlierCount(&test_filter));
    
    printf("\nAdaptive Kalman filter test completed.\n");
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
        case '4':
            show_spline_curve();
            break;
        case '5': {
            uint8_t node_id;
            printf("Enter node ID (1-%d): ", NODE_COUNT);
            if (scanf("%hhu", &node_id) == 1 && node_id >= 1 && node_id <= NODE_COUNT) {
                show_drought_index(node_id);
            }
            break;
        }
        case '6': {
            printf("\n=== Calibration Parameters ===\n");
            for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
                CalibrationParams* params = TempComp_GetCalibrationParams(i);
                if (params != NULL) {
                    printf("Sensor %d (%dcm):\n", i, (i + 1) * 20 - 10);
                    printf("  Slope: %.4f\n", params->slope);
                    printf("  Intercept: %.4f\n", params->intercept);
                    printf("  Temp Coefficient: %.6f\n", params->temp_coefficient);
                    printf("  Sample Count: %d\n", params->sample_count);
                }
            }
            break;
        }
        case '7':
            test_dynamic_calibration();
            break;
        case '8':
            test_kalman_residual();
            break;
        case '9':
            running = 0;
            break;
        default:
            printf("Invalid choice. Please try again.\n");
            break;
    }
}
