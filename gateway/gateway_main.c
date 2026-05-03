#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <math.h>
#include <time.h>
#include "config.h"
#include "types.h"
#include "node_manager.h"
#include "data_interpolation.h"
#include "soil_classifier.h"
#include "../common/temperature_compensation.h"
#include "../common/kalman_filter.h"

static const uint16_t CRC16_TABLE[256] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE
};

static uint16_t LoRa_CalculateCRC(uint8_t* data, uint8_t length) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < length; i++) {
        crc = (crc << 8) ^ CRC16_TABLE[((crc >> 8) ^ data[i]) & 0xFF];
    }
    return crc;
}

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
static void test_spline_interpolation(void);
static void test_soil_classifier(void);
static void simulate_soil_type_data(SoilType type, uint8_t sample_count);
static void show_current_soil_classification(void);

int main(void) {
    signal(SIGINT, signal_handler);
    srand((unsigned int)time(NULL));
    
    printf("=== LoRa Gateway for Soil Moisture Monitoring (Enhanced v3) ===\n");
    printf("Initializing components...\n");
    
    NodeManager_Init();
    Interpolation_Init();
    TempComp_Init();
    Kalman_InitAll();
    SoilClassifier_Init();
    
    printf("Initialization complete.\n");
    printf("System ready to receive data from nodes.\n");
    printf("\nNew Features in v3:\n");
    printf("  - Adaptive Sampling: 10min (rapid) to 2h (stable)\n");
    printf("  - Soil Texture Classifier: Sand/Loam/Clay auto-detection\n");
    printf("  - Dynamic Thresholds: Based on classified soil type\n");
    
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
        printf("9. Test cubic spline interpolation (three-moment method)\n");
        printf("A. Test Soil Texture Classifier\n");
        printf("B. Simulate Sandy Soil Data\n");
        printf("C. Simulate Loamy Soil Data\n");
        printf("D. Simulate Clayey Soil Data\n");
        printf("E. Show Current Soil Classification\n");
        printf("0. Exit\n");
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
    
    uint32_t timestamp = (uint32_t)time(NULL);
    SoilClassifier_AddData(compensated_10cm, compensated_30cm, compensated_50cm, timestamp);
    
    printf("Processed data (Kalman + TempComp):\n");
    printf("  10cm: %.2f%%, 30cm: %.2f%%, 50cm: %.2f%%\n",
           compensated_10cm, compensated_30cm, compensated_50cm);
    
    DroughtLevel level = DroughtIndex_GetLevel(packet->node_id);
    printf("  Drought Level: %s\n", DroughtIndex_GetLevelString(level));
    
    if (SoilClassifier_HasEnoughData()) {
        SoilClassificationResult result = SoilClassifier_GetClassification();
        printf("  Soil Type: %s (confidence: %.1f%%)\n",
               SoilClassifier_GetTypeString(result.type), result.confidence * 100);
    }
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
    printf("\n=== Testing Dynamic Temperature Calibration (Enhanced) ===\n");
    
    TempComp_StartDynamicCalibration();
    
    printf("Adding calibration samples with varying temperatures to test slope/intercept update...\n");
    
    float temperatures[] = {22.0f, 23.0f, 24.0f, 25.0f, 26.0f, 27.0f, 28.0f};
    float base_moisture = 45.0f;
    
    for (uint8_t i = 0; i < 7; i++) {
        float temp = temperatures[i];
        float temp_offset = (temp - 25.0f) * 0.001f * 100.0f;
        float moisture = base_moisture + temp_offset + (float)(rand() % 20) / 100.0f;
        
        TempComp_AddToHistory(moisture, temp, moisture, DEPTH_10CM);
        TempComp_AddCalibrationSample(moisture, temp, DEPTH_10CM);
        
        printf("  Sample %d: Temp=%.2f°C, Raw Moisture=%.2f%%\n",
               i + 1, temp, moisture);
    }
    
    printf("\nHistory count: %d\n", TempComp_GetHistoryCount(DEPTH_10CM));
    
    CalibrationParams* params = TempComp_GetCalibrationParams(DEPTH_10CM);
    printf("\nBefore update:\n");
    printf("  Slope: %.4f\n", params->slope);
    printf("  Intercept: %.4f\n", params->intercept);
    printf("  Temperature Coefficient: %.6f\n", params->temp_coefficient);
    
    printf("\nSimulating constant temperature period...\n");
    for (uint8_t i = 0; i < 10; i++) {
        float temp = 25.0f + (float)(rand() % 5) / 100.0f;
        float moisture = 45.0f + (float)(rand() % 10) / 100.0f;
        TempComp_AddToHistory(moisture, temp, moisture, DEPTH_10CM);
    }
    
    TempComp_UpdateCoefficients(DEPTH_10CM);
    
    printf("\nAfter update:\n");
    printf("  Slope: %.4f\n", params->slope);
    printf("  Intercept: %.4f\n", params->intercept);
    printf("  Temperature Coefficient: %.6f\n", params->temp_coefficient);
    
    printf("\nLong-term means:\n");
    printf("  Mean Temp: %.2f°C\n", TempComp_GetLongTermMeanTemp(DEPTH_10CM));
    printf("  Mean Reading: %.2f%%\n", TempComp_GetLongTermMeanReading(DEPTH_10CM));
    
    TempComp_UpdateAllFromLongTermMean();
    
    TempComp_StopDynamicCalibration();
    TempComp_ResetSamples(DEPTH_10CM);
    TempComp_ResetHistory(DEPTH_10CM);
    printf("\nDynamic calibration test completed.\n");
}

static void test_kalman_residual(void) {
    printf("\n=== Testing Kalman Filter with Dynamic R (Enhanced) ===\n");
    
    KalmanFilter test_filter;
    Kalman_Init(&test_filter, 50.0f, 0.01f, 0.1f);
    Kalman_SetResidualThreshold(&test_filter, KALMAN_RESIDUAL_THRESHOLD);
    
    printf("Initial estimate: %.2f\n", Kalman_GetEstimate(&test_filter));
    printf("Base R: %.3f\n", Kalman_GetBaseR(&test_filter));
    printf("Residual threshold: %.1f\n", KALMAN_RESIDUAL_THRESHOLD);
    printf("\n");
    
    float test_values[] = {
        50.5f, 49.8f, 50.2f, 49.5f, 50.1f,
        60.0f, 55.0f, 52.0f,
        48.0f, 49.0f, 50.0f,
        30.0f, 45.0f, 48.0f
    };
    
    printf("Processing values with dynamic R calculation:\n");
    printf("  Input   |  Output   | Residual |  R_base  | R_current |  Outlier\n");
    printf("----------|-----------|----------|----------|-----------|----------\n");
    
    for (uint8_t i = 0; i < 14; i++) {
        float result = Kalman_Update(&test_filter, test_values[i]);
        float residual = Kalman_GetLastResidual(&test_filter);
        uint8_t was_outlier = Kalman_WasLastOutlier(&test_filter);
        float R_base = Kalman_GetBaseR(&test_filter);
        float R_current = Kalman_GetCurrentR(&test_filter);
        
        printf("  %6.2f |  %7.2f | %8.2f | %8.3f | %9.3f |  %s\n",
               test_values[i], result, residual, R_base, R_current, 
               was_outlier ? "Yes" : "No");
    }
    
    printf("\nFinal estimate: %.2f\n", Kalman_GetEstimate(&test_filter));
    printf("Final covariance P: %.4f\n", Kalman_GetCovarianceP(&test_filter));
    printf("Total outliers detected: %d\n", Kalman_GetOutlierCount(&test_filter));
    
    printf("\nAdaptive R behavior explanation:\n");
    printf("  - When residual ≤ 0.5×threshold: R = R_base (normal)\n");
    printf("  - When 0.5×threshold < residual ≤ threshold: R increases with sigmoid\n");
    printf("  - When residual > threshold: R scales with ratio (up to 10×R_base)\n");
    printf("  - Gain is also reduced dynamically based on residual ratio\n");
    
    printf("\nKalman filter dynamic R test completed.\n");
}

static void test_spline_interpolation(void) {
    printf("\n=== Testing Cubic Spline Interpolation (Three-Moment Method) ===\n");
    
    CubicSpline spline;
    
    float x[] = {0.0f, 10.0f, 20.0f, 30.0f, 40.0f};
    float y[] = {10.0f, 15.0f, 12.0f, 18.0f, 14.0f};
    uint8_t n = 5;
    
    printf("Test data points:\n");
    printf("  X: ");
    for (uint8_t i = 0; i < n; i++) printf("%.1f ", x[i]);
    printf("\n  Y: ");
    for (uint8_t i = 0; i < n; i++) printf("%.1f ", y[i]);
    printf("\n\n");
    
    printf("1. Testing Natural Spline (M0 = Mn = 0):\n");
    Spline_InitWithBoundary(&spline, x, y, n, SPLINE_NATURAL, 0.0f, 0.0f);
    
    printf("   Second derivatives (M values):\n");
    for (uint8_t i = 0; i < n; i++) {
        printf("   M[%d] = %.4f\n", i, spline.M[i]);
    }
    
    SplineCurve curve;
    Spline_GenerateCurve(&spline, &curve, 0.0f, 40.0f, 9);
    
    printf("\n   Interpolated points:\n");
    printf("   X    | Y_interp\n");
    printf("   -----|---------\n");
    for (uint8_t i = 0; i < curve.count; i++) {
        printf("   %5.1f | %7.3f\n", curve.x[i], curve.y[i]);
    }
    
    printf("\n2. Testing Clamped Spline (specified slopes at ends):\n");
    float slope_start = 0.5f;
    float slope_end = -0.3f;
    Spline_InitWithBoundary(&spline, x, y, n, SPLINE_CLAMPED, slope_start, slope_end);
    
    printf("   Boundary slopes: start=%.2f, end=%.2f\n", slope_start, slope_end);
    printf("   Second derivatives (M values):\n");
    for (uint8_t i = 0; i < n; i++) {
        printf("   M[%d] = %.4f\n", i, spline.M[i]);
    }
    
    Spline_GenerateCurve(&spline, &curve, 0.0f, 40.0f, 9);
    printf("\n   Interpolated points (clamped):\n");
    printf("   X    | Y_interp\n");
    printf("   -----|---------\n");
    for (uint8_t i = 0; i < curve.count; i++) {
        printf("   %5.1f | %7.3f\n", curve.x[i], curve.y[i]);
    }
    
    printf("\n3. Testing Not-a-Knot Spline:\n");
    Spline_InitWithBoundary(&spline, x, y, n, SPLINE_NOT_A_KNOT, 0.0f, 0.0f);
    
    printf("   Second derivatives (M values):\n");
    for (uint8_t i = 0; i < n; i++) {
        printf("   M[%d] = %.4f\n", i, spline.M[i]);
    }
    
    Spline_GenerateCurve(&spline, &curve, 0.0f, 40.0f, 9);
    printf("\n   Interpolated points (not-a-knot):\n");
    printf("   X    | Y_interp\n");
    printf("   -----|---------\n");
    for (uint8_t i = 0; i < curve.count; i++) {
        printf("   %5.1f | %7.3f\n", curve.x[i], curve.y[i]);
    }
    
    printf("\nSpline interpolation test completed.\n");
}

static void simulate_soil_type_data(SoilType type, uint8_t sample_count) {
    const char* type_name = SoilClassifier_GetTypeString(type);
    printf("\n=== Simulating %s data (%d samples) ===\n", type_name, sample_count);
    
    float base_m10, base_m30, base_m50;
    float variation;
    float infiltration_factor;
    float drainage_factor;
    
    switch (type) {
        case SOIL_SAND:
            base_m10 = 8.0f;
            base_m30 = 12.0f;
            base_m50 = 15.0f;
            variation = 2.0f;
            infiltration_factor = 1.5f;
            drainage_factor = 1.2f;
            break;
        case SOIL_LOAM:
            base_m10 = 25.0f;
            base_m30 = 30.0f;
            base_m50 = 33.0f;
            variation = 1.5f;
            infiltration_factor = 1.0f;
            drainage_factor = 1.0f;
            break;
        case SOIL_CLAY:
            base_m10 = 35.0f;
            base_m30 = 40.0f;
            base_m50 = 43.0f;
            variation = 1.0f;
            infiltration_factor = 0.5f;
            drainage_factor = 0.7f;
            break;
        default:
            return;
    }
    
    float simulated_rain = 0.0f;
    
    for (uint8_t i = 0; i < sample_count; i++) {
        float noise_10 = ((float)(rand() % 200) - 100.0f) / 100.0f * variation;
        float noise_30 = ((float)(rand() % 200) - 100.0f) / 100.0f * variation * 0.8f;
        float noise_50 = ((float)(rand() % 200) - 100.0f) / 100.0f * variation * 0.6f;
        
        float m10 = base_m10 + noise_10 + simulated_rain * infiltration_factor;
        float m30 = base_m30 + noise_30 + simulated_rain * infiltration_factor * 0.7f;
        float m50 = base_m50 + noise_50 + simulated_rain * infiltration_factor * 0.5f;
        
        m10 = m10 - simulated_rain * drainage_factor * 0.3f;
        
        if (i > sample_count / 2 && i < sample_count / 2 + 5) {
            simulated_rain = 5.0f;
        } else {
            simulated_rain = simulated_rain * 0.8f;
            if (simulated_rain < 0.1f) simulated_rain = 0.0f;
        }
        
        uint32_t timestamp = (uint32_t)time(NULL) + i * 30 * 60;
        SoilClassifier_AddData(m10, m30, m50, timestamp);
        
        if (i % 5 == 0 || i == sample_count - 1) {
            printf("  Sample %d: 10cm=%.1f%%, 30cm=%.1f%%, 50cm=%.1f%%\n",
                   i + 1, m10, m30, m50);
        }
    }
    
    printf("\nSimulation complete. Data added to classifier.\n");
    
    if (SoilClassifier_HasEnoughData()) {
        SoilTextureFeatures features;
        SoilClassifier_ExtractFeatures(&features);
        SoilClassifier_PrintFeatures(&features);
        
        TextureScores scores = SoilClassifier_CalculateScores(&features);
        SoilClassifier_PrintScores(&scores);
        
        SoilClassificationResult result = SoilClassifier_GetClassification();
        SoilClassifier_PrintResult(&result);
        
        if (result.type == type) {
            printf("\n✓ Classification CORRECT!\n");
        } else {
            printf("\n✗ Classification MISMATCH (expected: %s)\n", type_name);
        }
    } else {
        printf("\nNot enough data yet for classification. Need more samples.\n");
    }
}

static void test_soil_classifier(void) {
    printf("\n=== Testing Soil Texture Classifier ===\n");
    printf("\nSoil Texture Classification Logic:\n");
    printf("  Based on 6 key features extracted from time-series data:\n");
    printf("  1. Water Holding Capacity (avg moisture)\n");
    printf("  2. Infiltration Rate (water entering top layer)\n");
    printf("  3. Drainage Rate (water leaving top layer)\n");
    printf("  4. Moisture Variance (stability indicator)\n");
    printf("  5. Depth Gradient (vertical distribution)\n");
    printf("  6. Absolute Moisture Levels\n");
    
    printf("\nClassification Thresholds:\n");
    printf("                   Sand       Loam       Clay\n");
    printf("  Wilting Point:   5%%        12%%        18%%\n");
    printf("  Field Capacity: 15%%        28%%        40%%\n");
    printf("  Saturation:      35%%        45%%        55%%\n");
    
    printf("\nUse options B, C, D to simulate specific soil types.\n");
    printf("Use option E to view current classification status.\n");
}

static void show_current_soil_classification(void) {
    printf("\n=== Current Soil Classification Status ===\n");
    
    SoilClassificationResult result = SoilClassifier_GetClassification();
    
    if (SoilClassifier_HasEnoughData()) {
        SoilTextureFeatures features;
        SoilClassifier_ExtractFeatures(&features);
        SoilClassifier_PrintFeatures(&features);
        
        TextureScores scores = SoilClassifier_CalculateScores(&features);
        SoilClassifier_PrintScores(&scores);
        
        SoilClassifier_PrintResult(&result);
        
        printf("\nIrrigation Recommendations based on soil type:\n");
        switch (result.type) {
            case SOIL_SAND:
                printf("  - Sandy soil: Frequent, light irrigation (loses water quickly)\n");
                printf("  - Optimal: 15-20mm every 2-3 days\n");
                printf("  - Critical: Below 5%% (wilting point)\n");
                break;
            case SOIL_LOAM:
                printf("  - Loamy soil: Balanced irrigation (ideal texture)\n");
                printf("  - Optimal: 20-25mm every 3-4 days\n");
                printf("  - Critical: Below 12%% (wilting point)\n");
                break;
            case SOIL_CLAY:
                printf("  - Clay soil: Infrequent, deep irrigation (holds water well)\n");
                printf("  - Optimal: 25-30mm every 5-7 days\n");
                printf("  - Critical: Below 18%% (wilting point)\n");
                printf("  - Warning: Risk of runoff and waterlogging\n");
                break;
            default:
                printf("  - Unknown soil type, using default loam settings\n");
                break;
        }
    } else {
        printf("Not enough data for classification.\n");
        printf("Current data count: %d (need at least %d)\n",
               (int)SoilClassifier_HasEnoughData(), INFILTRATION_RATE_WINDOW * 2);
        printf("Current classification defaults to: %s\n",
               SoilClassifier_GetTypeString(result.type));
        SoilClassifier_PrintResult(&result);
    }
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
            test_spline_interpolation();
            break;
        case 'A':
        case 'a':
            test_soil_classifier();
            break;
        case 'B':
        case 'b':
            SoilClassifier_Init();
            simulate_soil_type_data(SOIL_SAND, 30);
            break;
        case 'C':
        case 'c':
            SoilClassifier_Init();
            simulate_soil_type_data(SOIL_LOAM, 30);
            break;
        case 'D':
        case 'd':
            SoilClassifier_Init();
            simulate_soil_type_data(SOIL_CLAY, 30);
            break;
        case 'E':
        case 'e':
            show_current_soil_classification();
            break;
        case '0':
            running = 0;
            break;
        default:
            printf("Invalid choice. Please try again.\n");
            break;
    }
}
