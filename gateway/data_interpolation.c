#include "data_interpolation.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "node_manager.h"

static const float depths[] = {10.0f, 30.0f, 50.0f};

void Interpolation_Init(void) {
}

float Interpolation_Linear(float x1, float y1, float x2, float y2, float x) {
    if (fabs(x2 - x1) < 0.0001f) {
        return y1;
    }
    return y1 + (y2 - y1) * (x - x1) / (x2 - x1);
}

float Interpolation_Cubic(float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3, float x) {
    float t = (x - x1) / (x2 - x1);
    float t2 = t * t;
    float t3 = t2 * t;
    
    float m0 = (y2 - y0) / (x2 - x0);
    float m1 = (y3 - y1) / (x3 - x1);
    
    float a = 2 * y1 - 2 * y2 + m0 + m1;
    float b = -3 * y1 + 3 * y2 - 2 * m0 - m1;
    float c = m0;
    float d = y1;
    
    return a * t3 + b * t2 + c * t + d;
}

void Interpolation_GenerateVerticalProfile(uint8_t node_id, VerticalDroughtProfile* profile) {
    if (profile == NULL) {
        return;
    }
    
    NodeInfo* node = NodeManager_GetNodeInfo(node_id);
    if (node == NULL || !node->is_active) {
        profile->point_count = 0;
        return;
    }
    
    memset(profile, 0, sizeof(VerticalDroughtProfile));
    
    float moisture_data[SENSOR_COUNT];
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
        moisture_data[i] = node->last_data.moisture[i];
    }
    
    profile->min_moisture = 100.0f;
    profile->max_moisture = 0.0f;
    
    uint8_t point_index = 0;
    float step = MAX_DEPTH / (INTERPOLATION_POINTS - 1);
    
    for (float depth = 0.0f; depth <= MAX_DEPTH && point_index < INTERPOLATION_POINTS; depth += step) {
        float moisture;
        
        if (depth <= depths[0]) {
            moisture = moisture_data[0];
        } else if (depth >= depths[SENSOR_COUNT - 1]) {
            moisture = moisture_data[SENSOR_COUNT - 1];
        } else {
            uint8_t i = 0;
            while (i < SENSOR_COUNT - 1 && depth > depths[i + 1]) {
                i++;
            }
            
            if (i < SENSOR_COUNT - 1) {
                moisture = Interpolation_Linear(depths[i], moisture_data[i], 
                                                 depths[i + 1], moisture_data[i + 1], 
                                                 depth);
            } else {
                moisture = moisture_data[i];
            }
        }
        
        profile->vertical_profile[point_index].depth = depth;
        profile->vertical_profile[point_index].moisture = moisture;
        
        if (moisture < profile->min_moisture) profile->min_moisture = moisture;
        if (moisture > profile->max_moisture) profile->max_moisture = moisture;
        
        point_index++;
    }
    
    profile->point_count = point_index;
}

void Interpolation_GenerateHorizontalProfile(HorizontalWaterPotential* profile) {
    if (profile == NULL) {
        return;
    }
    
    memset(profile, 0, sizeof(HorizontalWaterPotential));
    
    uint8_t count = 0;
    for (uint8_t i = 0; i < NODE_COUNT; i++) {
        NodeInfo* node = NodeManager_GetNodeInfo(i + 1);
        if (node != NULL && node->is_active) {
            profile->position[count] = (float)(i + 1) * 10.0f;
            profile->moisture_10cm[count] = node->last_data.moisture[DEPTH_10CM];
            profile->moisture_30cm[count] = node->last_data.moisture[DEPTH_30CM];
            profile->moisture_50cm[count] = node->last_data.moisture[DEPTH_50CM];
            count++;
        }
    }
    
    profile->node_count = count;
}

void Interpolation_PrintVerticalProfile(VerticalDroughtProfile* profile) {
    if (profile == NULL || profile->point_count == 0) {
        printf("No vertical profile data available.\n");
        return;
    }
    
    printf("\n=== Vertical Drought Profile ===\n");
    printf("Depth (cm) | Moisture (%%)\n");
    printf("-----------|-------------\n");
    
    for (uint8_t i = 0; i < profile->point_count; i++) {
        printf("%10.1f | %10.2f\n", 
               profile->vertical_profile[i].depth, 
               profile->vertical_profile[i].moisture);
    }
    
    printf("\nMoisture Range: %.2f%% - %.2f%%\n", 
           profile->min_moisture, profile->max_moisture);
}

void Interpolation_PrintHorizontalProfile(HorizontalWaterPotential* profile) {
    if (profile == NULL || profile->node_count == 0) {
        printf("No horizontal profile data available.\n");
        return;
    }
    
    printf("\n=== Horizontal Water Potential Profile ===\n");
    printf("Position (m) | 10cm (%%) | 30cm (%%) | 50cm (%%)\n");
    printf("-------------|----------|----------|----------\n");
    
    for (uint8_t i = 0; i < profile->node_count; i++) {
        printf("%13.1f | %8.2f | %8.2f | %8.2f\n",
               profile->position[i],
               profile->moisture_10cm[i],
               profile->moisture_30cm[i],
               profile->moisture_50cm[i]);
    }
}

float Interpolation_CalculateWaterPotential(float moisture, float temperature) {
    float theta_s = 0.45f;
    float theta_r = 0.05f;
    float alpha = 0.01f;
    float n = 1.5f;
    float m = 1.0f - 1.0f / n;
    
    float theta = moisture / 100.0f;
    if (theta <= theta_r) theta = theta_r + 0.001f;
    if (theta >= theta_s) theta = theta_s - 0.001f;
    
    float se = (theta - theta_r) / (theta_s - theta_r);
    if (se <= 0.0f) se = 0.001f;
    if (se >= 1.0f) se = 0.999f;
    
    float psi = -powf(powf(1.0f / se, 1.0f / m) - 1.0f, 1.0f / n) / alpha;
    
    return psi;
}
