#include "data_interpolation.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "node_manager.h"

static const float depths[] = {10.0f, 30.0f, 50.0f};
static NodeInfo* node_data_ref[NODE_COUNT];

void Interpolation_Init(void) {
    DroughtIndex_Init();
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
            
            profile->water_potential_10cm[count] = Interpolation_CalculateWaterPotential(
                profile->moisture_10cm[count], node->last_data.temperature);
            profile->water_potential_30cm[count] = Interpolation_CalculateWaterPotential(
                profile->moisture_30cm[count], node->last_data.temperature);
            profile->water_potential_50cm[count] = Interpolation_CalculateWaterPotential(
                profile->moisture_50cm[count], node->last_data.temperature);
            
            count++;
        }
    }
    
    profile->node_count = count;
    
    if (count >= 2) {
        Spline_Init(&profile->spline_10cm, profile->position, profile->water_potential_10cm, count);
        Spline_Init(&profile->spline_30cm, profile->position, profile->water_potential_30cm, count);
        Spline_Init(&profile->spline_50cm, profile->position, profile->water_potential_50cm, count);
    }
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
    printf("Position (m) | 10cm (%%) | 10cm (kPa) | 30cm (%%) | 30cm (kPa) | 50cm (%%) | 50cm (kPa)\n");
    printf("-------------|----------|-----------|----------|-----------|----------|-----------\n");
    
    for (uint8_t i = 0; i < profile->node_count; i++) {
        printf("%13.1f | %8.2f | %9.2f | %8.2f | %9.2f | %8.2f | %9.2f\n",
               profile->position[i],
               profile->moisture_10cm[i], profile->water_potential_10cm[i],
               profile->moisture_30cm[i], profile->water_potential_30cm[i],
               profile->moisture_50cm[i], profile->water_potential_50cm[i]);
    }
    
    if (profile->node_count >= 2) {
        printf("\n=== Continuous Spline Curve Points ===\n");
        SplineCurve curve;
        float start_x = profile->position[0];
        float end_x = profile->position[profile->node_count - 1];
        
        printf("\n10cm Depth Water Potential Curve:\n");
        Spline_GenerateCurve(&profile->spline_10cm, &curve, start_x, end_x, 20);
        Spline_PrintCurve(&curve, "Position (m), Potential (kPa)");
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

void Spline_InitWithBoundary(CubicSpline* spline, float x[], float y[], uint8_t count,
                                SplineBoundaryType boundary_type, float slope_start, float slope_end) {
    if (spline == NULL || count < 2 || x == NULL || y == NULL) {
        return;
    }
    
    memset(spline, 0, sizeof(CubicSpline));
    spline->point_count = count;
    spline->boundary_type = boundary_type;
    spline->slope_start = slope_start;
    spline->slope_end = slope_end;
    
    for (uint8_t i = 0; i < count; i++) {
        spline->x[i] = x[i];
        spline->y[i] = y[i];
    }
    
    if (count == 2) {
        spline->coeffs[0].x_start = x[0];
        spline->coeffs[0].x_end = x[1];
        spline->coeffs[0].h = x[1] - x[0];
        spline->coeffs[0].a = 0.0f;
        spline->coeffs[0].b = 0.0f;
        spline->coeffs[0].c = (y[1] - y[0]) / (x[1] - x[0]);
        spline->coeffs[0].d = y[0];
        spline->M[0] = 0.0f;
        spline->M[1] = 0.0f;
        return;
    }
    
    uint8_t n = count - 1;
    
    for (uint8_t i = 0; i < n; i++) {
        spline->h[i] = x[i + 1] - x[i];
    }
    
    float lambda[NODE_COUNT];
    float mu_coeff[NODE_COUNT];
    float d_coeff[NODE_COUNT];
    
    for (uint8_t i = 1; i < n; i++) {
        float h_i = spline->h[i];
        float h_im1 = spline->h[i - 1];
        float h_sum = h_im1 + h_i;
        
        if (fabs(h_sum) < 0.0001f) h_sum = 0.0001f;
        
        lambda[i] = h_i / h_sum;
        mu_coeff[i] = h_im1 / h_sum;
        
        float diff1 = (y[i + 1] - y[i]) / h_i;
        float diff2 = (y[i] - y[i - 1]) / h_im1;
        d_coeff[i] = 6.0f * (diff1 - diff2) / h_sum;
    }
    
    float A[NODE_COUNT][NODE_COUNT] = {0};
    float B[NODE_COUNT] = {0};
    
    for (uint8_t i = 1; i < n; i++) {
        A[i][i - 1] = mu_coeff[i];
        A[i][i] = 2.0f;
        A[i][i + 1] = lambda[i];
        B[i] = d_coeff[i];
    }
    
    switch (boundary_type) {
        case SPLINE_NATURAL:
            A[0][0] = 1.0f;
            A[n][n] = 1.0f;
            B[0] = 0.0f;
            B[n] = 0.0f;
            break;
            
        case SPLINE_CLAMPED:
            A[0][0] = 2.0f;
            A[0][1] = 1.0f;
            B[0] = 6.0f * ((y[1] - y[0]) / spline->h[0] - slope_start) / spline->h[0];
            
            A[n][n - 1] = 1.0f;
            A[n][n] = 2.0f;
            B[n] = 6.0f * (slope_end - (y[n] - y[n - 1]) / spline->h[n - 1]) / spline->h[n - 1];
            break;
            
        case SPLINE_NOT_A_KNOT:
            float h0 = spline->h[0];
            float h1 = spline->h[1];
            float hn_1 = spline->h[n - 1];
            float hn_2 = spline->h[n - 2];
            
            A[0][0] = h1;
            A[0][1] = -(h0 + h1);
            A[0][2] = h0;
            B[0] = 0.0f;
            
            A[n][n - 2] = hn_1;
            A[n][n - 1] = -(hn_2 + hn_1);
            A[n][n] = hn_2;
            B[n] = 0.0f;
            
            A[1][0] = 0.0f;
            A[n - 1][n] = 0.0f;
            break;
    }
    
    for (uint8_t k = 0; k <= n; k++) {
        float max_val = fabs(A[k][k]);
        uint8_t max_row = k;
        
        for (uint8_t i = k + 1; i <= n; i++) {
            if (fabs(A[i][k]) > max_val) {
                max_val = fabs(A[i][k]);
                max_row = i;
            }
        }
        
        if (max_row != k) {
            for (uint8_t j = k; j <= n; j++) {
                float temp = A[k][j];
                A[k][j] = A[max_row][j];
                A[max_row][j] = temp;
            }
            float temp_b = B[k];
            B[k] = B[max_row];
            B[max_row] = temp_b;
        }
        
        float pivot = A[k][k];
        if (fabs(pivot) < 0.0001f) pivot = 0.0001f;
        
        for (uint8_t j = k; j <= n; j++) {
            A[k][j] /= pivot;
        }
        B[k] /= pivot;
        
        for (uint8_t i = 0; i <= n; i++) {
            if (i != k && fabs(A[i][k]) > 0.00001f) {
                float factor = A[i][k];
                for (uint8_t j = k; j <= n; j++) {
                    A[i][j] -= factor * A[k][j];
                }
                B[i] -= factor * B[k];
            }
        }
    }
    
    for (uint8_t i = 0; i <= n; i++) {
        spline->M[i] = B[i];
    }
    
    for (uint8_t i = 0; i < n; i++) {
        float h_i = spline->h[i];
        if (fabs(h_i) < 0.0001f) h_i = 0.0001f;
        
        spline->coeffs[i].x_start = x[i];
        spline->coeffs[i].x_end = x[i + 1];
        spline->coeffs[i].h = h_i;
        
        spline->coeffs[i].a = (spline->M[i + 1] - spline->M[i]) / (6.0f * h_i);
        spline->coeffs[i].b = spline->M[i] / 2.0f;
        spline->coeffs[i].c = (y[i + 1] - y[i]) / h_i - (spline->M[i + 1] + 2.0f * spline->M[i]) * h_i / 6.0f;
        spline->coeffs[i].d = y[i];
    }
}

void Spline_Init(CubicSpline* spline, float x[], float y[], uint8_t count) {
    Spline_InitWithBoundary(spline, x, y, count, SPLINE_NATURAL, 0.0f, 0.0f);
}

float Spline_Evaluate(CubicSpline* spline, float x) {
    if (spline == NULL || spline->point_count < 2) {
        return 0.0f;
    }
    
    uint8_t n = spline->point_count - 1;
    
    if (x <= spline->x[0]) {
        float h = spline->h[0];
        if (fabs(h) < 0.0001f) h = 0.0001f;
        
        float dx = x - spline->x[0];
        float M0 = spline->M[0];
        float M1 = spline->M[1];
        float y0 = spline->y[0];
        float y1 = spline->y[1];
        
        float a = (M1 - M0) / (6.0f * h);
        float b = M0 / 2.0f;
        float c = (y1 - y0) / h - (M1 + 2.0f * M0) * h / 6.0f;
        float d = y0;
        
        return d + c * dx + b * dx * dx + a * dx * dx * dx;
    }
    
    if (x >= spline->x[n]) {
        float h = spline->h[n - 1];
        if (fabs(h) < 0.0001f) h = 0.0001f;
        
        float dx = x - spline->x[n - 1];
        float M0 = spline->M[n - 1];
        float M1 = spline->M[n];
        float y0 = spline->y[n - 1];
        float y1 = spline->y[n];
        
        float a = (M1 - M0) / (6.0f * h);
        float b = M0 / 2.0f;
        float c = (y1 - y0) / h - (M1 + 2.0f * M0) * h / 6.0f;
        float d = y0;
        
        return d + c * dx + b * dx * dx + a * dx * dx * dx;
    }
    
    uint8_t i = 0;
    for (i = 0; i < n; i++) {
        if (x >= spline->x[i] && x <= spline->x[i + 1]) {
            break;
        }
    }
    
    if (i >= n) i = n - 1;
    
    float dx = x - spline->coeffs[i].x_start;
    float dx2 = dx * dx;
    float dx3 = dx2 * dx;
    
    return spline->coeffs[i].d + spline->coeffs[i].c * dx + 
           spline->coeffs[i].b * dx2 + spline->coeffs[i].a * dx3;
}

void Spline_GenerateCurve(CubicSpline* spline, SplineCurve* curve, float start_x, float end_x, uint8_t points) {
    if (spline == NULL || curve == NULL || points < 2) {
        return;
    }
    
    if (points > SPLINE_INTERPOLATION_POINTS) {
        points = SPLINE_INTERPOLATION_POINTS;
    }
    
    float step = (end_x - start_x) / (points - 1);
    curve->count = points;
    
    for (uint8_t i = 0; i < points; i++) {
        curve->x[i] = start_x + step * i;
        curve->y[i] = Spline_Evaluate(spline, curve->x[i]);
    }
}

void Spline_PrintCurve(SplineCurve* curve, const char* label) {
    if (curve == NULL || curve->count == 0) {
        printf("No curve data available.\n");
        return;
    }
    
    printf("\n%s\n", label ? label : "Curve Points");
    printf("X          | Y\n");
    printf("-----------|-----------\n");
    
    for (uint8_t i = 0; i < curve->count; i++) {
        printf("%10.2f | %9.2f\n", curve->x[i], curve->y[i]);
    }
}

void DroughtIndex_Init(void) {
    for (uint8_t i = 0; i < NODE_COUNT; i++) {
        NodeInfo* node = NodeManager_GetNodeInfo(i + 1);
        if (node != NULL) {
            node->history_index = 0;
            memset(node->moisture_history, 0, sizeof(node->moisture_history));
        }
    }
}

DroughtLevel DroughtIndex_Calculate(float current_moisture, float avg_moisture, float std_dev) {
    if (std_dev < 0.001f) {
        std_dev = 0.001f;
    }
    
    float spi = (current_moisture - avg_moisture) / std_dev;
    
    if (spi >= 1.0f) {
        return DROUGHT_NONE;
    } else if (spi >= 0.0f) {
        return DROUGHT_NONE;
    } else if (spi >= -1.0f) {
        return DROUGHT_MILD;
    } else if (spi >= -1.5f) {
        return DROUGHT_MODERATE;
    } else if (spi >= -2.0f) {
        return DROUGHT_SEVERE;
    } else {
        return DROUGHT_EXTREME;
    }
}

void DroughtIndex_AddHistory(uint8_t node_id, float moisture_10cm, float moisture_30cm, float moisture_50cm) {
    NodeInfo* node = NodeManager_GetNodeInfo(node_id);
    if (node == NULL) {
        return;
    }
    
    node->moisture_history[node->history_index][DEPTH_10CM] = moisture_10cm;
    node->moisture_history[node->history_index][DEPTH_30CM] = moisture_30cm;
    node->moisture_history[node->history_index][DEPTH_50CM] = moisture_50cm;
    
    node->history_index = (node->history_index + 1) % DROUGHT_INDEX_HISTORY_SIZE;
}

float DroughtIndex_GetAverage(uint8_t node_id, uint8_t depth) {
    NodeInfo* node = NodeManager_GetNodeInfo(node_id);
    if (node == NULL || depth >= SENSOR_COUNT) {
        return 0.0f;
    }
    
    float sum = 0.0f;
    uint8_t count = 0;
    
    for (uint8_t i = 0; i < DROUGHT_INDEX_HISTORY_SIZE; i++) {
        if (node->moisture_history[i][depth] > 0.0f) {
            sum += node->moisture_history[i][depth];
            count++;
        }
    }
    
    if (count == 0) {
        return 50.0f;
    }
    
    return sum / count;
}

float DroughtIndex_GetStdDev(uint8_t node_id, uint8_t depth) {
    NodeInfo* node = NodeManager_GetNodeInfo(node_id);
    if (node == NULL || depth >= SENSOR_COUNT) {
        return 10.0f;
    }
    
    float avg = DroughtIndex_GetAverage(node_id, depth);
    float sum_sq = 0.0f;
    uint8_t count = 0;
    
    for (uint8_t i = 0; i < DROUGHT_INDEX_HISTORY_SIZE; i++) {
        if (node->moisture_history[i][depth] > 0.0f) {
            float diff = node->moisture_history[i][depth] - avg;
            sum_sq += diff * diff;
            count++;
        }
    }
    
    if (count < 2) {
        return 10.0f;
    }
    
    return sqrtf(sum_sq / (count - 1));
}

DroughtLevel DroughtIndex_GetLevel(uint8_t node_id) {
    NodeInfo* node = NodeManager_GetNodeInfo(node_id);
    if (node == NULL || !node->is_active) {
        return DROUGHT_NONE;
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
    
    return DroughtIndex_Calculate(avg_moisture, avg_historical, avg_stddev);
}

void DroughtIndex_Print(DroughtIndex* index) {
    if (index == NULL) {
        return;
    }
    
    printf("\n=== Drought Index ===\n");
    printf("Node ID: %d\n", index->node_id);
    printf("SPI Value: %.2f\n", index->spi_value);
    printf("Drought Level: %s\n", DroughtIndex_GetLevelString(index->level));
    printf("Average Moisture: %.2f%%\n", index->average_moisture);
}

const char* DroughtIndex_GetLevelString(DroughtLevel level) {
    switch (level) {
        case DROUGHT_NONE:
            return "No Drought (Wet/Normal)";
        case DROUGHT_MILD:
            return "Mild Drought";
        case DROUGHT_MODERATE:
            return "Moderate Drought";
        case DROUGHT_SEVERE:
            return "Severe Drought";
        case DROUGHT_EXTREME:
            return "Extreme Drought";
        default:
            return "Unknown";
    }
}
