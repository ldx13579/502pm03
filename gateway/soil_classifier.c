#include "soil_classifier.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

static NodeSoilClassifier node_classifiers[NODE_COUNT];

void SoilClassifier_Init(void) {
    memset(node_classifiers, 0, sizeof(node_classifiers));
    
    for (uint8_t i = 0; i < NODE_COUNT; i++) {
        SoilClassifier_InitForNode(i + 1);
    }
}

void SoilClassifier_InitForNode(uint8_t node_id) {
    if (node_id < 1 || node_id > NODE_COUNT) return;
    
    uint8_t idx = node_id - 1;
    memset(&node_classifiers[idx], 0, sizeof(NodeSoilClassifier));
    
    node_classifiers[idx].node_id = node_id;
    node_classifiers[idx].is_initialized = 1;
    
    node_classifiers[idx].result.type = SOIL_LOAM;
    node_classifiers[idx].result.confidence = 0.0f;
    node_classifiers[idx].result.stable_count = 0;
    
    node_classifiers[idx].result.wilting_point = LOAM_WILTING_POINT;
    node_classifiers[idx].result.field_capacity = LOAM_FIELD_CAPACITY;
    node_classifiers[idx].result.saturation = LOAM_SATURATION;
    
    node_classifiers[idx].result.weighted_wilting_point = LOAM_WILTING_POINT;
    node_classifiers[idx].result.weighted_field_capacity = LOAM_FIELD_CAPACITY;
    node_classifiers[idx].result.weighted_saturation = LOAM_SATURATION;
    
    node_classifiers[idx].result.confidence_index = 0;
    node_classifiers[idx].result.total_confidence = 0.0f;
    memset(node_classifiers[idx].result.confidence_history, 0, sizeof(node_classifiers[idx].result.confidence_history));
}

uint8_t SoilClassifier_HasEnoughData(uint8_t node_id) {
    if (node_id < 1 || node_id > NODE_COUNT) return 0;
    
    uint8_t idx = node_id - 1;
    return (node_classifiers[idx].history.history_count >= INFILTRATION_RATE_WINDOW * 2);
}

void SoilClassifier_AddData(uint8_t node_id, float m10, float m30, float m50, uint32_t timestamp) {
    if (node_id < 1 || node_id > NODE_COUNT) return;
    
    uint8_t idx = node_id - 1;
    
    if (!node_classifiers[idx].is_initialized) {
        SoilClassifier_InitForNode(node_id);
    }
    
    SoilTextureHistory* history = &node_classifiers[idx].history;
    SoilClassificationResult* result = &node_classifiers[idx].result;
    
    uint8_t hist_idx = history->history_index;
    
    history->moisture_10cm[hist_idx] = m10;
    history->moisture_30cm[hist_idx] = m30;
    history->moisture_50cm[hist_idx] = m50;
    history->timestamp[hist_idx] = timestamp;
    
    history->history_index = (history->history_index + 1) % SOIL_CLASSIFICATION_HISTORY;
    
    if (history->history_count < SOIL_CLASSIFICATION_HISTORY) {
        history->history_count++;
    }
    
    if (SoilClassifier_HasEnoughData(node_id)) {
        SoilTextureFeatures features;
        SoilClassifier_ExtractFeatures(node_id, &features);
        
        TextureScores scores = SoilClassifier_CalculateScores(&features);
        
        float confidence;
        SoilType new_type = SoilClassifier_Classify(&scores, &confidence);
        
        if (new_type == result->type) {
            result->stable_count++;
        } else {
            result->stable_count = 1;
        }
        
        if (confidence >= CLASSIFIER_MIN_CONFIDENCE_FOR_UPDATE) {
            SoilClassifier_UpdateWeightedThresholds(node_id, new_type, confidence);
        }
        
        if (result->stable_count >= 3) {
            result->type = new_type;
            result->confidence = confidence;
            SoilClassifier_UpdateThresholds(node_id, new_type, confidence);
        }
    }
}

void SoilClassifier_ExtractFeatures(uint8_t node_id, SoilTextureFeatures* features) {
    if (features == NULL) return;
    if (node_id < 1 || node_id > NODE_COUNT) return;
    
    uint8_t idx = node_id - 1;
    SoilTextureHistory* history = &node_classifiers[idx].history;
    
    memset(features, 0, sizeof(SoilTextureFeatures));
    
    uint8_t count = history->history_count;
    if (count > SOIL_CLASSIFICATION_HISTORY) count = SOIL_CLASSIFICATION_HISTORY;
    if (count < INFILTRATION_RATE_WINDOW) return;
    
    uint8_t start_idx;
    if (history->history_index >= count) {
        start_idx = history->history_index - count;
    } else {
        start_idx = SOIL_CLASSIFICATION_HISTORY - (count - history->history_index);
    }
    
    float sum_10 = 0.0f, sum_30 = 0.0f, sum_50 = 0.0f;
    float max_m = 0.0f, min_m = 100.0f;
    
    for (uint8_t i = 0; i < count; i++) {
        uint8_t hist_idx = (start_idx + i) % SOIL_CLASSIFICATION_HISTORY;
        
        sum_10 += history->moisture_10cm[hist_idx];
        sum_30 += history->moisture_30cm[hist_idx];
        sum_50 += history->moisture_50cm[hist_idx];
        
        float avg = (history->moisture_10cm[hist_idx] + 
                     history->moisture_30cm[hist_idx] + 
                     history->moisture_50cm[hist_idx]) / 3.0f;
        if (avg > max_m) max_m = avg;
        if (avg < min_m) min_m = avg;
    }
    
    features->avg_moisture_10cm = sum_10 / count;
    features->avg_moisture_30cm = sum_30 / count;
    features->avg_moisture_50cm = sum_50 / count;
    features->max_moisture = max_m;
    features->min_moisture = min_m;
    
    features->depth_gradient_10_30 = features->avg_moisture_30cm - features->avg_moisture_10cm;
    features->depth_gradient_30_50 = features->avg_moisture_50cm - features->avg_moisture_30cm;
    
    uint8_t window = INFILTRATION_RATE_WINDOW;
    if (count < window) window = count;
    
    uint32_t interval_ms = 30 * 60 * 1000;
    
    features->infiltration_rate = SoilClassifier_CalculateInfiltrationRate(
        history->moisture_10cm, history->moisture_30cm, window, interval_ms);
    
    features->drainage_rate = SoilClassifier_CalculateDrainageRate(
        history->moisture_10cm, count, interval_ms);
    
    float all_moisture[SOIL_CLASSIFICATION_HISTORY * 3];
    uint8_t all_count = 0;
    
    for (uint8_t i = 0; i < count; i++) {
        uint8_t hist_idx = (start_idx + i) % SOIL_CLASSIFICATION_HISTORY;
        all_moisture[all_count++] = history->moisture_10cm[hist_idx];
        all_moisture[all_count++] = history->moisture_30cm[hist_idx];
        all_moisture[all_count++] = history->moisture_50cm[hist_idx];
    }
    
    features->moisture_variance = SoilClassifier_CalculateVariance(all_moisture, all_count);
    
    float total_water = features->avg_moisture_10cm + 
                       features->avg_moisture_30cm + 
                       features->avg_moisture_50cm;
    features->water_holding_capacity = total_water / 3.0f;
}

void SoilClassifier_UpdateWeightedThresholds(uint8_t node_id, SoilType new_type, float confidence) {
    if (node_id < 1 || node_id > NODE_COUNT) return;
    
    uint8_t idx = node_id - 1;
    SoilClassificationResult* result = &node_classifiers[idx].result;
    
    float target_wp = SoilClassifier_GetWiltingPoint(new_type);
    float target_fc = SoilClassifier_GetFieldCapacity(new_type);
    float target_sat = SoilClassifier_GetSaturation(new_type);
    
    float weight = confidence * CLASSIFIER_CONFIDENCE_WEIGHT_ALPHA;
    float old_weight = 1.0f - weight;
    
    result->weighted_wilting_point = 
        result->weighted_wilting_point * old_weight + target_wp * weight;
    result->weighted_field_capacity = 
        result->weighted_field_capacity * old_weight + target_fc * weight;
    result->weighted_saturation = 
        result->weighted_saturation * old_weight + target_sat * weight;
    
    result->confidence_history[result->confidence_index] = confidence;
    result->confidence_index = (result->confidence_index + 1) % 10;
    
    float total_conf = 0.0f;
    for (uint8_t i = 0; i < 10; i++) {
        total_conf += result->confidence_history[i];
    }
    result->total_confidence = total_conf;
}

float SoilClassifier_GetWeightedWiltingPoint(uint8_t node_id) {
    if (node_id < 1 || node_id > NODE_COUNT) return LOAM_WILTING_POINT;
    return node_classifiers[node_id - 1].result.weighted_wilting_point;
}

float SoilClassifier_GetWeightedFieldCapacity(uint8_t node_id) {
    if (node_id < 1 || node_id > NODE_COUNT) return LOAM_FIELD_CAPACITY;
    return node_classifiers[node_id - 1].result.weighted_field_capacity;
}

float SoilClassifier_GetWeightedSaturation(uint8_t node_id) {
    if (node_id < 1 || node_id > NODE_COUNT) return LOAM_SATURATION;
    return node_classifiers[node_id - 1].result.weighted_saturation;
}

float SoilClassifier_CalculateInfiltrationRate(float* m10, float* m30, uint8_t count, uint32_t interval_ms) {
    if (count < 2) return 0.0f;
    
    float total_diff_10 = 0.0f;
    float total_diff_30 = 0.0f;
    uint8_t valid_count = 0;
    
    for (uint8_t i = 1; i < count; i++) {
        float diff_10 = m10[i] - m10[i - 1];
        float diff_30 = m30[i] - m30[i - 1];
        
        if (diff_10 > 0.1f || diff_30 > 0.1f) {
            total_diff_10 += diff_10;
            total_diff_30 += diff_30;
            valid_count++;
        }
    }
    
    if (valid_count == 0) return 0.0f;
    
    float interval_hours = (float)interval_ms / (1000.0f * 3600.0f);
    float avg_infiltration_10 = total_diff_10 / valid_count;
    float avg_infiltration_30 = total_diff_30 / valid_count;
    
    return (avg_infiltration_10 + avg_infiltration_30) / (2.0f * interval_hours);
}

float SoilClassifier_CalculateDrainageRate(float* moisture, uint8_t count, uint32_t interval_ms) {
    if (count < 2) return 0.0f;
    
    float total_drainage = 0.0f;
    uint8_t valid_count = 0;
    
    for (uint8_t i = 1; i < count; i++) {
        float diff = moisture[i - 1] - moisture[i];
        if (diff > 0.0f) {
            total_drainage += diff;
            valid_count++;
        }
    }
    
    if (valid_count == 0) return 0.0f;
    
    float interval_hours = (float)interval_ms / (1000.0f * 3600.0f);
    return total_drainage / (valid_count * interval_hours);
}

float SoilClassifier_CalculateVariance(float* values, uint8_t count) {
    if (count < 2) return 0.0f;
    
    float sum = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        sum += values[i];
    }
    float mean = sum / count;
    
    float sum_sq = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        float diff = values[i] - mean;
        sum_sq += diff * diff;
    }
    
    return sum_sq / (count - 1);
}

float SoilClassifier_CalculateGradient(float upper, float lower) {
    return lower - upper;
}

TextureScores SoilClassifier_CalculateScores(SoilTextureFeatures* features) {
    TextureScores scores = {0.0f, 0.0f, 0.0f};
    
    if (features->water_holding_capacity <= 0.0f) {
        scores.loam_score = 1.0f;
        return scores;
    }
    
    float whc = features->water_holding_capacity;
    float inf_rate = features->infiltration_rate;
    float drain_rate = features->drainage_rate;
    float variance = features->moisture_variance;
    float grad_10_30 = fabs(features->depth_gradient_10_30);
    
    if (whc < 20.0f) {
        scores.sand_score += 1.0f;
    } else if (whc < 30.0f) {
        scores.sand_score += 0.5f;
        scores.loam_score += 0.5f;
    } else if (whc < 40.0f) {
        scores.loam_score += 1.0f;
    } else {
        scores.clay_score += 1.0f;
    }
    
    if (inf_rate > 5.0f) {
        scores.sand_score += 0.8f;
    } else if (inf_rate > 2.0f) {
        scores.loam_score += 0.6f;
    } else if (inf_rate > 0.0f) {
        scores.clay_score += 0.5f;
    }
    
    if (drain_rate > 3.0f) {
        scores.sand_score += 0.7f;
    } else if (drain_rate > 1.0f) {
        scores.loam_score += 0.5f;
    } else {
        scores.clay_score += 0.6f;
    }
    
    if (variance > 30.0f) {
        scores.sand_score += 0.6f;
    } else if (variance > 15.0f) {
        scores.loam_score += 0.5f;
    } else {
        scores.clay_score += 0.4f;
    }
    
    if (grad_10_30 > 15.0f) {
        scores.sand_score += 0.4f;
    } else if (grad_10_30 > 8.0f) {
        scores.loam_score += 0.3f;
    } else {
        scores.clay_score += 0.3f;
    }
    
    if (features->avg_moisture_10cm < 20.0f) {
        scores.sand_score += 0.3f;
    } else if (features->avg_moisture_10cm < 35.0f) {
        scores.loam_score += 0.3f;
    } else {
        scores.clay_score += 0.3f;
    }
    
    return scores;
}

SoilType SoilClassifier_Classify(TextureScores* scores, float* confidence) {
    float total = scores->sand_score + scores->loam_score + scores->clay_score;
    
    if (total < 0.1f) {
        *confidence = 0.0f;
        return SOIL_UNKNOWN;
    }
    
    float sand_norm = scores->sand_score / total;
    float loam_norm = scores->loam_score / total;
    float clay_norm = scores->clay_score / total;
    
    *confidence = 0.0f;
    SoilType result = SOIL_UNKNOWN;
    
    if (sand_norm > loam_norm && sand_norm > clay_norm) {
        result = SOIL_SAND;
        *confidence = sand_norm;
    } else if (loam_norm > sand_norm && loam_norm > clay_norm) {
        result = SOIL_LOAM;
        *confidence = loam_norm;
    } else if (clay_norm > sand_norm && clay_norm > loam_norm) {
        result = SOIL_CLAY;
        *confidence = clay_norm;
    } else {
        result = SOIL_LOAM;
        *confidence = loam_norm;
    }
    
    return result;
}

SoilType SoilClassifier_RuleBasedClassify(SoilTextureFeatures* features) {
    float whc = features->water_holding_capacity;
    
    if (whc < 15.0f) {
        return SOIL_SAND;
    } else if (whc < 30.0f) {
        if (features->infiltration_rate > 3.0f) {
            return SOIL_SAND;
        } else {
            return SOIL_LOAM;
        }
    } else if (whc < 45.0f) {
        return SOIL_LOAM;
    } else {
        return SOIL_CLAY;
    }
}

SoilClassificationResult SoilClassifier_GetClassification(uint8_t node_id) {
    if (node_id < 1 || node_id > NODE_COUNT) {
        SoilClassificationResult empty;
        memset(&empty, 0, sizeof(empty));
        empty.type = SOIL_LOAM;
        empty.wilting_point = LOAM_WILTING_POINT;
        empty.field_capacity = LOAM_FIELD_CAPACITY;
        empty.saturation = LOAM_SATURATION;
        return empty;
    }
    
    return node_classifiers[node_id - 1].result;
}

void SoilClassifier_UpdateThresholds(uint8_t node_id, SoilType type, float confidence) {
    if (node_id < 1 || node_id > NODE_COUNT) return;
    
    SoilClassificationResult* result = &node_classifiers[node_id - 1].result;
    
    switch (type) {
        case SOIL_SAND:
            result->wilting_point = SAND_WILTING_POINT;
            result->field_capacity = SAND_FIELD_CAPACITY;
            result->saturation = SAND_SATURATION;
            break;
        case SOIL_LOAM:
            result->wilting_point = LOAM_WILTING_POINT;
            result->field_capacity = LOAM_FIELD_CAPACITY;
            result->saturation = LOAM_SATURATION;
            break;
        case SOIL_CLAY:
            result->wilting_point = CLAY_WILTING_POINT;
            result->field_capacity = CLAY_FIELD_CAPACITY;
            result->saturation = CLAY_SATURATION;
            break;
        default:
            result->wilting_point = LOAM_WILTING_POINT;
            result->field_capacity = LOAM_FIELD_CAPACITY;
            result->saturation = LOAM_SATURATION;
            break;
    }
}

float SoilClassifier_GetWiltingPoint(SoilType type) {
    switch (type) {
        case SOIL_SAND: return SAND_WILTING_POINT;
        case SOIL_LOAM: return LOAM_WILTING_POINT;
        case SOIL_CLAY: return CLAY_WILTING_POINT;
        default: return LOAM_WILTING_POINT;
    }
}

float SoilClassifier_GetFieldCapacity(SoilType type) {
    switch (type) {
        case SOIL_SAND: return SAND_FIELD_CAPACITY;
        case SOIL_LOAM: return LOAM_FIELD_CAPACITY;
        case SOIL_CLAY: return CLAY_FIELD_CAPACITY;
        default: return LOAM_FIELD_CAPACITY;
    }
}

float SoilClassifier_GetSaturation(SoilType type) {
    switch (type) {
        case SOIL_SAND: return SAND_SATURATION;
        case SOIL_LOAM: return LOAM_SATURATION;
        case SOIL_CLAY: return CLAY_SATURATION;
        default: return LOAM_SATURATION;
    }
}

const char* SoilClassifier_GetTypeString(SoilType type) {
    switch (type) {
        case SOIL_SAND: return "Sand (Sandy Soil)";
        case SOIL_LOAM: return "Loam (Loamy Soil)";
        case SOIL_CLAY: return "Clay (Clayey Soil)";
        case SOIL_UNKNOWN: return "Unknown";
        default: return "Unknown";
    }
}

void SoilClassifier_PrintFeatures(SoilTextureFeatures* features) {
    if (features == NULL) return;
    
    printf("\n=== Soil Texture Features ===\n");
    printf("Water Holding Capacity: %.2f%%\n", features->water_holding_capacity);
    printf("Infiltration Rate: %.2f %%/hour\n", features->infiltration_rate);
    printf("Drainage Rate: %.2f %%/hour\n", features->drainage_rate);
    printf("Moisture Variance: %.2f\n", features->moisture_variance);
    printf("\nDepth Gradients:\n");
    printf("  10cm -> 30cm: %.2f%%\n", features->depth_gradient_10_30);
    printf("  30cm -> 50cm: %.2f%%\n", features->depth_gradient_30_50);
    printf("\nAverage Moisture:\n");
    printf("  10cm: %.2f%%\n", features->avg_moisture_10cm);
    printf("  30cm: %.2f%%\n", features->avg_moisture_30cm);
    printf("  50cm: %.2f%%\n", features->avg_moisture_50cm);
    printf("Moisture Range: %.2f%% - %.2f%%\n", features->min_moisture, features->max_moisture);
}

void SoilClassifier_PrintScores(TextureScores* scores) {
    if (scores == NULL) return;
    
    float total = scores->sand_score + scores->loam_score + scores->clay_score;
    
    printf("\n=== Texture Classification Scores ===\n");
    printf("Sand Score:  %.2f (%.1f%%)\n", scores->sand_score, 
           total > 0 ? (scores->sand_score / total) * 100 : 0);
    printf("Loam Score:  %.2f (%.1f%%)\n", scores->loam_score,
           total > 0 ? (scores->loam_score / total) * 100 : 0);
    printf("Clay Score:  %.2f (%.1f%%)\n", scores->clay_score,
           total > 0 ? (scores->clay_score / total) * 100 : 0);
}

void SoilClassifier_PrintResult(SoilClassificationResult* result) {
    if (result == NULL) return;
    
    printf("\n=== Soil Classification Result ===\n");
    printf("Soil Type: %s\n", SoilClassifier_GetTypeString(result->type));
    printf("Confidence: %.1f%%\n", result->confidence * 100);
    printf("Stable Count: %d\n", result->stable_count);
    printf("\nFixed Thresholds (after 3 stable):\n");
    printf("  Wilting Point:  %.1f%%\n", result->wilting_point);
    printf("  Field Capacity: %.1f%%\n", result->field_capacity);
    printf("  Saturation:     %.1f%%\n", result->saturation);
    
    printf("\nWeighted Thresholds (real-time):\n");
    printf("  Wilting Point:  %.1f%%\n", result->weighted_wilting_point);
    printf("  Field Capacity: %.1f%%\n", result->weighted_field_capacity);
    printf("  Saturation:     %.1f%%\n", result->weighted_saturation);
    
    printf("\nAvailable Water Range (weighted): %.1f%% - %.1f%%\n",
           result->weighted_wilting_point, result->weighted_field_capacity);
}

void SoilClassifier_PrintAllNodes(void) {
    printf("\n========================================\n");
    printf("    Soil Classification - All Nodes\n");
    printf("========================================\n");
    
    for (uint8_t i = 0; i < NODE_COUNT; i++) {
        uint8_t node_id = i + 1;
        NodeSoilClassifier* cls = &node_classifiers[i];
        
        if (!cls->is_initialized) {
            printf("\nNode %d: Not initialized\n", node_id);
            continue;
        }
        
        printf("\n--- Node %d ---\n", node_id);
        printf("  Soil Type: %s\n", SoilClassifier_GetTypeString(cls->result.type));
        printf("  Confidence: %.1f%%\n", cls->result.confidence * 100);
        printf("  Data Points: %d\n", cls->history.history_count);
        
        printf("\n  Weighted Thresholds:\n");
        printf("    WP:  %.1f%%\n", cls->result.weighted_wilting_point);
        printf("    FC:  %.1f%%\n", cls->result.weighted_field_capacity);
        printf("    Sat: %.1f%%\n", cls->result.weighted_saturation);
    }
}
