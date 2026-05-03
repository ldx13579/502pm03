#ifndef SOIL_CLASSIFIER_H
#define SOIL_CLASSIFIER_H

#include <stdint.h>
#include "config.h"
#include "types.h"

typedef struct {
    float moisture_10cm[SOIL_CLASSIFICATION_HISTORY];
    float moisture_30cm[SOIL_CLASSIFICATION_HISTORY];
    float moisture_50cm[SOIL_CLASSIFICATION_HISTORY];
    uint32_t timestamp[SOIL_CLASSIFICATION_HISTORY];
    uint8_t history_index;
    uint8_t history_count;
} SoilTextureHistory;

typedef struct {
    float infiltration_rate;
    float water_holding_capacity;
    float drainage_rate;
    float moisture_variance;
    float depth_gradient_10_30;
    float depth_gradient_30_50;
    float avg_moisture_10cm;
    float avg_moisture_30cm;
    float avg_moisture_50cm;
    float max_moisture;
    float min_moisture;
} SoilTextureFeatures;

typedef struct {
    SoilType type;
    float confidence;
    uint8_t stable_count;
    float wilting_point;
    float field_capacity;
    float saturation;
} SoilClassificationResult;

typedef struct {
    float sand_score;
    float loam_score;
    float clay_score;
} TextureScores;

void SoilClassifier_Init(void);
void SoilClassifier_AddData(float m10, float m30, float m50, uint32_t timestamp);
uint8_t SoilClassifier_HasEnoughData(void);
void SoilClassifier_ExtractFeatures(SoilTextureFeatures* features);
TextureScores SoilClassifier_CalculateScores(SoilTextureFeatures* features);
SoilType SoilClassifier_Classify(TextureScores* scores, float* confidence);
SoilClassificationResult SoilClassifier_GetClassification(void);
void SoilClassifier_UpdateThresholds(SoilType type);

float SoilClassifier_GetWiltingPoint(SoilType type);
float SoilClassifier_GetFieldCapacity(SoilType type);
float SoilClassifier_GetSaturation(SoilType type);
const char* SoilClassifier_GetTypeString(SoilType type);

float SoilClassifier_CalculateInfiltrationRate(float* m10, float* m30, uint8_t count, uint32_t interval_ms);
float SoilClassifier_CalculateDrainageRate(float* moisture, uint8_t count, uint32_t interval_ms);
float SoilClassifier_CalculateVariance(float* values, uint8_t count);
float SoilClassifier_CalculateGradient(float upper, float lower);

void SoilClassifier_PrintFeatures(SoilTextureFeatures* features);
void SoilClassifier_PrintScores(TextureScores* scores);
void SoilClassifier_PrintResult(SoilClassificationResult* result);

SoilType SoilClassifier_RuleBasedClassify(SoilTextureFeatures* features);

#endif
