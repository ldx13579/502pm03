#ifndef DATA_INTERPOLATION_H
#define DATA_INTERPOLATION_H

#include <stdint.h>
#include "config.h"
#include "types.h"

#define INTERPOLATION_POINTS 50
#define MAX_DEPTH 60.0f

typedef struct {
    float depth;
    float moisture;
} InterpolationPoint;

typedef struct {
    InterpolationPoint vertical_profile[INTERPOLATION_POINTS];
    uint8_t point_count;
    float min_moisture;
    float max_moisture;
} VerticalDroughtProfile;

typedef struct {
    float position[NODE_COUNT];
    float moisture_10cm[NODE_COUNT];
    float moisture_30cm[NODE_COUNT];
    float moisture_50cm[NODE_COUNT];
    uint8_t node_count;
} HorizontalWaterPotential;

void Interpolation_Init(void);
float Interpolation_Linear(float x1, float y1, float x2, float y2, float x);
float Interpolation_Cubic(float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3, float x);
void Interpolation_GenerateVerticalProfile(uint8_t node_id, VerticalDroughtProfile* profile);
void Interpolation_GenerateHorizontalProfile(HorizontalWaterPotential* profile);
void Interpolation_PrintVerticalProfile(VerticalDroughtProfile* profile);
void Interpolation_PrintHorizontalProfile(HorizontalWaterPotential* profile);
float Interpolation_CalculateWaterPotential(float moisture, float temperature);

#endif
