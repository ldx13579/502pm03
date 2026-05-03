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
    float water_potential_10cm[NODE_COUNT];
    float water_potential_30cm[NODE_COUNT];
    float water_potential_50cm[NODE_COUNT];
    uint8_t node_count;
    CubicSpline spline_10cm;
    CubicSpline spline_30cm;
    CubicSpline spline_50cm;
} HorizontalWaterPotential;

typedef struct {
    float x[SPLINE_INTERPOLATION_POINTS];
    float y[SPLINE_INTERPOLATION_POINTS];
    uint8_t count;
} SplineCurve;

void Interpolation_Init(void);
float Interpolation_Linear(float x1, float y1, float x2, float y2, float x);
float Interpolation_Cubic(float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3, float x);
void Interpolation_GenerateVerticalProfile(uint8_t node_id, VerticalDroughtProfile* profile);
void Interpolation_GenerateHorizontalProfile(HorizontalWaterPotential* profile);
void Interpolation_PrintVerticalProfile(VerticalDroughtProfile* profile);
void Interpolation_PrintHorizontalProfile(HorizontalWaterPotential* profile);
float Interpolation_CalculateWaterPotential(float moisture, float temperature);

void Spline_Init(CubicSpline* spline, float x[], float y[], uint8_t count);
void Spline_InitWithBoundary(CubicSpline* spline, float x[], float y[], uint8_t count,
                                SplineBoundaryType boundary_type, float slope_start, float slope_end);
float Spline_Evaluate(CubicSpline* spline, float x);
void Spline_GenerateCurve(CubicSpline* spline, SplineCurve* curve, float start_x, float end_x, uint8_t points);
void Spline_PrintCurve(SplineCurve* curve, const char* label);
float Spline_GetSecondDerivative(CubicSpline* spline, uint8_t index);
float Spline_GetSlope(CubicSpline* spline, float x);

void DroughtIndex_Init(void);
DroughtLevel DroughtIndex_Calculate(float current_moisture, float avg_moisture, float std_dev);
void DroughtIndex_AddHistory(uint8_t node_id, float moisture_10cm, float moisture_30cm, float moisture_50cm);
float DroughtIndex_GetAverage(uint8_t node_id, uint8_t depth);
float DroughtIndex_GetStdDev(uint8_t node_id, uint8_t depth);
DroughtLevel DroughtIndex_GetLevel(uint8_t node_id);
void DroughtIndex_Print(DroughtIndex* index);
const char* DroughtIndex_GetLevelString(DroughtLevel level);

#endif
