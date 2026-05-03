#ifndef TYPES_H
#define TYPES_H

#include <stdint.h>
#include "config.h"

typedef struct {
    uint8_t node_id;
    float moisture[SENSOR_COUNT];
    float temperature;
    uint32_t timestamp;
} SensorData;

typedef struct {
    uint8_t preamble;
    uint8_t sync_type;
    uint8_t source_slot;
    uint32_t cycle_counter;
    uint16_t crc;
} SyncPacket;

typedef struct {
    uint8_t preamble;
    uint8_t node_id;
    uint8_t slot_id;
    float moisture_10cm;
    float moisture_30cm;
    float moisture_50cm;
    float temperature;
    uint32_t cycle_counter;
    uint16_t crc;
} LoRaPacket;

#define CALIBRATION_HISTORY_SIZE 20

typedef struct {
    float slope;
    float intercept;
    float temp_coefficient;
    float last_temp;
    
    float raw_history[CALIBRATION_HISTORY_SIZE];
    float temp_history[CALIBRATION_HISTORY_SIZE];
    float ref_history[CALIBRATION_HISTORY_SIZE];
    uint8_t history_index;
    uint8_t history_count;
    
    uint8_t sample_count;
    float temp_sum;
    float reading_sum[SENSOR_COUNT];
    
    float long_term_mean_temp;
    float long_term_mean_reading;
    uint8_t long_term_sample_count;
} CalibrationParams;

typedef struct {
    float x;
    float P;
    float Q;
    float R_base;
    float R_current;
    float residual_threshold;
    float outlier_weight;
    uint8_t outlier_count;
    float residual_history[10];
    uint8_t residual_index;
} KalmanFilter;

typedef struct {
    uint8_t node_id;
    uint8_t slot_id;
    uint8_t is_active;
    SensorData last_data;
    float moisture_history[DROUGHT_INDEX_HISTORY_SIZE][SENSOR_COUNT];
    uint8_t history_index;
} NodeInfo;

typedef struct {
    float a;
    float b;
    float c;
    float d;
    float x_start;
    float x_end;
    float h;
} SplineCoefficient;

typedef enum {
    SPLINE_NATURAL = 0,
    SPLINE_CLAMPED = 1,
    SPLINE_NOT_A_KNOT = 2
} SplineBoundaryType;

typedef struct {
    float x[NODE_COUNT];
    float y[NODE_COUNT];
    float h[NODE_COUNT];
    float M[NODE_COUNT];
    SplineCoefficient coeffs[NODE_COUNT - 1];
    uint8_t point_count;
    SplineBoundaryType boundary_type;
    float slope_start;
    float slope_end;
} CubicSpline;

typedef enum {
    DROUGHT_NONE = 0,
    DROUGHT_MILD = 1,
    DROUGHT_MODERATE = 2,
    DROUGHT_SEVERE = 3,
    DROUGHT_EXTREME = 4
} DroughtLevel;

typedef struct {
    float spi_value;
    DroughtLevel level;
    float average_moisture;
    uint8_t node_id;
} DroughtIndex;

#endif
