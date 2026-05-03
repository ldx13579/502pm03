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

#define MAX_CALIBRATION_SAMPLES 20

typedef struct {
    float raw_moisture[MAX_CALIBRATION_SAMPLES];
    float temperature[MAX_CALIBRATION_SAMPLES];
    float reference_moisture[MAX_CALIBRATION_SAMPLES];
    uint8_t sample_count;
    
    float slope;
    float intercept;
    float temp_coefficient;
    float last_temp;
    float avg_temp_constant;
    uint8_t is_temp_stable;
} CalibrationParams;

typedef struct {
    float x;
    float P;
    float Q;
    float R;
    float residual_threshold;
    float outlier_weight;
    uint8_t outlier_count;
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
    float M;
} SplineCoefficient;

#define MAX_SPLINE_NODES 16

typedef struct {
    float position[MAX_SPLINE_NODES];
    float value[MAX_SPLINE_NODES];
    float M[MAX_SPLINE_NODES];
    SplineCoefficient coeffs[MAX_SPLINE_NODES - 1];
    uint8_t point_count;
    uint8_t is_initialized;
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
