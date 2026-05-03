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
    uint8_t node_id;
    uint8_t slot_id;
    float moisture_10cm;
    float moisture_30cm;
    float moisture_50cm;
    float temperature;
    uint16_t crc;
} LoRaPacket;

typedef struct {
    float slope;
    float intercept;
    float temp_coefficient;
} CalibrationParams;

typedef struct {
    float x;
    float P;
    float Q;
    float R;
} KalmanFilter;

typedef struct {
    uint8_t node_id;
    uint8_t slot_id;
    uint8_t is_active;
    SensorData last_data;
} NodeInfo;

#endif
