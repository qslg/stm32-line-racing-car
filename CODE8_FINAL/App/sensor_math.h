#ifndef SENSOR_MATH_H
#define SENSOR_MATH_H
#include <stdint.h>
#include "control_config.h"

typedef enum {
    SENSOR_IDLE, SENSOR_READ_BLUE, SENSOR_SWEEP_WHITE, SENSOR_READY
} sensor_cal_stage_t;

typedef struct {
    sensor_cal_stage_t stage;
    uint8_t raw, stable, blue, verified, stable_frames;
    uint8_t white_hits[8];
    uint8_t right_channel;
} sensor_math_t;

void sensor_math_reset(sensor_math_t *s);
uint8_t sensor_math_update(sensor_math_t *s, uint8_t raw);
uint8_t sensor_math_align_right(sensor_math_t *s);
uint8_t sensor_math_mask(const sensor_math_t *s);
uint8_t sensor_math_count(uint8_t m);
uint8_t sensor_math_clusters(uint8_t m);
int16_t sensor_math_mask_position(uint8_t m);

#endif
