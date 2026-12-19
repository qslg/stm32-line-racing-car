#ifndef TRACE_BUFFER_H
#define TRACE_BUFFER_H
#include <stdint.h>
#define TRACE_CAPACITY 600u
typedef struct {
    uint32_t t;
    int32_t yaw10;
    int16_t left, right;
    uint16_t dt;
    int8_t position;
    uint8_t mask, state, gyro_ok, raw, node;
} trace_sample_t;
typedef struct {
    trace_sample_t samples[TRACE_CAPACITY];
    uint16_t head, count, read_at, remaining;
} trace_buffer_t;
void trace_reset(trace_buffer_t *b);
void trace_push(trace_buffer_t *b, const trace_sample_t *s);
void trace_begin_dump(trace_buffer_t *b);
uint8_t trace_pop(trace_buffer_t *b, trace_sample_t *s);
#endif
