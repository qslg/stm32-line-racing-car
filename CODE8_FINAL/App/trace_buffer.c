#include "trace_buffer.h"
void trace_reset(trace_buffer_t *b)
{ b->head = b->count = b->read_at = b->remaining = 0; }
void trace_push(trace_buffer_t *b, const trace_sample_t *s)
{
    b->samples[b->head] = *s;
    b->head = (uint16_t)((b->head + 1u) % TRACE_CAPACITY);
    if (b->count < TRACE_CAPACITY) ++b->count;
}
void trace_begin_dump(trace_buffer_t *b)
{
    b->read_at = (uint16_t)((b->head + TRACE_CAPACITY - b->count) % TRACE_CAPACITY);
    b->remaining = b->count;
}
uint8_t trace_pop(trace_buffer_t *b, trace_sample_t *s)
{
    if (!b->remaining) return 0;
    *s = b->samples[b->read_at];
    b->read_at = (uint16_t)((b->read_at + 1u) % TRACE_CAPACITY);
    --b->remaining; return 1;
}
