#include "sensor_math.h"
#include <string.h>

void sensor_math_reset(sensor_math_t *s)
{
    memset(s, 0, sizeof(*s));
    s->stage = SENSOR_READ_BLUE;
}

uint8_t sensor_math_count(uint8_t mask)
{
    uint8_t count = 0;
    while (mask) {
        count += mask & 1u;
        mask >>= 1;
    }
    return count;
}

uint8_t sensor_math_clusters(uint8_t mask)
{
    return sensor_math_count((uint8_t)(mask & (uint8_t)~(mask << 1)));
}

int16_t sensor_math_mask_position(uint8_t mask)
{
    uint8_t i, count = 0;
    int16_t sum = 0;
    for (i = 0; i < 8u; ++i) {
        if (mask & (1u << i)) {
            sum += 70 - 20 * i;
            ++count;
        }
    }
    return count ? (int16_t)(sum / count) : 0;
}

uint8_t sensor_math_mask(const sensor_math_t *s)
{
    uint8_t i, flipped = 0;
    uint8_t mask = (uint8_t)((s->stable ^ s->blue) & s->verified);
    if (s->right_channel != 8u) return mask;
    for (i = 0; i < 8u; ++i) {
        flipped = (uint8_t)((flipped << 1) | (mask & 1u));
        mask >>= 1;
    }
    return flipped;
}

uint8_t sensor_math_update(sensor_math_t *s, uint8_t raw)
{
    uint8_t i, different;
    /* 每路独立双帧消抖 */
    s->stable ^= (uint8_t)((raw ^ s->stable) & ~(raw ^ s->raw));
    if (raw != s->raw) s->stable_frames = 0;
    s->raw = raw;
    if (s->stable_frames < SENSOR_BLUE_FRAMES) ++s->stable_frames;

    if (s->stage == SENSOR_READ_BLUE && s->stable_frames == SENSOR_BLUE_FRAMES) {
        s->blue = raw;
        s->stage = SENSOR_SWEEP_WHITE;
    } else if (s->stage == SENSOR_SWEEP_WHITE) {
        different = (uint8_t)(raw ^ s->blue);
        for (i = 0; i < 8u; ++i) {
            uint8_t bit = (uint8_t)(1u << i);
            if (s->verified & bit) continue;
            if (!(different & bit)) s->white_hits[i] = 0;
            else if (++s->white_hits[i] >= SENSOR_WHITE_FRAMES) s->verified |= bit;
        }
        if (s->verified == 0xFFu) s->stage = SENSOR_READY;
    }
    return sensor_math_mask(s);
}

/* 放宽右侧标定：只要最右 1~2 路压白即可秒识别，不再苛求单路纹丝不动 */
uint8_t sensor_math_align_right(sensor_math_t *s)
{
    uint8_t white = (uint8_t)(s->stable ^ s->blue);
    if (s->stage != SENSOR_READY || s->stable_frames < 2u) return 0;
    if ((white & 0x01u) && !(white & 0xFCu)) s->right_channel = 1;
    else if ((white & 0x80u) && !(white & 0x3Fu)) s->right_channel = 8;
    else return 0;
    return s->right_channel;
}
