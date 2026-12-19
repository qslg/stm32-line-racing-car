#ifndef RACE_PROFILE_H
#define RACE_PROFILE_H
#include <stdint.h>

typedef struct {
    uint8_t blue, right_channel;
    uint8_t mirror, grid_plan, shortcut_en, free_follow, arc_en, fast_mode;
    int16_t base, sprint_pwm, pivot_pwm;
    uint16_t advance_ms;
    int16_t line_kp, line_kd, line_knl, line_kgz;
} race_profile_t;

uint8_t race_profile_load(race_profile_t *profile);
uint8_t race_profile_save(const race_profile_t *profile);
uint8_t race_reset_button(void);

#endif
