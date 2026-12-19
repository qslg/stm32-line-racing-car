#ifndef GYRO_DIAG_H
#define GYRO_DIAG_H
#include <stdint.h>
#include "control_config.h"

/* Standalone straight test. Physical wheels, no course mirror or line input.
 * yaw positive = left. All angles in 0.1 deg, rates in 0.1 deg/s. */
typedef struct {
    uint32_t start, link, move_l, move_r, stop_at, report;
    int32_t goal, prev_l, prev_r, peak;
    int16_t left, right;
    const char *reason;
} gyro_run_t;

static int32_t gyro_goal(const char *s)
{
    /* Avoid single-byte motor commands even if the '!' prefix is lost. */
    if (s[0]!='H' || !s[1] || s[1]!=s[2] || s[3]) return 0;
    return s[1]=='U' ? 300 : s[1]=='W' ? 500 : s[1]=='Y' ? 1000 : 0;
}

static void gyro_begin(gyro_run_t *g, uint32_t now, int32_t goal)
{
    gyro_run_t init = {0};
    *g = init;
    g->start = g->link = g->move_l = g->move_r = g->report = now;
    g->goal = goal;
}

static int32_t gyro_mm(int32_t l, int32_t r)
{
    return (l+r)*5 / ENC_TICKS_PER_CM;
}

static const char *gyro_step(gyro_run_t *g, uint32_t now, int32_t l, int32_t r,
                             int32_t yaw, int32_t rate, uint8_t ok)
{
    uint32_t elapsed = now - g->start;
    int32_t remain = g->goal - gyro_mm(l,r);
    int32_t speed, correction, magnitude = yaw < 0 ? -yaw : yaw;
    if (magnitude > g->peak) g->peak = magnitude;
    if (!ok) return "imu";
    if (now - g->link >= 700u) return "link";
    if (elapsed >= 1500u + (uint32_t)g->goal * 5u) return "timeout";
    if (magnitude >= 180 || rate > 1400 || rate < -1400) return "yaw";
    if (l < -15 || r < -15) return "reverse";
    if (l - g->prev_l >= 12) { g->prev_l=l; g->move_l=now; }
    if (r - g->prev_r >= 12) { g->prev_r=r; g->move_r=now; }
    if (now - g->move_l >= 160u) return "stallL";
    if (now - g->move_r >= 160u) return "stallR";
    if (l-r > 480 || r-l > 480) return "split";
    /* Taper over the final 120 mm. Allow for coast, then measure actual roll. */
    if (remain <= 22) return "cutoff";
    speed = elapsed < 240u ? 230 + (int32_t)elapsed / 2 : 350;
    if (speed > 230 + remain - 22) speed = 230 + remain - 22;
    correction = yaw * 4 / 5 + rate / 14;
    if (correction > 75) correction = 75;
    if (correction < -75) correction = -75;
    g->left = (int16_t)(speed + correction);
    g->right = (int16_t)(speed - correction);
    return 0;
}
#endif
