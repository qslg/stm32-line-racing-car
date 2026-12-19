/* Host only. replay_hex.py pipes 12/17 trace slices into the real controller. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "follow_core.h"

int main(void)
{
    int mirror, plan, node, count;
    char name[48];
    while (scanf("%d%d%d%47s%d", &mirror, &plan, &node, name, &count) == 5) {
        follow_t c;
        follow_input_t in = {0};
        int elapsed, mm, mask, pos, yaw, rate, hit = -1, i;
        in.calibrated = in.right_channel = 8;
        in.gyro_ok = 1;
        follow_init(&c, 0);
        c.mirror = (uint8_t)mirror;
        c.grid_plan = (uint8_t)plan;
        assert(follow_start(&c, &in));
        c.step_idx = (uint16_t)node;
        assert(!strcmp(follow_step_name(&c), name));
        c.state = FC_LINE;
        c.reacquiring = 1;
        for (i = 0; i < count; ++i) {
            if (scanf("%d%d%d%d%d%d", &elapsed, &mm, &mask, &pos, &yaw, &rate) != 6) return 2;
            if (hit != -1) continue;
            in.now = (uint32_t)elapsed;
            in.dist_mm = mm;
            in.mask = (uint8_t)mask;
            in.position = (int16_t)pos;
            in.yaw10 = yaw;
            in.gz_dps10 = (int16_t)rate;
            if (!i) c.line_yaw = mirror ? -yaw : yaw;
            follow_step(&c, &in);
            if (c.state != FC_LINE) hit = mm;
        }
        printf("%s %d\n", c.state == FC_LINE ? "open" :
               c.state == FC_PUSH ? "push" : follow_reason_name(c.why), hit);
    }
    return 0;
}
