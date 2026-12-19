/* Host-only. gcc -std=c99 -Wall -Wextra tests/gyro_diag_test.c -o Objects/gyro_test.exe */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../App/gyro_diag.h"

static void trajectory(int goal, uint32_t start)
{
    gyro_run_t g;
    int32_t count = 0;
    gyro_begin(&g,start,goal);
    for (uint32_t ms=0; ms<6000; ms+=10) {
        uint32_t now=start+ms;
        if (ms%200==0) g.link=now;
        const char *reason=gyro_step(&g,now,count,count,0,0,1);
        if (reason) {
            assert(!strcmp(reason,"cutoff"));
            assert(gyro_mm(count,count)>=goal-22 && gyro_mm(count,count)<goal-17);
            assert(g.left<250);
            return;
        }
        assert(g.left==g.right && g.left>=230 && g.left<=350);
        if (ms<=240) assert(g.left==230+(int32_t)ms/2);
        count+=g.left*VEL_TARGET_AT_1000/1000;
    }
    assert(0);
}

int main(void)
{
    gyro_run_t g;
    assert(gyro_goal("HUU")==300 && gyro_goal("HWW")==500 && gyro_goal("HYY")==1000);
    assert(!gyro_goal("H") && !gyro_goal("HU") && !gyro_goal("HUW") && !gyro_goal("HUUU"));
    trajectory(300,0); trajectory(500,100); trajectory(1000,UINT32_MAX-50);
    gyro_begin(&g,0,300);
    assert(!gyro_step(&g,10,10,10,40,90,1) && g.left>g.right);
    assert(!gyro_step(&g,20,20,20,-40,-90,1) && g.left<g.right);
    assert(g.peak==40);
#define CHECK(expected,t,l,r,y,z,ok) do { gyro_begin(&g,0,300); \
    assert(!strcmp(gyro_step(&g,t,l,r,y,z,ok),expected)); } while(0)
    CHECK("stallL",160,0,230,0,0,1);
    CHECK("stallR",160,230,0,0,0,1);
    CHECK("imu",10,0,0,0,0,0);
    CHECK("yaw",10,0,0,-180,0,1);
    CHECK("yaw",10,0,0,0,1401,1);
    CHECK("reverse",20,-16,10,0,0,1);
    CHECK("split",150,520,20,0,0,1);
    CHECK("link",700,1400,1400,0,0,1);
    gyro_begin(&g,0,300); g.link=3000;
    assert(!strcmp(gyro_step(&g,3000,100,100,0,0,1),"timeout"));
    puts("PASS distances, rollover, ramp, steering and stop guards");
    return 0;
}
