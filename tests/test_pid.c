#include <assert.h>
#include <stdio.h>
#include "PID.h"
int main(void) {
    PIDController p; PIDConfig c = {2000,3000,500,-100000,100000};
    pid_reset(&p);
    assert(pid_update(&p,&c,1000,100000) == 2300);
    assert(pid_update(&p,&c,2000,200000) == 8000);
    c.kp=0; c.kd=0;
    pid_reset(&p);
    for (int i=0;i<10;++i) pid_update(&p,&c,2000,100000);
    assert(p.integral_term == 6000000);
    pid_reset(&p);
    for (int i=0;i<4;++i) pid_update(&p,&c,2000,250000);
    assert(p.integral_term == 6000000);
    c.ki=0;c.kd=150;pid_reset(&p);
    assert(pid_update(&p,&c,0,15000)==0);
    assert(pid_update(&p,&c,1000,15000)==10000);
    assert(pid_update(&p,&c,2000,30000)==5000);
    c=(PIDConfig){10000,5000,0,-10000,10000};pid_reset(&p);
    for (int i=0;i<1000;++i) assert(pid_update(&p,&c,2000,100000)==10000);
    assert(p.integral_term==0);
    assert(pid_update(&p,&c,0,100000)==0);
    for (int i=0;i<1000;++i) assert(pid_update(&p,&c,-2000,100000)==-10000);
    assert(p.integral_term==0);
    c.kp=0;c.ki=2000;pid_reset(&p);
    for (int i=0;i<100;++i) pid_update(&p,&c,1000,250000);
    assert(p.integral_term==10000000);
    assert(pid_update(&p,&c,-1000,250000)==9500);
    c.output_min=-2000;c.output_max=2000;
    assert(pid_update(&p,&c,0,100000)==2000);
    c.ki=0;assert(pid_update(&p,&c,0,100000)==0);
    c.ki=1;pid_reset(&p);
    for (int i=0;i<1000;++i) pid_update(&p,&c,1000,15000);
    assert(pid_update(&p,&c,0,15000)==15); /* small Ki must accumulate */
    assert(pid_update(&p,&c,0,0)==0 && !p.has_previous);
    assert(pid_update(&p,&c,0,250001)==0);
    assert(pid_update(&p,&c,200001,15000)==0);
    c=(PIDConfig){65535,65535,65535,-100000,100000};pid_reset(&p);
    assert(pid_update(&p,&c,-200000,1)==-100000);
    assert(pid_update(&p,&c,200000,1)==100000);
    puts("Fixed PID: timing, small integral, saturation recovery, limits and overflow bounds passed.");
}
