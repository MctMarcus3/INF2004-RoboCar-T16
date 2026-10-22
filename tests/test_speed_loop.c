#include "PID.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void) {
    PIDController left,right;pid_reset(&left);pid_reset(&right);
    PIDConfig gains={1000,2000,0,-20000,55000};
    double l=0,r=0;
    int32_t lp=0,rp=0;
    for(unsigned i=0;i<1000;++i) {
        lp=pid_update(&left,&gains,(150-(int)lround(l*10))*100,15000);
        rp=pid_update(&right,&gains,(150-(int)lround(r*10))*100,15000);
        assert(lp>=-20000 && lp<=55000 && rp>=-20000 && rp<=55000);
        l += ((lp/1000.0)*0.70-l)*0.08;
        r += ((rp/1000.0)*0.55-r)*0.08;
    }
    assert(fabs(l-15)<0.2 && fabs(r-15)<0.2);
    assert(rp>lp+3000); /* weaker motor needs MORE duty for the same speed */
    puts("Wheel regulation: unequal simulated motors converge to 15 cm/s using different PWM commands.");
}
