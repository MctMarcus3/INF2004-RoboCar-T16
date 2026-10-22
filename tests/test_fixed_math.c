#include "fixed_math.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
int main(void) {
    const double pi=3.14159265358979323846;
    double maximum_angle_error=0, maximum_trig_error=0;
    for (int cd=-18000;cd<=18000;++cd) {
        double rad=cd*pi/18000;
        int32_t x=(int32_t)lround(cos(rad)*1000000), y=(int32_t)lround(sin(rad)*1000000);
        int got=fx_atan2_cd(y,x), difference=abs(got-cd);
        if(difference>18000) difference=36000-difference;
        if(difference>maximum_angle_error) maximum_angle_error=difference;
        assert(difference<=1);
        int32_t s,c; fx_sincos_q15(cd,&s,&c);
        double es=fabs(s/32768.0-sin(rad)),ec=fabs(c/32768.0-cos(rad));
        if(es>maximum_trig_error) maximum_trig_error=es;
        if(ec>maximum_trig_error) maximum_trig_error=ec;
        assert(es<0.0001 && ec<0.0001);
    }
    for(uint64_t v=0;v<UINT64_C(100000000000);v+=7919191) {
        uint64_t r=fx_isqrt(v); assert(r*r<=v && (r+1)*(r+1)>v);
    }
    assert(fx_isqrt(UINT64_MAX)==UINT32_MAX);
    assert(fx_atan2_cd(0,0)==0);
    printf("Fixed maths: 36001 angle references, max %.2f centidegrees, trig error %.8f; integer sqrt passed.\n",maximum_angle_error,maximum_trig_error);
}
