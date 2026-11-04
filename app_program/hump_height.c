#include "hump_height.h"
#include "fixed_math.h"
#include <string.h>
#include <stdlib.h>
static bool fresh(const imu_odometry_t *o, uint64_t now) {
    return o->valid && o->left_counts_per_metre && o->right_counts_per_metre &&
        o->timestamp_us <= now && now-o->timestamp_us <= HEIGHT_ODOMETRY_MAX_AGE_US;
}
static int64_t delta(uint32_t a, uint32_t b) {
    uint32_t u=a-b;
    return u<=INT32_MAX ? (int64_t)u : (int64_t)u-INT64_C(4294967296);
}
void hump_height_begin(hump_height_t *h,const imu_odometry_t *o,uint64_t now,int pitch) {
    memset(h,0,sizeof(*h)); h->previous=*o; h->previous_pitch_cd=pitch;
    h->valid=fresh(o,now) && abs(pitch)<=9000;
}
void hump_height_step(hump_height_t *h,const imu_odometry_t *o,uint64_t now,int pitch,unsigned limit) {
    if (!h->valid) return; /* No recovery halfway through an unknown path. */
    if (!fresh(o,now) || abs(pitch)>9000 || limit>1000 ||
        o->discontinuities!=h->previous.discontinuities ||
        o->left_counts_per_metre!=h->previous.left_counts_per_metre ||
        o->right_counts_per_metre!=h->previous.right_counts_per_metre ||
        o->timestamp_us<h->previous.timestamp_us) { h->valid=0; return; }
    if (o->timestamp_us==h->previous.timestamp_us) {
        if (o->left_count!=h->previous.left_count || o->right_count!=h->previous.right_count) h->valid=0;
        return; /* Do not count a repeated snapshot twice. */
    }
    uint64_t dt=o->timestamp_us-h->previous.timestamp_us;
    if (dt>HEIGHT_ODOMETRY_MAX_AGE_US) { h->valid=0; return; }
    int64_t dl=delta(o->left_count,h->previous.left_count);
    int64_t dr=delta(o->right_count,h->previous.right_count);
    if (llabs(dl)>(int64_t)(2*dt*o->left_counts_per_metre/1000000U+2) ||
        llabs(dr)>(int64_t)(2*dt*o->right_counts_per_metre/1000000U+2)) { h->valid=0; return; }
    int64_t distance_um=(dl*1000000/o->left_counts_per_metre+dr*1000000/o->right_counts_per_metre)/2;
    int64_t travel = h->travel_um + distance_um;
    if (travel < -268435456 || travel > 268435455) { h->valid=0; return; }
    h->travel_um = (int32_t)travel;
    if (distance_um < 0) {
        int64_t reverse = h->reverse_um - distance_um;
        h->reverse_um = reverse > 15000 ? 15000U : (unsigned)reverse;
    } else if (distance_um > 0) h->reverse_um = 0;
    int32_t s0,c0,s1,c1;
    fx_sincos_q15(h->previous_pitch_cd,&s0,&c0); fx_sincos_q15(pitch,&s1,&c1);
    int64_t height=h->height_um+distance_um*(s0+s1)/65536;
    if (height<-(int64_t)limit*1000 || height>(int64_t)limit*1000) { h->valid=0; return; }
    h->height_um=(int32_t)height;
    if (height>h->peak_um) h->peak_um=(uint32_t)height;
    h->previous=*o; h->previous_pitch_cd=pitch;
}
