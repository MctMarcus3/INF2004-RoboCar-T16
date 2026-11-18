#include "imu_monitor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static imu_odometry_t odo(uint64_t t,uint32_t l,uint32_t r) {
    imu_odometry_t o={0};o.timestamp_us=t;o.left_count=l;o.right_count=r;
    o.left_counts_per_metre=1000;o.right_counts_per_metre=2000;o.valid=1;return o;
}
static void geometry(void) {
    hump_height_t h;imu_odometry_t o=odo(10000,0,0);
    hump_height_begin(&h,&o,10000,3000);
    for(unsigned i=1;i<=10;i++) {
        o=odo(10000+i*50000, i*10,i*20);
        hump_height_step(&h,&o,o.timestamp_us,3000,1000);
    }
    /* 100 mm along a 30 degree slope -> 50 mm rise. */
    assert(h.valid && abs(h.height_um-50000)<=20 && abs((int)h.peak_um-50000)<=20);
    int height=h.height_um;
    hump_height_step(&h,&o,o.timestamp_us+10000,3000,1000);
    assert(h.height_um==height); /* no duplicate integration */
    o.timestamp_us+=50000;hump_height_step(&h,&o,o.timestamp_us,3000,1000);
    assert(h.height_um==height); /* stopped: elapsed time does not create height */
    o.timestamp_us+=50000;o.left_count-=10;o.right_count-=20;
    hump_height_step(&h,&o,o.timestamp_us,3000,1000);
    assert(h.valid && abs(h.height_um-45000)<=20 && abs((int)h.peak_um-50000)<=20);
    /* Downward pitch with forward motion reduces height. */
    o.timestamp_us+=50000;hump_height_step(&h,&o,o.timestamp_us,-3000,1000);
    o.timestamp_us+=50000;o.left_count+=10;o.right_count+=20;
    hump_height_step(&h,&o,o.timestamp_us,-3000,1000);
    assert(abs(h.height_um-40000)<=20);
    /* Opposite wheel travel (turn in place) has zero mean distance. */
    height=h.height_um;o.timestamp_us+=50000;o.left_count+=10;o.right_count-=20;
    hump_height_step(&h,&o,o.timestamp_us,-3000,1000);assert(h.height_um==height);
    /* Forward and reverse uint32 counter wrap. */
    o=odo(10000,UINT32_MAX-4,UINT32_MAX-9);hump_height_begin(&h,&o,10000,3000);
    o.timestamp_us+=50000;o.left_count+=10;o.right_count+=20;
    hump_height_step(&h,&o,o.timestamp_us,3000,1000);assert(abs(h.height_um-5000)<=2);
    o.timestamp_us+=50000;o.left_count-=10;o.right_count-=20;
    hump_height_step(&h,&o,o.timestamp_us,3000,1000);assert(h.height_um==0);
}
static void invalid_paths(void) {
    hump_height_t h;imu_odometry_t o=odo(10000,0,0);
    for(unsigned mode=0;mode<8;mode++) {
        o=odo(10000,0,0);hump_height_begin(&h,&o,10000,3000);
        uint64_t now=60000;unsigned limit=1000;
        o.timestamp_us=60000;o.left_count=10;o.right_count=20;
        switch(mode) {
        case 0:o.valid=0;break;
        case 1:now=160001;break; /* stale */
        case 2:o.timestamp_us=70000;break; /* future */
        case 3:o.left_counts_per_metre=0;break;
        case 4:o.left_count=10000;break; /* discontinuity */
        case 5:o.timestamp_us=10000;break; /* changed counts, identical timestamp */
        case 6:limit=1;break;
        case 7:o.discontinuities=1;break;
        }
        hump_height_step(&h,&o,now,3000,limit);assert(!h.valid);
        o=odo(110000,20,40);hump_height_step(&h,&o,110000,3000,1000);assert(!h.valid);
    }
    o=odo(10000,0,0);o.valid=0;hump_height_begin(&h,&o,10000,0);assert(!h.valid);
}
static void update(imu_monitor_t *m,imu_monitor_config_t *c,imu_sample_t *s,int pitch,int distance) {
    s->timestamp_us+=50000;s->odometry.timestamp_us=s->timestamp_us;
    s->odometry.left_count+=(uint32_t)distance;
    s->odometry.right_count+=(uint32_t)(distance*2);
    s->ax_mg=(int)lround(-1000*sin(pitch*0.017453292519943295));
    s->az_mg=(int)lround(1000*cos(pitch*0.017453292519943295));
    assert(imu_monitor_update(m,c,s));
}
static void monitor_results(void) {
    imu_monitor_t m;imu_monitor_init(&m);imu_monitor_config_t c=imu_monitor_default_config();
    c.use_encoder_height=1;c.tilt_alpha_milli=0;c.heading_alpha_milli=0;
    imu_sample_t s={0};s.valid=1;s.mx_mgauss=400;s.odometry=odo(0,0,0);
    for(unsigned i=0;i<12;i++)update(&m,&c,&s,0,0);
    update(&m,&c,&s,30,0);
    for(unsigned i=0;i<10;i++)update(&m,&c,&s,30,10);
    assert(m.height_valid && abs(m.current_hump_height_um-50000)<=150);
    update(&m,&c,&s,-30,0);update(&m,&c,&s,-30,10);
    for(unsigned i=0;i<24;i++)update(&m,&c,&s,0,0);
    assert(m.hump_completed && m.last_height_valid && m.maximum_height_valid);
    assert(abs((int)m.last_completed_hump_height_mm-50)<=1);
    assert(m.completed_hump_count==1);
    /* Missing encoders allow tilt states but cannot confirm a new terrain crossing. */
    s.odometry.valid=0;update(&m,&c,&s,30,0);update(&m,&c,&s,-30,0);update(&m,&c,&s,0,0);
    assert(!m.hump_completed && m.completed_hump_count==1 && m.last_height_valid);
    assert(m.maximum_height_valid && abs((int)m.maximum_hump_height_mm-50)<=1);
    assert(!m.height_valid);
}
int main(void) {
    geometry();invalid_paths();monitor_results();
    puts("PASS FR20-DISTANCE-01: slope geometry, signed/repeated/stopped travel, wrap, stale/invalid paths and completion validity");
    return 0;
}
