#include "imu_monitor.h"
#include <math.h>
#include <stdlib.h>
#include <assert.h>
#include <stdio.h>
static int angle_error(int a,int b) {
    int e=abs(a-b); return e>18000?36000-e:e;
}
int main(void) {
    const double radians=3.14159265358979323846/180.0;
    int max_pitch=0,max_roll=0,max_heading=0;unsigned cases=0;
    imu_monitor_config_t config=imu_monitor_default_config();
    config.tilt_alpha_milli=0;config.heading_alpha_milli=0;
    for(int pitch=-80;pitch<=80;pitch+=10) for(int roll=-170;roll<=170;roll+=10)
    for(int heading=0;heading<360;heading+=10) {
        double p=pitch*radians,r=roll*radians,h=heading*radians;
        double hx=400*cos(h),hy=-400*sin(h);
        imu_sample_t sample={0};sample.valid=1;sample.timestamp_us=10000;
        sample.ax_mg=(int)lround(-1000*sin(p));
        sample.ay_mg=(int)lround(1000*sin(r)*cos(p));
        sample.az_mg=(int)lround(1000*cos(r)*cos(p));
        sample.mx_mgauss=(int)lround(hx*cos(p)+hy*sin(r)*sin(p));
        sample.my_mgauss=(int)lround(hy*cos(r));
        sample.mz_mgauss=(int)lround(hx*sin(p)-hy*sin(r)*cos(p));
        imu_monitor_t monitor;imu_monitor_init(&monitor);
        assert(imu_monitor_update(&monitor,&config,&sample));
        int ep=abs(monitor.pitch_cd-pitch*100),er=angle_error(monitor.roll_cd,roll*100);
        int eh=angle_error(monitor.heading_cd,heading*100);
        if(ep>max_pitch) max_pitch=ep;
        if(er>max_roll) max_roll=er;
        if(eh>max_heading) max_heading=eh;
        assert(ep<=10 && er<=30 && eh<=60);
        cases++;
    }
    /* Out-of-range/invalid samples cannot modify filter state or calibration. */
    imu_sample_t bad={0};bad.valid=1;bad.ax_mg=5000;bad.az_mg=1000;bad.mx_mgauss=400;
    imu_monitor_t monitor;imu_monitor_init(&monitor);
    assert(!imu_monitor_update(&monitor,&config,&bad));
    imu_accel_calibration_t cal;imu_accel_calibration_begin(&cal);
    assert(!imu_accel_calibration_add(&cal,&bad));
    assert(cal.sample_count==0);
    printf("IMU 3D references: %u orientations, max error pitch=%d roll=%d heading=%d centidegrees.\n",cases,max_pitch,max_roll,max_heading);
}
