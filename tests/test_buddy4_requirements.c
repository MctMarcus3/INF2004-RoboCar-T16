/* Requirement-linked host tests. References are synthetic, not sensor accuracy.
 * FR IDs follow the supplied Week_6_Design_Review_Template.docx. */
#include "imu_monitor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static imu_sample_t sample(int ax, int ay, int az, double heading, uint64_t t)
{
    const double rad = heading * 0.017453292519943295;
    imu_sample_t s = {0};
    s.ax_mg=ax; s.ay_mg=ay; s.az_mg=az;
    s.mx_mgauss=(int)lround(4000*cos(rad));
    s.my_mgauss=(int)lround(-4000*sin(rad));
    s.valid=1; s.timestamp_us=t;
    return s;
}
static void step(imu_monitor_t *m, const imu_monitor_config_t *c,
                 int ax, int ay, int az, double heading, uint64_t *t, unsigned dt)
{
    *t += dt;
    imu_sample_t s=sample(ax,ay,az,heading,*t);
    assert(imu_monitor_update(m,c,&s));
}
static imu_monitor_config_t unfiltered(void)
{
    imu_monitor_config_t c=imu_monitor_default_config();
    /* Isolate arithmetic/state decisions from filter settling. Existing tests
     * retain the normal filters and exercise multi-sample transitions. */
    c.tilt_alpha_milli=0; c.heading_alpha_milli=0;
    return c;
}
static void calibration_bias(void)
{
    imu_monitor_t m; imu_monitor_init(&m);
    imu_accel_calibration_t cal; imu_accel_calibration_begin(&cal);
    imu_sample_t s=sample(40,-30,1060,0,10000);
    assert(!imu_accel_calibration_finish(&m,&cal));
    for (unsigned i=0;i<99;i++) assert(imu_accel_calibration_add(&cal,&s));
    assert(!imu_accel_calibration_finish(&m,&cal));
    assert(imu_accel_calibration_add(&cal,&s));
    assert(imu_accel_calibration_finish(&m,&cal));
    assert(m.accel_bias_x_mg==40 && m.accel_bias_y_mg==-30 && m.accel_bias_z_mg==60);
    imu_monitor_config_t c=unfiltered();
    assert(imu_monitor_update(&m,&c,&s));
    assert(abs(m.pitch_cd)<=1 && abs(m.roll_cd)<=1);
    assert(m.acceleration_mg==1000); /* Preserve gravity, not a zero vector. */
    s.valid=0;
    assert(!imu_accel_calibration_add(&cal,&s));
    assert(cal.sample_count==100);
    puts("PASS FR18-CAL-01: known bias removed, gravity retained, insufficient/invalid samples rejected");
}
static void turn_rates(void)
{
    const double starts[]={10,12,359,1};
    const double ends[]={12,10,1,359};
    const int expected[]={400,-400,400,-400}; /* 2 degrees / .05 s = 40 deg/s */
    imu_monitor_config_t c=unfiltered();
    for(unsigned i=0;i<4;i++) {
        imu_monitor_t m; imu_monitor_init(&m);uint64_t t=0;
        step(&m,&c,0,0,1000,starts[i],&t,50000);
        assert(m.turn_ddps==0);
        step(&m,&c,0,0,1000,ends[i],&t,50000);
        /* <=1 degree/s numerical tolerance for integer magnetic quantization. */
        assert(abs(m.turn_ddps-expected[i])<=10);
        assert(m.motion_event==IMU_EVENT_TURNING);
        step(&m,&c,0,0,1000,ends[i],&t,50000);
        assert(m.turn_ddps==0);
        imu_sample_t duplicate=sample(0,0,1000,90,t);
        assert(!imu_monitor_update(&m,&c,&duplicate));
        assert(m.turn_ddps==0 && m.previous_timestamp_us==t);
    }
    puts("PASS FR19-RATE-01: signed rate, both north crossings, unchanged heading, duplicate timestamp");
}
static void hump_sequences(void)
{
    imu_monitor_config_t c=unfiltered();imu_monitor_t m;imu_monitor_init(&m);uint64_t t=0;
    step(&m,&c,0,0,1000,0,&t,10000);
    /* Descending alone must not be counted as a completed hump. */
    step(&m,&c,600,0,800,0,&t,10000);
    assert(m.hump_state==IMU_HUMP_DESCENDING);
    step(&m,&c,0,0,1000,0,&t,10000);
    assert(m.completed_hump_count==0 && !m.hump_completed);
    step(&m,&c,-600,0,800,0,&t,10000);
    assert(m.hump_state==IMU_HUMP_CLIMBING && m.hump_sequence_active);
    for(unsigned i=0;i<49;i++) step(&m,&c,0,0,1000,0,&t,10000);
    assert(m.hump_sequence_active);
    step(&m,&c,0,0,1000,0,&t,10000);
    assert(m.hump_state==IMU_HUMP_IDLE && !m.hump_sequence_active);
    assert(!m.hump_completed && m.completed_hump_count==0);
    assert(m.current_hump_height_um==0 && m.vertical_velocity_um_s==0);
    /* Configured duration expiry cancels integration without fabricating completion. */
    c.maximum_hump_duration_ms=100;
    for(unsigned i=0;i<10;i++) step(&m,&c,-600,0,800,0,&t,10000);
    assert(!m.hump_sequence_active && !m.hump_completed && m.completed_hump_count==0);
    assert(m.current_hump_height_um==0 && m.vertical_velocity_um_s==0);
    puts("PASS FR20-SEQ-01: descent-only rejection, incomplete cancellation, duration abort");
}
static unsigned complete_height(imu_monitor_t *m, const imu_monitor_config_t *c,
                                uint64_t *t, unsigned climbing_samples)
{
    /* norm(-660,0,880) = 1100 mg exactly, hence residual acceleration = 100 mg.
     * Analytic reference h=.5*a*t^2, a=.980665 m/s^2. This validates the
     * existing integrator arithmetic ONLY, not the physical vertical model. */
    for(unsigned i=0;i<climbing_samples;i++) step(m,c,-660,0,880,0,t,10000);
    double seconds=climbing_samples*0.01;
    long expected_um=lround(0.5*980665.0*seconds*seconds);
    assert(labs((long)m->current_hump_height_um-expected_um)<=50);
    assert(m->current_hump_height_um>0);
    step(m,c,660,0,880,0,t,10000);
    assert(m->hump_state==IMU_HUMP_DESCENDING);
    step(m,c,0,0,1100,0,t,10000);
    seconds=(climbing_samples+2)*0.01;
    unsigned expected_mm=(unsigned)lround(0.5*980.665*seconds*seconds);
    assert(m->hump_completed && m->hump_state==IMU_HUMP_IDLE);
    assert(abs((int)m->last_completed_hump_height_mm-(int)expected_mm)<=1);
    assert(m->current_hump_height_um==0 && m->vertical_velocity_um_s==0);
    return m->last_completed_hump_height_mm;
}
static void height_history(void)
{
    imu_monitor_config_t c=unfiltered();imu_monitor_t m;imu_monitor_init(&m);uint64_t t=0;
    step(&m,&c,0,0,1100,0,&t,10000);
    unsigned first=complete_height(&m,&c,&t,10);
    assert(m.completed_hump_count==1 && m.maximum_hump_height_mm==first);
    step(&m,&c,0,0,1100,0,&t,10000);
    assert(!m.hump_completed && m.completed_hump_count==1);
    unsigned second=complete_height(&m,&c,&t,5);
    assert(second<first && m.completed_hump_count==2 && m.maximum_hump_height_mm==first);
    unsigned third=complete_height(&m,&c,&t,15);
    assert(third>first && m.completed_hump_count==3 && m.maximum_hump_height_mm==third);
    puts("PASS FR20-HEIGHT-01: analytic nonzero height, completion pulse, last/max across three humps");
}
static void classifications(void)
{
    imu_monitor_config_t c=unfiltered();imu_monitor_t m;imu_monitor_init(&m);uint64_t t=0;
    step(&m,&c,0,0,1000,0,&t,10000);assert(m.motion_event==IMU_EVENT_STATIONARY);
    step(&m,&c,0,0,1025,0,&t,10000);assert(m.motion_event==IMU_EVENT_STATIONARY);
    step(&m,&c,0,0,1026,0,&t,10000);assert(m.motion_event==IMU_EVENT_MOVING);
    /* Existing filtered configuration allows a forward transient to be classified. */
    c.tilt_alpha_milli=700;
    step(&m,&c,82,0,1000,0,&t,10000);assert(m.motion_event==IMU_EVENT_ACCELERATING);
    c.tilt_alpha_milli=0;
    step(&m,&c,-600,0,800,0,&t,10000);assert(m.motion_event==IMU_EVENT_CLIMBING_HUMP);
    step(&m,&c,600,0,800,0,&t,10000);assert(m.motion_event==IMU_EVENT_DESCENDING_HUMP);
    step(&m,&c,0,0,1000,2,&t,50000);assert(m.motion_event==IMU_EVENT_TURNING);
    step(&m,&c,0,0,1499,2,&t,10000);assert(!m.collision_detected);
    step(&m,&c,-900,0,1200,2,&t,10000);
    assert(m.hump_state==IMU_HUMP_CLIMBING);
    assert(m.collision_detected && m.motion_event==IMU_EVENT_SUDDEN_IMPACT);
    for(unsigned i=0;i<29;i++) step(&m,&c,-600,0,800,2,&t,10000);
    assert(m.collision_detected);
    step(&m,&c,-600,0,800,2,&t,10000);
    assert(!m.collision_detected && m.motion_event==IMU_EVENT_CLIMBING_HUMP);
    puts("PASS FR21-CLASS-01: all seven classifications, stationary/impact boundaries and impact precedence/expiry");
}
static void persistent_results(void)
{
    imu_monitor_config_t c=unfiltered(); imu_monitor_t m; uint64_t t=0;
    imu_monitor_init(&m);
    step(&m,&c,0,0,1100,0,&t,10000);
    unsigned height=complete_height(&m,&c,&t,10);
    assert(m.hump_result.kind==HUMP_RESULT_COMPLETED && m.hump_result.sequence==1);
    step(&m,&c,0,0,1000,0,&t,10000);
    assert(!m.hump_completed && m.hump_result.kind==HUMP_RESULT_COMPLETED);
    step(&m,&c,-600,0,800,0,&t,10000);
    for(unsigned i=0;i<50;i++) step(&m,&c,0,0,1000,0,&t,10000);
    assert(m.hump_result.kind==HUMP_RESULT_INCOMPLETE && m.hump_result.reason==HUMP_REASON_LEVEL);
    assert(m.hump_result.sequence==2 && m.hump_result.incomplete_count==1);
    assert(m.completed_hump_count==1 && m.last_completed_hump_height_mm==height && m.maximum_hump_height_mm==height);
    for(unsigned i=0;i<60;i++) step(&m,&c,0,0,1000,0,&t,10000);
    assert(m.hump_result.sequence==2 && m.hump_result.incomplete_count==1);
    c.maximum_hump_duration_ms=30;
    for(unsigned i=0;i<3;i++) step(&m,&c,-600,0,800,0,&t,10000);
    assert(m.hump_result.reason==HUMP_REASON_TIMEOUT && m.hump_result.sequence==3);
    step(&m,&c,0,0,1000,0,&t,10000);
    c.maximum_hump_duration_ms=3000; c.maximum_hump_height_mm=0;
    step(&m,&c,-660,0,880,0,&t,10000);
    assert(m.hump_result.reason==HUMP_REASON_LIMIT && m.hump_result.sequence==4);
    step(&m,&c,0,0,1000,0,&t,10000);
    c.maximum_hump_height_mm=1000;
    step(&m,&c,-600,0,800,0,&t,10000);
    step(&m,&c,600,0,800,0,&t,10000);
    step(&m,&c,-600,0,800,0,&t,10000);
    assert(m.hump_result.reason==HUMP_REASON_RESTART && m.hump_result.sequence==5);
    imu_monitor_abort_hump(&m,HUMP_REASON_SENSOR_GAP);
    assert(m.hump_result.reason==HUMP_REASON_SENSOR_GAP && m.hump_result.sequence==6);
    imu_monitor_abort_hump(&m,HUMP_REASON_SENSOR_GAP);
    assert(m.hump_result.sequence==6 && m.hump_result.incomplete_count==5);
    step(&m,&c,0,0,1000,0,&t,10000);
    step(&m,&c,-600,0,800,0,&t,10000);
    m.hump_result.sequence=UINT32_MAX; m.hump_result.incomplete_count=UINT32_MAX;
    imu_monitor_abort_hump(&m,HUMP_REASON_SENSOR_GAP);
    assert(m.hump_result.sequence==0 && m.hump_result.incomplete_count==UINT32_MAX);
    puts("PASS FR20-REPORT-01: persistent completion/cancellation, reasons, once-only counting, history, wrap/saturation");
}
int main(void)
{
    persistent_results();calibration_bias();turn_rates();hump_sequences();height_history();classifications();
    puts("Buddy 4 requirement-linked host cases passed; see docs/BUDDY4_REQUIREMENT_TESTS.md for uncovered clauses.");
    return 0;
}
