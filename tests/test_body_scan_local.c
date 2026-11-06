/* Actual local button/start dispatch and telemetry, with synthetic GPIO/time.
 * No hardware is accessed and no motors are connected by this test. */
#include "body_scan.h"
#include "robot_navigation.h"
#include "robot_shared.h"
#include "robot_protocol.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
static uint64_t clock_us = 1000000;
static unsigned step;
static jmp_buf done;
uint64_t buddy4_time_us(void) { return clock_us; }
bool robot_shared_read_imu(uint64_t now, buddy4_snapshot_t *imu, uint8_t *faults)
{
    memset(imu,0,sizeof(*imu)); imu->timestamp_us=now;
    imu->flags=IMU_VALID|IMU_CALIBRATED; *faults=0; return true;
}
void ultrasonic_set_enabled(bool enabled) { (void)enabled; }
bool ultrasonic_begin(uint32_t now) { (void)now; assert(false); return false; }
uint32_t barcode_dropped_edges(void) { assert(false); return 0; }
BOOL barcode_poll(char *value) { (void)value; assert(false); return FALSE; }
void line_sensor_read(UB *left, UB *right) { (void)left; (void)right; assert(false); }
UW sonar_test_in(uintptr_t address)
{
    assert(address==UINT32_C(0xd0000004));
    UW pins=UINT32_MAX;
    if (step<6 || (step>=12 && step<20) || step>=35) pins &= ~(UINT32_C(1)<<20);
    if (step>=24 && step<31) pins &= ~(UINT32_C(1)<<21);
    return pins;
}
void sonar_test_out(uintptr_t address, UW value) { (void)address; (void)value; }
static void fresh(void)
{
    RobotState *s=robot_state_get();
    s->range_timestamp_ms=s->navigation_timestamp_ms=s->motion_timestamp_ms=(uint32_t)(clock_us/1000U);
}
ER tk_dly_tsk(RELTIM delay)
{
    RobotState *s=robot_state_get();
    ++step;
    if (step<=15) assert(!s->is_running); /* held at boot must be released */
    if (step==20) assert(s->is_running && s->nav_state==NAV_BODY_SCAN && s->body_scan_phase==BODY_MOVE);
    if (step==31) assert(!s->is_running && s->body_scan_phase==BODY_ABORTED);
    if (step==45)
    {
        assert(!s->is_running && s->body_scan_phase==BODY_ABORTED && s->body_scan_reason==BODY_LOCAL_STOP);
        longjmp(done,1); /* a second GP20 does not restart the run */
    }
    clock_us += (uint64_t)delay*1000U; fresh(); return E_OK;
}
static void baseline(void)
{
    assert(robot_state_init());
    RobotState *s=robot_state_get();
    assert(s->nav_state==NAV_BODY_SCAN && !s->is_running && s->safety_stop);
    s->application_ready=s->encoder_valid=s->encoder_calibrated=s->motor_stopped=1;
    s->wifi_connected=s->mqtt_connected=s->ultrasonic_enabled=s->range_valid=1;
    s->front_distance_cm=100; s->scan_angle_deg=90; s->servo_pwm_status=1; fresh();
}
int main(int argc, char **argv)
{
    baseline();
    if (argc==2 && !strcmp(argv[1],"--telemetry"))
    {
        for (unsigned i=0; i<2; ++i)
        {
            buddy4_snapshot_t imu; uint8_t faults, packet[ROBOT_FULL_BYTES];
            if (i) robot_local_mission_start();
            assert(robot_shared_read_imu(clock_us,&imu,&faults));
            assert(robot_full_encode(robot_state_get(),&imu,0,123,i,1000,200,packet));
            for (unsigned j=0; j<sizeof(packet); ++j) printf("%02x",packet[j]);
            puts("");
        }
        return 0;
    }
    if (!setjmp(done)) safety_task(0,NULL);
    puts("Body scan local control: real GP20 dispatch, held-boot release, GP21 stop and one run per boot passed");
    return 0;
}
