#include "buddy4_runtime.h"
#include "lsm303dlhc_utk.h"
#include "hump_result.h"
#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
static uint64_t clock_us;
static jmp_buf stop;
static unsigned acquisitions;
static unsigned init_calls;
static unsigned closed;
static bool fail_cal_once = true;
uint64_t buddy4_test_time_us(void) { return clock_us; }
int tm_printf(UB *fmt, ...) { (void)fmt; return 0; }
ER tk_dly_tsk(RELTIM ms) {
    buddy4_snapshot_t s; uint8_t faults;
    clock_us += (uint64_t)ms*1000;
    if (acquisitions >= 3) {
        assert(robot_shared_read_imu(clock_us,&s,&faults));
        if (acquisitions==3) assert((s.flags & IMU_VALID) && !(faults & FAULT_IMU_FAIL));
        if (acquisitions==4) assert((s.flags & IMU_READ_ERROR) && (faults & FAULT_IMU_FAIL));
        if (acquisitions==5 || acquisitions==6) assert(!(s.flags & IMU_VALID));
        if (acquisitions>=7) assert((s.flags & IMU_VALID) && !(faults & FAULT_IMU_FAIL));
    }
    if (acquisitions>=12) longjmp(stop,1);
    return E_OK;
}
bool lsm303dlhc_init(lsm303dlhc_t *d,const UB *name) {
    (void)name;init_calls++;
    if (init_calls==1) return false;
    d->initialized=true;d->i2c_device_id=1;return true;
}
void lsm303dlhc_close(lsm303dlhc_t *d) { closed++;d->initialized=false; }
bool lsm303dlhc_read(lsm303dlhc_t *d,lsm303dlhc_sample_t *s) {
    assert(d->initialized);
    memset(s,0,sizeof(*s));s->az_mg=1000;s->mx_mgauss=400;s->valid=1;
    s->timestamp_us=clock_us;
    /* First calibration rejected for a tilted/moving vehicle. */
    if (fail_cal_once) { s->ay_mg=306; fail_cal_once=false; return true; }
    /* calibration delays are 10ms; after 200 healthy samples, runtime starts.
     * Detect via total read count to keep this test independent of internals. */
    static unsigned good_reads;
    good_reads++;
    if (good_reads>200) {
        acquisitions++;
        clock_us += 100; /* simulated sensor/processing time */
        s->timestamp_us=clock_us;
        if (acquisitions==2 || acquisitions==3) { s->ay_mg=-600; s->az_mg=800; }
        if (acquisitions==4) return false;
        if (acquisitions==8) clock_us += 25000; /* measured overrun */
    }
    return true;
}
int main(void) {
    buddy4_snapshot_t s;uint8_t faults;
    assert(robot_shared_init());
    assert(!buddy4_startup_ready());
    if (setjmp(stop)==0) buddy4_task(0,NULL);
    assert(init_calls==3 && closed==1);
    assert(robot_shared_read_imu(clock_us,&s,&faults));
    assert(s.read_errors==1 && s.sequence>=11);
    assert(s.completed_humps==0 && s.current_height_mm==0);
    assert(!s.height_valid && !s.last_height_valid && !s.maximum_height_valid);
    assert(s.hump_result.kind==HUMP_RESULT_INCOMPLETE);
    assert(s.hump_result.reason==HUMP_REASON_SENSOR_GAP);
    assert(s.hump_result.sequence==1 && s.hump_result.incomplete_count==1);
    assert(s.max_execution_us>=25100 && s.deadline_misses>=2);
    assert(buddy4_startup_ready());
    puts("Runtime: real processing + initialization retry, calibration rejection, read fault, recovery and overrun accounting passed (simulated sensor/kernel).");
    return 0;
}
