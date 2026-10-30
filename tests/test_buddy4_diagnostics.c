#include "buddy4_runtime.h"
#include "buddy4_utk.h"
#include <assert.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
static jmp_buf stop;
static unsigned phase;
static char output[16000];
static size_t used;
uint64_t buddy4_test_time_us(void) { return 1000000; }
int tm_printf(UB *fmt, ...) {
    va_list args; va_start(args,fmt);
    int n=vsnprintf(output+used,sizeof(output)-used,(const char *)fmt,args);
    va_end(args); assert(n>=0 && (size_t)n<sizeof(output)-used);
    used+=(size_t)n; return n;
}
/* Acquisition is not run here. These satisfy its links only. */
bool buddy4_init(buddy4_t *b) { (void)b; return false; }
bool buddy4_calibrate_stationary(buddy4_t *b,uint32_t n,uint32_t p) { (void)b;(void)n;(void)p;return false; }
bool buddy4_update(buddy4_t *b) { (void)b;return false; }
const buddy4_report_t *buddy4_get_report(const buddy4_t *b) { (void)b;return NULL; }
void lsm303dlhc_close(lsm303dlhc_t *d) { (void)d; }
ER tk_dly_tsk(RELTIM ms) {
    assert(ms==500);
    if(phase<=3) assert(strstr(output,"--- IMU sample")==NULL);
    if(phase==4) {
        char *ready=strstr(output,"[READY]");
        char *sample=strstr(output,"--- IMU sample");
        assert(ready && sample && ready<sample && strstr(output,"pitch="));
    }
    if(phase==5) {
        assert(strstr(output,"Fault: sensor read failed"));
        longjmp(stop,1);
    }
    phase++;
    buddy4_snapshot_t s={0};
    s.timestamp_us=1000000;s.sequence=phase;
    if(phase==2) s.flags=IMU_INIT_ERROR;
    if(phase==3) s.flags=IMU_CAL_ERROR;
    if(phase==4) s.flags=IMU_CALIBRATED|IMU_VALID;
    if(phase==5) s.flags=IMU_CALIBRATED|IMU_READ_ERROR;
    assert(robot_shared_publish_imu(&s));
    return E_OK;
}
int main(void) {
    assert(robot_shared_init());
    buddy4_snapshot_t s={0}; assert(robot_shared_publish_imu(&s));
    if(setjmp(stop)==0) buddy4_diagnostics_task(0,NULL);
    char *cal=strstr(output,"[CALIBRATING]");
    assert(cal && !strstr(cal+1,"[CALIBRATING]"));
    char *ready=strstr(output,"[READY]");
    assert(ready && !strstr(ready+1,"[READY]"));
    assert(strstr(output,"initialization failed") && strstr(output,"Calibration failed"));
    puts("Buddy4 diagnostics: startup-only status, no pre-calibration readings, one READY message and post-calibration fault reporting passed.");
    return 0;
}
