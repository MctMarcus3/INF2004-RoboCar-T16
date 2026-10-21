#include "robot_shared.h"
#include <pthread.h>
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#define LOOPS 20000
static void *fault_writer(void *arg)
{
    uint8_t bit = (uint8_t)(uintptr_t)arg;
    int i;
    for (i=0; i<LOOPS; i++) {
        assert(robot_shared_update_fault(bit, true));
        assert(robot_shared_update_fault(bit, false));
    }
    assert(robot_shared_update_fault(bit, true));
    return NULL;
}
static void *publisher(void *unused)
{
    uint32_t i;
    buddy4_snapshot_t s = {0};
    (void)unused;
    s.flags = IMU_VALID | IMU_CALIBRATED;
    s.timestamp_us = 100;
    for (i=1; i<=LOOPS; i++) {
        s.sequence = i; s.completed_humps = i; s.impact_count = ~i;
        assert(robot_shared_publish_imu(&s));
    }
    return NULL;
}
static void *reader(void *unused)
{
    int i; buddy4_snapshot_t s; uint8_t mask;
    (void)unused;
    for (i=0; i<LOOPS; i++) {
        assert(robot_shared_read_imu(100,&s,&mask));
        if (s.sequence) {
            assert(s.completed_humps == s.sequence);
            assert(s.impact_count == ~s.sequence);
            assert((mask & FAULT_IMU_FAIL) == 0);
        }
    }
    return NULL;
}
int main(void)
{
    pthread_t a,b,c,d;
    buddy4_snapshot_t s; uint8_t faults;
    assert(robot_shared_init());
    assert(!robot_shared_init());
    assert(!robot_shared_update_fault(FAULT_IMU_FAIL, false));
    assert(robot_shared_read_imu(100,&s,&faults));
    assert((faults & FAULT_IMU_FAIL) && !(s.flags & IMU_VALID));
    assert(!pthread_create(&a,NULL,fault_writer,(void*)(uintptr_t)1));
    assert(!pthread_create(&b,NULL,fault_writer,(void*)(uintptr_t)2));
    assert(!pthread_create(&c,NULL,publisher,NULL));
    assert(!pthread_create(&d,NULL,reader,NULL));
    pthread_join(a,NULL); pthread_join(b,NULL); pthread_join(c,NULL); pthread_join(d,NULL);
    assert(robot_shared_read_imu(100,&s,&faults));
    assert((faults & 3U) == 3U && !(faults & FAULT_IMU_FAIL));
    assert(robot_shared_read_imu(100+IMU_STALE_US+1,&s,&faults));
    assert((s.flags & IMU_STALE) && !(s.flags & IMU_VALID));
    assert((faults & 7U) == 7U);
    s.sequence++;s.timestamp_us=200000;s.flags=IMU_VALID|IMU_CALIBRATED;
    assert(robot_shared_publish_imu(&s));
    assert(robot_shared_read_imu(200000,&s,&faults));
    assert((faults & 3U) == 3U && !(faults & FAULT_IMU_FAIL));
    puts("Shared state: four-thread stress, coherent snapshots, fault ownership and stale recovery passed (host mutex model).");
    return 0;
}
