#include "robot_diagnostics.h"
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static atomic_bool finished[3];
static atomic_uint accepted;
static _Thread_local bool held;
ID tk_cre_mtx(const T_CMTX *spec)
{
    assert(spec->mtxatr == TA_INHERIT);
    return 1;
}
ER tk_loc_mtx(ID id, TMO timeout)
{
    assert(id == 1 && timeout == TMO_POL && !held);
    if (pthread_mutex_trylock(&mutex))
    {
        return E_TMOUT;
    }
    held = true;
    return E_OK;
}
ER tk_unl_mtx(ID id)
{
    assert(id == 1 && held);
    held = false;
    assert(pthread_mutex_unlock(&mutex) == 0);
    return E_OK;
}
static uint32_t get(const uint8_t *p, unsigned at, unsigned count)
{
    uint32_t value = 0;
    for (unsigned bit = 0; bit < count; ++bit)
    {
        value |= ((uint32_t)(p[(at + bit) / 8U] >> ((at + bit) % 8U)) & 1U) << bit;
    }
    return value;
}
static void *produce(void *context)
{
    unsigned owner = (unsigned)(uintptr_t)context;
    for (unsigned i = 0; i < 30000U; ++i)
    {
        int64_t values[] = {45U + owner, 1U, 1U + (i % 400U), 1U + (i % 5U)};
        if (robot_diagnostics_log(owner, DIAG_SONAR_RAW, DIAG_DEBUG, 1000, values, 4))
        {
            atomic_fetch_add(&accepted, 1U); /* host-test-only accounting */
        }
        if (!(i % 64U))
        {
            sched_yield();
        }
    }
    atomic_store(&finished[owner], true);
    return NULL;
}
int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--body-vectors"))
    {
        uint8_t out[ROBOT_DIAGNOSTIC_BYTES];
        int64_t rays[][9] = {{1,0,-750,95,-95,35999,401,0,5}, {1,15,0,0,0,100,100,3,3},
            {1,30,750,-95,95,0,0,2,5}};
        for (unsigned i=0; i<3; ++i)
        {
            size_t size = robot_diagnostics_encode(DIAG_BODY_RAY, DIAG_INFO, 123, i, 1000+i, 0, rays[i], 9, out);
            assert(size);
            for (size_t j=0; j<size; ++j) printf("%02x",out[j]);
            puts("");
        }
        for (unsigned mode=1; mode<=2; ++mode)
        {
            int64_t values[] = {mode,6,0,1,mode==1?5:31,mode==1?5:31,145,mode==1?100:750,30000};
            size_t size = robot_diagnostics_encode(DIAG_BODY_STATE, DIAG_INFO, 123, 3+mode, 40000, 0, values, 9, out);
            assert(size);
            for (size_t j=0; j<size; ++j) printf("%02x",out[j]);
            puts("");
        }
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "--vectors"))
    {
        assert(robot_diagnostics_init());
        robot_diagnostics_set_session(0x12345678);
        RobotState s = {0};
        buddy4_snapshot_t imu = {0};
        s.wifi_connected = s.mqtt_connected = 1;
        s.wifi_phase = WIFI_PHASE_CONNECTED;
        s.ip_addr = 0xc0a81249;
        s.application_ready = s.encoder_calibrated = s.encoder_valid = s.motor_stopped = 1;
        s.ultrasonic_enabled = s.range_valid = 1;
        s.front_distance_cm = 80;
        s.left_target_dcms = -123;
        s.right_target_dcms = 456;
        s.left_speed_dcms = -100;
        s.right_speed_dcms = 400;
        s.left_pwm = -20;
        s.right_pwm = 25;
        s.left_encoder_count = UINT32_MAX - 3;
        s.right_encoder_count = 123456;
        s.left_encoder_invalid = 4;
        s.right_encoder_invalid = 5;
        s.line_left = 1;
        s.last_barcode = 10;
        s.line_state = 2;
        s.barcode_sequence = 42;
        s.line_timestamp_ms = 995;
        s.profile_timestamp_ms = 900;
        s.range_timestamp_ms = s.navigation_timestamp_ms = s.motion_timestamp_ms = 1000;
        s.scan_status = 4;
        s.scan_valid_rays = 12;
        s.closest_distance_cm = 80;
        s.closest_angle_deg = 90;
        s.apparent_width_cm = 28;
        s.apparent_width_available = 1;
        s.profile_sequence = 17;
        s.profile_ready = 1;
        s.edge_probe_mask = 1U | (1U << 11U);
        s.edge_probe_distances[0] = 52;
        s.edge_probe_distances[12] = (uint8_t)(401U << 3U);
        s.edge_probe_distances[13] = (uint8_t)(401U >> 5U);
        s.left_clearance_cm = 99;
        s.right_clearance_cm = 88;
        imu.timestamp_us = 998000;
        imu.flags = IMU_VALID | IMU_CALIBRATED;
        imu.pitch_cd = -1234;
        imu.roll_cd = 567;
        imu.heading_cd = 35999;
        imu.turn_ddps = -7200;
        imu.acceleration_mg = 1001;
        imu.current_height_mm = -15;
        imu.last_height_mm = 40;
        imu.maximum_height_mm = 50;
        imu.height_valid = imu.height_source = 1;
        imu.read_errors = 11;
        imu.deadline_misses = 12;
        imu.max_execution_us = 1300;
        imu.max_release_lateness_us = 14;
        robot_diagnostics_snapshot(1000, &s, &imu, 0);
        imu_sample_t raw = {0};
        raw.timestamp_us = 1000000;
        raw.ax_mg = -4096;
        raw.ay_mg = 4096;
        raw.az_mg = 1000;
        raw.mx_mgauss = -1861;
        raw.my_mgauss = 1860;
        raw.mz_mgauss = 2088;
        raw.valid = 1;
        robot_diagnostics_imu_raw(&raw);
        robot_diagnostics_imu_raw(&raw); /* second sample coalesced by1Hz gate */
        uint8_t packet[ROBOT_DIAGNOSTIC_BYTES];
        size_t bytes;
        while ((bytes = robot_diagnostics_take(packet, 1000)))
        {
            for (size_t i = 0; i < bytes; ++i)
            {
                printf("%02x", packet[i]);
            }
            puts("");
        }
        return 0;
    }
    const uint8_t golden[] = {0xd4, 0x78, 0x56, 0x34, 0x12, 0xfe, 0xff, 0xf0, 0xff,
                              0xff, 0xff, 0x66, 0x02, 0x80, 0x56, 0x25, 0x04};
    uint8_t frame[ROBOT_DIAGNOSTIC_BYTES];
    int64_t values[] = {90, 1, 37, 3};
    assert(robot_diagnostics_encode(DIAG_SONAR_RAW, DIAG_WARNING, 0x12345678, 65534, 0xfffffff0, 9,
                                    values, 4, frame) == sizeof(golden));
    assert(!memcmp(frame, golden, sizeof(golden)));
    assert(!robot_diagnostics_encode(DIAG_SONAR_RAW, 4, 1, 1, 1, 0, values, 4, frame));
    assert(!robot_diagnostics_encode(DIAG_SONAR_RAW, 0, 0, 1, 1, 0, values, 4, frame));
    assert(!robot_diagnostics_encode(DIAG_SONAR_RAW, 0, 1, 1, 1, 0, values, 3, frame));
    values[2] = 401;
    assert(robot_diagnostics_encode(DIAG_SONAR_RAW, 0, 1, 1, 1, 0, values, 4, frame) == sizeof(golden));
    values[2] = 402;
    assert(!robot_diagnostics_encode(DIAG_SONAR_RAW, 0, 1, 1, 1, 0, values, 4, frame));
    values[2] = 37;
    assert(!robot_diagnostics_log(0, DIAG_SONAR_RAW, 0, 1000, values, 4));
    assert(robot_diagnostics_init() && !robot_diagnostics_init());
    robot_diagnostics_set_session(0x12345678);
    assert(pthread_mutex_lock(&mutex) == 0);
    /* The production logger must never wait for an already-owned mutex. */
    assert(!robot_diagnostics_log(0, DIAG_SONAR_RAW, 0, 1000, values, 4));
    assert(pthread_mutex_unlock(&mutex) == 0);
    assert(robot_diagnostics_dropped() == 1);
    for (unsigned i = 0; i < ROBOT_DIAGNOSTIC_QUEUE; ++i)
    {
        assert(robot_diagnostics_log(0, DIAG_SONAR_RAW, 0, 1000, values, 4));
    }
    assert(!robot_diagnostics_log(0, DIAG_SONAR_RAW, 0, 1000, values, 4));
    assert(robot_diagnostics_dropped() == 2);
    for (unsigned i = 0; i < ROBOT_DIAGNOSTIC_QUEUE; ++i)
    {
        assert(robot_diagnostics_take(frame, 1000) == 17);
    }
    assert(!robot_diagnostics_take(frame, 1000));
    assert(robot_diagnostics_log(0, DIAG_SONAR_RAW, 0, UINT32_MAX - 100U, values, 4));
    assert(robot_diagnostics_take(frame, 50) == 17); /* millisecond wrap */
    assert(robot_diagnostics_log(0, DIAG_SONAR_RAW, 0, 1000, values, 4));
    assert(!robot_diagnostics_take(frame, 11001));
    assert(robot_diagnostics_dropped() == 3); /* stale event also observable */
    unsigned start_losses = robot_diagnostics_dropped();
    pthread_t producers[3];
    for (unsigned i = 0; i < 3U; ++i)
    {
        assert(!pthread_create(&producers[i], NULL, produce, (void *)(uintptr_t)i));
    }
    unsigned consumed = 0;
    bool complete = false;
    while (!complete)
    {
        size_t size = robot_diagnostics_take(frame, 1000);
        if (size)
        {
            assert(size == 17 && frame[0] == ROBOT_DIAGNOSTIC_MAGIC);
            assert(get(frame, 8, 32) == 0x12345678 && get(frame, 88, 4) == DIAG_SONAR_RAW);
            unsigned angle = get(frame, 110, 8), distance = get(frame, 120, 9);
            assert(angle >= 45 && angle <= 47 && distance >= 1 && distance <= 400);
            ++consumed;
        }
        complete = true;
        for (unsigned i = 0; i < 3U; ++i)
        {
            complete &= atomic_load(&finished[i]);
        }
        if (!size)
        {
            sched_yield();
        }
    }
    for (unsigned i = 0; i < 3U; ++i)
    {
        assert(!pthread_join(producers[i], NULL));
    }
    while (robot_diagnostics_take(frame, 1000))
    {
        ++consumed;
    }
    assert(consumed == atomic_load(&accepted));
    assert(robot_diagnostics_dropped() > start_losses);
    for (unsigned i = 0; i < 70000U; ++i)
    {
        robot_diagnostics_publish_failed();
    }
    assert(robot_diagnostics_dropped() == UINT16_MAX);
    puts("Diagnostics: C/Python golden, checked ranges, nonblocking trylock, bounded32-frame "
         "queue, stale/wrap handling, three concurrent sensor producers and saturating loss "
         "counters passed.");
    return 0;
}
