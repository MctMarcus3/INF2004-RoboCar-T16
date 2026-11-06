#include "body_scan.h"
#if ROBOT_BODY_SCAN
#include "robot_diagnostics.h"
#include "ultrasonic.h"
#include <string.h>
bool robot_body_scan_perception(uint64_t us)
{
    static struct
    {
        uint32_t epoch, ready_ms;
        uint16_t values[3];
        uint8_t index, valid, attempts, no_returns;
        bool owned, waiting;
    } acquisition;
    uint32_t now = (uint32_t)(us / 1000U), epoch = 0;
    robot_state_lock();
    RobotState *s = robot_state_get();
    bool active = robot_body_scan_active(s);
    bool capture = active && robot_body_scan_capture_locked(s, now, &epoch);
    unsigned index = s->body_scan_index;
    robot_state_unlock();
    if (!active || !capture)
    {
        if (acquisition.waiting || (!active && acquisition.owned)) ultrasonic_cancel();
        memset(&acquisition, 0, sizeof(acquisition));
        acquisition.owned = active;
        return active;
    }
    if (!acquisition.owned || acquisition.epoch != epoch || acquisition.index != index)
    {
        ultrasonic_cancel(); /* never inherit a normal forward transaction */
        memset(&acquisition, 0, sizeof(acquisition));
        acquisition.owned = true;
        acquisition.epoch = epoch;
        acquisition.index = (uint8_t)index;
        acquisition.ready_ms = now;
    }
    if ((int32_t)(now - acquisition.ready_ms) < 0) return true;
    INT cm = -1;
    bool complete = false;
    if (acquisition.waiting) complete = ultrasonic_poll((uint32_t)us, &cm);
    else
    {
        robot_state_lock();
        s = robot_state_get();
        uint32_t current;
        if (robot_body_scan_capture_locked(s, now, &current) && current == acquisition.epoch &&
            ultrasonic_begin((uint32_t)us)) acquisition.waiting = true;
        robot_state_unlock();
        if (!acquisition.waiting && (uint32_t)(now - acquisition.ready_ms) > 250U) complete = true;
    }
    if (!complete) return true;
    acquisition.waiting = false;
    ++acquisition.attempts;
    if (cm == ULTRASONIC_NO_RETURN) ++acquisition.no_returns;
    if (cm > 0 && cm <= 400 && acquisition.valid < 3U)
        acquisition.values[acquisition.valid++] = (uint16_t)cm;
    if (acquisition.valid < 3U && acquisition.attempts < 5U)
    {
        acquisition.ready_ms = now + 60U;
        return true;
    }
    unsigned filtered = 0;
    if (acquisition.valid == 3U)
    {
        unsigned a = acquisition.values[0], b = acquisition.values[1], c = acquisition.values[2], t;
        if (a > b) { t = a; a = b; b = t; }
        if (b > c) { t = b; b = c; c = t; }
        filtered = a > b ? a : b;
    }
    else if (acquisition.attempts == 5U && acquisition.no_returns == 5U) filtered = 401U;
    BodyScanRay ray;
    robot_state_lock();
    bool accepted = robot_body_scan_submit_locked(robot_state_get(), now, acquisition.epoch,
        filtered, acquisition.valid, acquisition.attempts, &ray);
    robot_state_unlock();
    if (accepted)
    {
        bool logged = robot_diagnostics_body_ray(now, &ray);
        robot_state_lock();
        robot_body_scan_logged_locked(robot_state_get(), now, acquisition.epoch, filtered, logged);
        robot_state_unlock();
    }
    memset(&acquisition, 0, sizeof(acquisition));
    acquisition.owned = true;
    return true;
}
#endif
