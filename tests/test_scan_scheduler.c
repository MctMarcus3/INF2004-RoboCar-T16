/* Header scheduler and ownership guards. Time is synthetic; no sensor, servo,
 * MQTT connection or physical scan duration is measured by this program. */
#include "robot_scan.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static RobotState ready(void)
{
    RobotState s;
    memset(&s, 0, sizeof(s));
    s.application_ready = s.ultrasonic_enabled = s.motor_stopped = 1;
    s.safety_stop = 1;
    return s;
}
static void complete(RobotState *s, uint32_t now)
{
    s->diagnostic_scan = 0;
    s->scan_status = SCAN_PARTIAL;
    s->scan_phase = 0;
    s->profile_timestamp_ms = now;
    s->profile_ready = 1;
}
int main(void)
{
    assert(robot_state_init());
    const RobotState *boot = robot_state_get();
    assert(!boot->auto_scan_enabled && boot->auto_scan_period_offset == 2);
    assert(!boot->is_running && !boot->manual_override && boot->safety_stop);
    RobotState s = ready();
    robot_auto_scan_configure_locked(&s, true, 2, 1000);
    assert(s.auto_scan_period_offset == 2 && s.auto_scan_enabled);
    assert(robot_auto_scan_step_locked(&s, 1000));
    assert(s.diagnostic_scan && s.scan_status == SCAN_QUEUED);
    assert(s.auto_scan_next_ms == 3000 && s.auto_scan_state == AUTO_SCAN_SCANNING);
    unsigned request = s.scan_request_sequence;
    uint32_t epoch = s.control_epoch;
    for (uint32_t now = 1001; now <= 9000; now += 499)
        assert(!robot_auto_scan_step_locked(&s, now));
    assert(s.scan_request_sequence == request && s.control_epoch == epoch);
    assert(!s.is_running && !s.manual_override && s.safety_stop);

    /* A sweep exceeding the interval is followed by a mandatory recenter and
     * forward-acquisition hold, not overlap or a burst of queued catch-up scans. */
    complete(&s, 9000);
    assert(!robot_auto_scan_step_locked(&s, 9599));
    s.scan_phase = 2;
    assert(!robot_auto_scan_step_locked(&s, 10000));
    s.scan_phase = 0;
    assert(robot_auto_scan_step_locked(&s, 10000));
    assert(s.scan_request_sequence == request + 1U && s.auto_scan_next_ms == 12000);
    complete(&s, 10000);
    assert(!robot_auto_scan_step_locked(&s, 11999));
    assert(robot_auto_scan_step_locked(&s, 12000));
    request = s.scan_request_sequence;
    robot_auto_scan_configure_locked(&s, false, 2, 12010);
    assert(!robot_auto_scan_step_locked(&s, 30000));
    assert(s.auto_scan_state == AUTO_SCAN_OFF && s.diagnostic_scan);
    assert(s.scan_request_sequence == request); /* configuration does not abort owner */
    complete(&s, 30000);
    assert(!robot_auto_scan_step_locked(&s, 40000));

    /* Independent local ownership and readiness causes are observable. */
    for (unsigned cause = 0; cause < 7; ++cause)
    {
        s = ready();
        robot_auto_scan_configure_locked(&s, true, 2, 1000);
        const unsigned expected[] = {AUTO_SCAN_MANUAL, AUTO_SCAN_MISSION, AUTO_SCAN_MOVING,
                                     AUTO_SCAN_MOVING, AUTO_SCAN_CALIBRATION,
                                     AUTO_SCAN_NOT_READY, AUTO_SCAN_NOT_READY};
        if (cause == 0) s.manual_override = 1;
        if (cause == 1) s.is_running = 1;
        if (cause == 2) s.motor_stopped = 0;
        if (cause == 3) s.motion_busy = 1;
        if (cause == 4) s.imu_calibrating = 1;
        if (cause == 5) s.application_ready = 0;
        if (cause == 6) s.ultrasonic_enabled = 0;
        assert(!robot_auto_scan_step_locked(&s, 1000));
        assert(s.auto_scan_state == expected[cause] && !s.diagnostic_scan);
        assert(!s.scan_request_sequence && !s.control_epoch);
    }

    s = ready();
    robot_auto_scan_configure_locked(&s, true, 118, UINT32_MAX - 500U);
    assert(robot_auto_scan_step_locked(&s, UINT32_MAX - 500U));
    assert(s.auto_scan_next_ms == 59499U); /* 60 seconds across uint32 wrap */
    complete(&s, 1000);
    assert(!robot_auto_scan_step_locked(&s, 59498));
    assert(robot_auto_scan_step_locked(&s, 59499));
    assert(s.auto_scan_period_offset == 118);
    s = ready();
    robot_auto_scan_configure_locked(&s, true, 119, 1000);
    assert(s.auto_scan_period_offset == 2); /* invalid direct setting falls back to 2s */
    assert(robot_auto_scan_step_locked(&s, 1000));
    assert(s.auto_scan_next_ms == 3000);
    s = ready();
    robot_auto_scan_configure_locked(&s, true, 0, 1000);
    assert(robot_auto_scan_step_locked(&s, 1000));
    assert(s.auto_scan_next_ms == 2000); /* minimum selectable interval = 1s */
    complete(&s, 2020); /* bounded cross-core publication newer than caller now */
    assert(!robot_auto_scan_step_locked(&s, 2000));
    assert(!robot_auto_scan_step_locked(&s, 2619));
    assert(robot_auto_scan_step_locked(&s, 2620));
    puts("Auto scan scheduler: 2s default interval, bounded configuration, no overlap or catch-up "
         "queue, 600ms recenter/forward phase hold, all local ownership/readiness pauses, "
         "explicit disable and uint32 deadline wrap passed (synthetic clock only).");
}
