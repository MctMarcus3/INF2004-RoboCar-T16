/* Host simulation of the bench sideways width sweep. A differential robot with
 * perfect wheel tracking, the real motion planner and a flat face of known
 * width. The echo model follows the bench measurements: a mirror echo at the
 * perpendicular distance while the sensor is in front of the face and within
 * about 20 degrees of square to it; a short corner tail (7.8 % of range) past
 * each edge (SWEEP_TAIL_PERMILLE of range) with a corner echo; otherwise the background.
 * No hardware is accessed. */
#include "width_sweep.h"
#include "robot_scan.h"
#include "motion_plan.h"
#include "ultrasonic.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define PI 3.14159265358979323846
typedef struct
{
    double x, y, heading; /* axle (mm), heading rad, positive left */
    double left, right;   /* wheel travel mm */
} Pose;
typedef struct
{
    double width_mm, centre_mm, face_mm, background_cm;
    int fault_every;      /* inject an echo fault every n pings (0 none) */
    uint32_t abort_at_ms; /* 0 never; else bump the epoch (GP21) at this time */
    int drop_link_at_ms;
} Scene;
static uint32_t glitch_at_ms, glitch_ms; /* encoder_valid false for glitch_ms from glitch_at_ms */

static int mix_zone; /* bench edge zone: alternate face/background just past the edge */
static unsigned stray_every; /* bench: isolated echoes from objects beside the box */
static double reverse_mismatch; /* right wheel this fraction slower while reversing */
static int jitter;
static uint32_t blocked_at_ms; /* robot stops moving (backed into something) from this time */
static int mission_mode;
static int no_imu;          /* run without a compass heading (encoder turns) */
static double turn_slip = 1.0; /* body rotation / encoder-reported rotation in place */
static double max_reverse_heading_deg; /* body angle seen during reverse legs */ /* start as the GP20 mission does: running, no Wi-Fi/broker */ /* bench set h: oblique face readings jump +3/+4 cm (31 34 32 34 35 34 38) */
static int corner_mode; /* 1: +5 cm corner step past the edge; 2: gradual corner rise;
                          3: bench 12 Nov runs 3/4, a 4 cm corner zone 4-8 cm above the face line */
static int stray_pair_at = -1; /* bench 12 Nov run 5: two far echoes at this ping count */
static double head_physical_deg(unsigned command)
{
    /* Photo estimate: 30 -> 19 deg right, 90 -> 0, 150 -> 28 deg left. */
    return command <= 90U ? -(90.0 - command) * 19.0 / 60.0 : (command - 90.0) * 28.0 / 60.0;
}
static int echo(const Scene *c, const Pose *p, unsigned head, unsigned *pings)
{
    ++*pings;
    if (c->fault_every && *pings % (unsigned)c->fault_every == 0U) return -1;
    double sx = p->x - SWEEP_SENSOR_FORWARD_MM * sin(p->heading);
    double sy = p->y + SWEEP_SENSOR_FORWARD_MM * cos(p->heading);
    double perpendicular = c->face_mm - sy;
    double off_normal = fabs(p->heading * 180.0 / PI + head_physical_deg(head));
    double lateral = fabs(sx - c->centre_mm), half = c->width_mm / 2.0;
    if (off_normal <= 20.0)
    {
        double tail = (SWEEP_TAIL_PERMILLE / 1000.0) * perpendicular;
        if (lateral <= half && stray_every && *pings % stray_every == 0U) return 75;
        if (lateral <= half && stray_pair_at >= 0 &&
            (*pings == (unsigned)stray_pair_at || *pings == (unsigned)stray_pair_at + 1U))
            return 53;
        if (lateral <= half && jitter)
        {
            static const int pattern[7] = {0, 3, 1, 3, 4, 3, 7};
            return (int)lround(perpendicular / 10.0) + pattern[*pings % 7U];
        }
        if (lateral <= half) return (int)lround(perpendicular / 10.0);
        /* Corner echo past the true edge until the tail ends (bench: the jump to
         * the background comes about 5 cm past the edge): face-like, a step,
         * or a gradual rise. Both stay under the 8 cm past-edge threshold. */
        double past = lateral - half;
        if (corner_mode == 3 && lateral > half && past <= 40.0)
            return (int)lround(perpendicular / 10.0 + 4.0 + past / 10.0);
        if (corner_mode == 2)
        {
            /* Gradual rise: the tail is calibrated against the last reading
             * before the jump (as on the bench), here the risen corner echo. */
            double rising = perpendicular / 10.0 + 1.0 + past / 8.0;
            if (past <= (SWEEP_TAIL_PERMILLE / 1000.0) * rising * 10.0) return (int)lround(rising);
        }
        else if (lateral <= half + tail)
            return (int)lround(perpendicular / 10.0) + (corner_mode == 1 ? 5 : 1);
        /* Bench edge zone: 15 mm where face and background echoes alternate. */
        if (mix_zone && lateral <= half + tail + 15.0 && (*pings & 1U))
            return (int)lround(perpendicular / 10.0) + 1;
    }
    /* Negative background: a surface that many cm behind the face plane. */
    if (c->background_cm == ULTRASONIC_NO_RETURN) return ULTRASONIC_NO_RETURN; /* nothing in range */
    if (c->background_cm < 0) return (int)lround(perpendicular / 10.0 - c->background_cm);
    return (int)c->background_cm;
}

static double chassis_sign = SWEEP_CHASSIS_TURN_SIGN; /* physical robot */
static double odometry_scale = SWEEP_ODOMETRY_PERMILLE / 1000.0; /* true mm per encoder mm */
static double track_mm = SWEEP_TRACK_MM; /* physical wheel track */
static RobotState state;
static double max_reverse_drift_deg; /* heading change within any reverse leg */
static WidthSweep sweep;

static unsigned run(const Scene *c, int32_t *width_mm, unsigned *reason, uint32_t *duration)
{
    memset(&state, 0, sizeof(state));
    memset(&sweep, 0, sizeof(sweep));
    Pose p = {0};
    MotionPlan plan = {0};
    MotionRequest request = {0};
    state.application_ready = state.ultrasonic_enabled = 1;
    state.wifi_connected = state.mqtt_connected = mission_mode ? 0 : 1;
    state.is_running = mission_mode ? 1 : 0;
    state.encoder_valid = state.encoder_calibrated = 1;
    state.motor_stopped = 1;
    state.servo_pwm_status = 1;
    state.range_valid = 1;
    state.front_distance_cm = (unsigned)lround((c->face_mm - SWEEP_SENSOR_FORWARD_MM) / 10.0);
    uint32_t now = 1000;
    state.range_timestamp_ms = now;
    state.navigation_timestamp_ms = now;
    state.sweep_imu_ok = !no_imu; /* the navigation task sets the compass before starting */
    state.sweep_imu_heading_cd = no_imu ? 0U : 12300U;
    if (mission_mode)
    {
        assert(width_sweep_start_mission_locked(&sweep, &state, now));
    }
    else
    {
        assert(robot_scan_request_locked(&state));
        assert(width_sweep_start_locked(&sweep, &state, now));
    }
    unsigned pings = 0, sweep_ping_due = 0, stopped_ticks = 10;
    double reverse_heading = 0;
    int reversing = 0;
    max_reverse_drift_deg = 0;
    max_reverse_heading_deg = 0;
    double min_range_mm = 1e9;
    for (unsigned tick = 0; tick < 3000U && state.sweep_active; ++tick, now += 20U)
    {
        if (c->abort_at_ms && now >= c->abort_at_ms && now < c->abort_at_ms + 20U)
        {
            if (mission_mode) state.is_running = 0; /* GP21 in the mission */
            else ++state.control_epoch;
        }
        if (c->drop_link_at_ms && now >= (uint32_t)c->drop_link_at_ms) state.mqtt_connected = 0;
        state.encoder_valid = !(glitch_ms && now >= glitch_at_ms && now < glitch_at_ms + glitch_ms);
        state.navigation_timestamp_ms = now;
        {
            double deg = SWEEP_IMU_LEFT_SIGN * p.heading * 180.0 / PI + 123.0; /* arbitrary north */
            while (deg < 0) deg += 360.0;
            while (deg >= 360.0) deg -= 360.0;
            state.sweep_imu_ok = !no_imu;
            state.sweep_imu_heading_cd = no_imu ? 0U : (uint16_t)lround(deg * 100.0) % 36000U;
        }
        width_sweep_step_locked(&sweep, &state, now, &request);
        if (!state.sweep_active) break;
        bool permitted = width_sweep_motion_permitted_locked(&state, now, 0, 0);
        int16_t lt = 0, rt = 0;
        motion_plan_update(&plan, &request, state.left_distance_mm, state.right_distance_mm, now,
                           permitted, ROBOT_TRACK_WIDTH_MM, &lt, &rt);
        if (!width_sweep_motion_permitted_locked(&state, now, lt, rt)) lt = rt = 0;
        /* 1 dcms = 1 mm/s; one 20 ms release moves 0.02 mm per dcms. */
        /* Encoder-unit travel (the wheel loops close on encoder speed). */
        double dl = lt * 0.02, dr = rt * 0.02;
        if (blocked_at_ms && now >= blocked_at_ms) dl = dr = 0.0; /* wheels blocked */
        /* Bench 12 Nov: wheels diverge while reversing on equal targets. */
        if (reverse_mismatch != 0.0 && lt < 0 && rt < 0) dr *= 1.0 - reverse_mismatch;
        /* Bench robot as measured: encoders over-read true travel (true = enc x
         * 0.86) and the real track is 115 mm; a positive planner turn rotates the
         * car physically right. */
        double odo = odometry_scale, pl = dl * odo, pr = dr * odo;
        double ds = (pl + pr) / 2.0, dpsi = chassis_sign * (pr - pl) / track_mm;
        if ((lt < 0) != (rt < 0)) dpsi *= turn_slip; /* in-place turns slip */
        double mid = p.heading + dpsi / 2.0;
        p.x -= ds * sin(mid);
        p.y += ds * cos(mid);
        p.heading += dpsi;
        p.left += dl;
        p.right += dr;
        state.left_distance_mm = (int32_t)lround(p.left);
        state.right_distance_mm = (int32_t)lround(p.right);
        stopped_ticks = (lt || rt) ? 0U : stopped_ticks + 1U;
        if (sweep.phase == SWEEP_REVERSE)
        {
            if (fabs(p.heading) * 180.0 / PI > max_reverse_heading_deg) max_reverse_heading_deg = fabs(p.heading) * 180.0 / PI;
            if (!reversing) reverse_heading = p.heading;
            reversing = 1;
            double drift = fabs(p.heading - reverse_heading) * 180.0 / PI;
            if (drift > max_reverse_drift_deg) max_reverse_drift_deg = drift;
        }
        else
            reversing = 0;
        state.motor_stopped = stopped_ticks >= 8U;
        state.motion_busy = plan.active;
        state.motion_failed = plan.failed;
        state.motion_sequence = plan.sequence;
        double sy = p.y + SWEEP_SENSOR_FORWARD_MM * cos(p.heading);
        if (c->face_mm - sy < min_range_mm)
        {
            min_range_mm = c->face_mm - sy;
            if (getenv("SWEEPDBG"))
                fprintf(stderr, "t=%u phase=%u side=%u y=%.1f sy=%.1f hd=%.2f\n", (unsigned)now, sweep.phase,
                       sweep.side, p.y, sy, p.heading * 180 / PI);
        }
        if (state.sweep_sampling && ++sweep_ping_due >= 3U)
        {
            sweep_ping_due = 0;
            state.sweep_ping_cm = echo(c, &p, state.sweep_head_deg, &pings);
            ++state.sweep_ping_seq;
            if (getenv("SWEEPPINGS"))
                fprintf(stderr, "side %u cm %d hist %02x faces %u resolved %u\n", sweep.side,
                        (int)state.sweep_ping_cm, (unsigned)sweep.history, (unsigned)sweep.face_count,
                        (unsigned)sweep.resolved);
        }
    }
    assert(!state.sweep_active);
    /* Never closer to the face than the start position. */
    assert(min_range_mm >= c->face_mm - SWEEP_SENSOR_FORWARD_MM - 3.0); /* never nearer than the start */
    *width_mm = state.apparent_width_available ? (int32_t)state.apparent_width_cm * 10 : 0;
    if (getenv("SWEEPDBG"))
        fprintf(stderr, "W=%.0f c=%.0f D=%.0f faults=%d -> edges R %d mm @%u cm, L %d mm @%u cm, width %d\n",
                c->width_mm, c->centre_mm, c->face_mm, c->fault_every, (int)sweep.edge_x_mm[0],
                sweep.edge_cm[0], (int)sweep.edge_x_mm[1], sweep.edge_cm[1], (int)*width_mm);
    *reason = state.sweep_reason;
    *duration = state.scan_duration_ms;
    /* Returned near the start pose: square again, never forward of it. */
    if (state.scan_status == SCAN_COMPLETE)
    {
        bool near = fabs(p.heading) < 2.0 * PI / 180.0 && fabs(p.x) < 30.0 && p.y <= 3.0 && p.y > -40.0;
        if (!near)
            fprintf(stderr, "pose x=%.1f y=%.1f heading=%.2f\n", p.x, p.y, p.heading * 180 / PI);
        assert(near);
    }
    return state.scan_status;
}

int main(void)
{
    const double widths[] = {80, 118, 160, 200};
    const double centres[] = {-20, 0, 25};
    const double faces[] = {280, 380};
    double worst = 0;
    uint32_t longest = 0;
    for (unsigned f = 0; f < 2U; ++f)
        for (unsigned w = 0; w < 4U; ++w)
            for (unsigned k = 0; k < 3U; ++k)
            {
                /* A 20 cm face is within reach only when roughly centred. */
                double centre = widths[w] > 170 ? centres[k] * 0.8 : centres[k];
                Scene c = {widths[w], centre, faces[f], 248, 0, 0, 0};
                int32_t width;
                unsigned reason;
                uint32_t duration;
                unsigned status = run(&c, &width, &reason, &duration);
                if (status != SCAN_COMPLETE)
                {
                    fprintf(stderr, "width %.0f centre %.0f face %.0f: status %u reason %u resolved %u\n",
                            widths[w], centre, faces[f], status, reason, sweep.resolved);
                    assert(false);
                }
                double error = width - widths[w];
                if (fabs(error) > worst) worst = fabs(error);
                if (duration > longest) longest = duration;
                assert(fabs(error) <= 15.0);
                assert(duration < SWEEP_LIMIT_MS);
            }
    /* Regression for the 11 Nov bench run: if the chassis turned the other way
     * (body and head facing the same side) the face echo is never found. */
    {
        chassis_sign = -SWEEP_CHASSIS_TURN_SIGN;
        Scene c = {118, 0, 380, 248, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        assert(status != SCAN_COMPLETE && !width);
        assert(duration < SWEEP_LIMIT_MS);
        chassis_sign = SWEEP_CHASSIS_TURN_SIGN;
    }
    /* 11 Nov bench: background only 12 cm behind the face plane on both sides. */
    for (unsigned k = 0; k < 3U; ++k)
    {
        Scene c = {118, centres[k], 380, -12, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        if (status != SCAN_COMPLETE || fabs(width - 118.0) > 15.0)
            fprintf(stderr, "near background: status %u width %d\n", status, (int)width);
        assert(status == SCAN_COMPLETE && fabs(width - 118.0) <= 15.0);
    }
    /* 11 Nov bench: alternating face/background echoes in the edge zone. */
    mix_zone = 1;
    for (unsigned k = 0; k < 3U; ++k)
    {
        Scene c = {118, centres[k], 330, 97, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        if (status != SCAN_COMPLETE || fabs(width - 118.0) > 15.0)
            fprintf(stderr, "mixed edge zone: status %u width %d\n", status, (int)width);
        assert(status == SCAN_COMPLETE && fabs(width - 118.0) <= 15.0);
    }
    mix_zone = 0;
    /* 11 Nov bench: isolated stray echoes (one in 6, and pairs 3 apart) on the face
     * must not create early false edges. */
    for (unsigned every = 4; every <= 6U; ++every)
    {
        stray_every = every;
        Scene c = {118, 0, 300, 97, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        if (status != SCAN_COMPLETE || fabs(width - 118.0) > 15.0)
            fprintf(stderr, "stray echoes 1/%u: status %u width %d\n", every, status, (int)width);
        assert(status == SCAN_COMPLETE && fabs(width - 118.0) <= 15.0);
    }
    stray_every = 0;
    /* 11 Nov bench: corner echoes past the edge, as a step and as a gradual rise
     * that previously led the rule on to the later wall jump. */
    for (corner_mode = 1; corner_mode <= 2; ++corner_mode)
        for (unsigned k = 0; k < 3U; ++k)
        {
            Scene c = {118, centres[k], 300, 90, 0, 0, 0};
            int32_t width;
            unsigned reason;
            uint32_t duration;
            unsigned status = run(&c, &width, &reason, &duration);
            if (status != SCAN_COMPLETE || fabs(width - 118.0) > 15.0)
                fprintf(stderr, "corner mode %d centre %.0f: status %u width %d\n", corner_mode,
                        centres[k], status, (int)width);
            assert(status == SCAN_COMPLETE && fabs(width - 118.0) <= 15.0);
        }
    corner_mode = 0;
    /* 12 Nov bench (21 cm box): a sustained corner zone past the edge (runs 3/4)
     * must give the onset, not the later jump; a clean drop-out at the edge
     * (run 2) the edge itself; an early stray far pair (run 5) no edge. */
    for (unsigned k = 0; k < 3U; ++k)
    {
        const struct { double width; int mode, pair; double background; } cases[] = {
            /* 210 + a 4 cm corner zone is beyond the 15 deg passes' ~14 cm reach; with
             * the sonar aimed slightly away from the box the corner drops out promptly. */
            {118, 3, -1, 90}, {118, 3, -1, 90}, {210, 0, -1, ULTRASONIC_NO_RETURN},
            {118, 0, -1, ULTRASONIC_NO_RETURN}, {210, 0, 30, 90}, {118, 0, 30, 90}};
        for (unsigned i = 0; i < 6U; ++i)
        {
            corner_mode = cases[i].mode;
            stray_pair_at = cases[i].pair;
            /* 15 deg passes reach a 21 cm face only when centred within about 1.25 cm. */
            double centre = cases[i].width > 170 ? centres[k] * 0.5 : centres[k];
            Scene c = {cases[i].width, centre, 278, cases[i].background, 0, 0, 0};
            int32_t width;
            unsigned reason;
            uint32_t duration;
            unsigned status = run(&c, &width, &reason, &duration);
            if (status != SCAN_COMPLETE || fabs(width - cases[i].width) > 15.0)
                fprintf(stderr, "12 Nov case %u centre %.0f: status %u width %d\n", i, centre, status,
                        (int)width);
            assert(status == SCAN_COMPLETE && fabs(width - cases[i].width) <= 15.0);
        }
    }
    corner_mode = 0;
    stray_pair_at = -1;
    /* 11 Nov bench set h: +3/+4 cm oblique jitter on the face fired the old 3 cm
     * rule early (widths 15/16/15 cm for the 11.8 cm box). */
    jitter = 1;
    for (unsigned k = 0; k < 3U; ++k)
    {
        Scene c = {118, centres[k], 300, 87, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        if (status != SCAN_COMPLETE || fabs(width - 118.0) > 15.0)
            fprintf(stderr, "face jitter centre %.0f: status %u width %d\n", centres[k], status, (int)width);
        assert(status == SCAN_COMPLETE && fabs(width - 118.0) <= 15.0);
    }
    jitter = 0;
    /* 12 Nov bench: one wheel 8 % slower in reverse. The heading hold keeps the
     * sweep straight, so the width stays right and the heading barely drifts. */
    reverse_mismatch = 0.08;
    for (unsigned k = 0; k < 3U; ++k)
    {
        Scene c = {118, centres[k], 278, 90, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        if (status != SCAN_COMPLETE || fabs(width - 118.0) > 15.0 || max_reverse_drift_deg > 1.5)
            fprintf(stderr, "reverse mismatch centre %.0f: status %u width %d drift %.2f deg\n", centres[k], status,
                    (int)width, max_reverse_drift_deg);
        assert(status == SCAN_COMPLETE && fabs(width - 118.0) <= 15.0 && max_reverse_drift_deg <= 1.5);
    }
    reverse_mismatch = 0.0;
    /* 11 Nov bench: a brief encoder glitch mid-sweep is tolerated; a long one aborts. */
    {
        Scene c = {118, 0, 300, 97, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        glitch_at_ms = 9000;
        glitch_ms = 200;
        assert(run(&c, &width, &reason, &duration) == SCAN_COMPLETE && fabs(width - 118.0) <= 15.0);
        glitch_ms = 600;
        assert(run(&c, &width, &reason, &duration) == SCAN_ABORTED && reason == SWEEP_ABORT_ENCODER);
        glitch_ms = 0;
    }
    /* Mission mode: runs with Wi-Fi and broker down, measures the same, and
     * GP21 (is_running cleared) stops it immediately with no result. */
    mission_mode = 1;
    {
        Scene c = {125, 0, 278, 90, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        if (status != SCAN_COMPLETE || fabs(width - 125.0) > 15.0)
            fprintf(stderr, "mission: status %u reason %u width %d\n", status, reason, (int)width);
        assert(status == SCAN_COMPLETE && fabs(width - 125.0) <= 15.0);
        Scene stop = {125, 0, 278, 90, 0, 6000, 0};
        assert(run(&stop, &width, &reason, &duration) == SCAN_ABORTED && reason == SWEEP_ABORT_EPOCH && !width);
        assert(!state.sweep_active && !state.sweep_mission);
    }
    mission_mode = 0;
    /* 12 Nov evening: in-place turns came out 12 / 20 deg for a 12.5 deg command.
     * With the compass the body reaches 15 deg however the wheels slip, and
     * the width stays right; the encoder-only turn under-turns. */
    for (unsigned k = 0; k < 2U; ++k)
    {
        turn_slip = k ? 0.6 : 1.4;
        Scene c = {215, 0, 278, 90, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        if (status != SCAN_COMPLETE || fabs(width - 215.0) > 15.0 || fabs(max_reverse_heading_deg - 15.0) > 2.5)
            fprintf(stderr, "turn slip %.1f: status %u width %d body %.1f deg\n", turn_slip, status, (int)width,
                    max_reverse_heading_deg);
        assert(status == SCAN_COMPLETE && fabs(width - 215.0) <= 15.0);
        assert(fabs(max_reverse_heading_deg - 15.0) <= 2.5);
        no_imu = 1;
        (void)run(&c, &width, &reason, &duration);
        assert(fabs(max_reverse_heading_deg - 15.0) > 2.5); /* encoder turn misses 15 deg */
        no_imu = 0;
    }
    turn_slip = 1.0;
    /* 12 Nov: backed into something; the wheels stop. Abort within about a
     * second instead of pushing until the time cap. */
    {
        Scene c = {125, 0, 278, 90, 0, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        blocked_at_ms = 5000;
        assert(run(&c, &width, &reason, &duration) == SCAN_ABORTED && reason == SWEEP_ABORT_MOTION && !width);
        if (duration > 6500U) fprintf(stderr, "stall abort took %u ms\n", (unsigned)duration);
        assert(duration <= 6500U);
        blocked_at_ms = 0;
    }
    /* Intermittent echo faults are ignored, not counted as background. */
    {
        Scene c = {118, 0, 380, 248, 7, 0, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        unsigned status = run(&c, &width, &reason, &duration);
        if (status != SCAN_COMPLETE || fabs(width - 118.0) > 15.0)
            fprintf(stderr, "faults: status %u reason %u width %d resolved %u\n", status, reason, (int)width,
                    sweep.resolved);
        assert(status == SCAN_COMPLETE && fabs(width - 118.0) <= 15.0);
    }
    /* GP21 / STOP (epoch change) mid-sweep: stop immediately, no result. */
    {
        Scene c = {118, 0, 380, 248, 0, 4000, 0};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        assert(run(&c, &width, &reason, &duration) == SCAN_ABORTED && reason == SWEEP_ABORT_EPOCH && !width);
        assert(!state.diagnostic_scan && !state.profile_ready);
    }
    /* Broker loss aborts. */
    {
        Scene c = {118, 0, 380, 248, 0, 0, 6000};
        int32_t width;
        unsigned reason;
        uint32_t duration;
        assert(run(&c, &width, &reason, &duration) == SCAN_ABORTED && reason == SWEEP_ABORT_LINK);
    }
    /* No forward target: refuse to start, never move. */
    {
        memset(&state, 0, sizeof(state));
        state.application_ready = state.ultrasonic_enabled = state.wifi_connected = state.mqtt_connected = 1;
        state.encoder_valid = state.encoder_calibrated = state.motor_stopped = 1;
        state.servo_pwm_status = 1;
        assert(robot_scan_request_locked(&state));
        assert(!width_sweep_start_locked(&sweep, &state, 1000));
        assert(state.scan_status == SCAN_NO_RETURNS && !state.diagnostic_scan && !state.sweep_active);
    }
    /* A face too wide for the reverse limit: partial result, no invented width. */
    {
        Scene c = {500, 0, 380, 248, 0, 0, 0}; /* 40 cm is within the 56 cm reverse reach */
        int32_t width;
        unsigned reason;
        uint32_t duration;
        assert(run(&c, &width, &reason, &duration) == SCAN_PARTIAL && !width);
    }
    /* The motion gate rejects over-speed targets and foreign epochs. */
    state.sweep_active = state.diagnostic_scan = 1;
    state.sweep_epoch = state.control_epoch;
    state.navigation_timestamp_ms = 5000;
    assert(width_sweep_motion_permitted_locked(&state, 5000, -50, -50));
    assert(!width_sweep_motion_permitted_locked(&state, 5000, -200, -200));
    ++state.control_epoch;
    assert(!width_sweep_motion_permitted_locked(&state, 5000, 0, 0));
    printf("Width sweep: 24 simulated faces (8-20 cm, offset -2..+2.5 cm, 28/38 cm) within %.1f mm, "
           "longest %u ms; faults ignored; GP21/broker abort, no-target and over-wide cases passed.\n",
           worst, (unsigned)longest);
    return 0;
}
