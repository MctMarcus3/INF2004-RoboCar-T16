/* Host simulation of the mission obstacle bypass after a width sweep
 * (navigation_logic.c with ROBOT_WIDTH_SWEEP). A straight line along y = 0,
 * a box on it, and the robot stopped 20 cm from the box face with the sweep
 * result already published. The real motion planner drives a differential
 * robot with the bench errors (encoders over-read: true = 0.86 x encoder,
 * true track 115 mm, planner "left" turns the car physically right). The
 * robot must go around the nearer edge without the body touching the box,
 * find the line again, turn onto it and hand back to line following.
 * No hardware is accessed. */
#include "navigation_logic.h"
#include "robot_scan.h"
#include "motion_plan.h"
#include "width_sweep.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846

typedef struct
{
    double x, y, heading; /* axle position (mm, x right), heading rad, positive left */
    double left, right;   /* encoder wheel travel (mm) */
} Pose;

static int edge_wire(double outward_mm)
{
    return (int)lround(outward_mm) + 201;
}

/* Box: width w centred at cx, near face at y = face, depth 200 mm. */
static bool body_hits_box(const Pose *p, double w, double cx, double face)
{
    /* Robot body: 160 x 200 mm rectangle, axle 50 mm behind its centre. */
    for (int i = -4; i <= 4; ++i)
        for (int j = -4; j <= 4; ++j)
        {
            double bx = i * 20.0, by = j * 25.0 + 50.0; /* body frame: x right, y forward */
            double wx = p->x + bx * cos(p->heading) - by * sin(p->heading);
            double wy = p->y + bx * sin(p->heading) + by * cos(p->heading);
            if (wx > cx - w / 2 && wx < cx + w / 2 && wy > face && wy < face + 200.0) return true;
        }
    return false;
}

static void run(double width, double centre, int expect_left)
{
    NavigationCore n;
    navigation_core_init(&n);
    MotionPlan plan = {0};
    RobotState s = {0};
    Pose p = {0};
    const double face = 78.0 + 200.0; /* sonar 78 mm ahead of the axle, 20 cm from the face */
    s.is_running = 1;
    s.encoder_valid = s.encoder_calibrated = 1;
    s.motor_stopped = 1;
    s.range_valid = 1;
    s.line_state = LINE_ON_TRACK;
    s.base_speed_dcms = 80;
    /* Mission is in NAV_SCAN; the sweep has just published its result. */
    n.state = NAV_SCAN;
    s.nav_state = NAV_SCAN;
    s.profile_ready = 1;
    s.profile_sequence = 1;
    s.scan_status = SCAN_COMPLETE;
    s.scan_targeted = 1;
    s.closest_distance_cm = 20;
    s.right_clearance_cm = (unsigned)edge_wire(centre + width / 2);
    s.left_clearance_cm = (unsigned)edge_wire(width / 2 - centre);
    unsigned turns = 0;
    int first_turn_physical = 0;
    uint16_t last = n.request.sequence;
    bool followed = false;
    double min_line_seen_y = 1e9;
    for (uint32_t now = 1000; now < 120000U; now += 20U)
    {
        s.range_timestamp_ms = now;
        /* Forward range: the box when it is straight ahead, else open track. */
        double sx = p.x - 78.0 * sin(p.heading), sy = p.y + 78.0 * cos(p.heading);
        bool facing_box = fabs(p.heading) < 0.35 && sx > centre - width / 2 && sx < centre + width / 2 && sy < face;
        s.front_distance_cm = facing_box ? (unsigned)lround((face - sy) / 10.0) : 150U;
        /* IR sensors 60 mm ahead of the axle see the 18 mm wide line at x = 0. */
        double ix = p.x - 60.0 * sin(p.heading);
        s.line_state = fabs(ix) < 9.0 ? LINE_ON_TRACK : LINE_LOST;
        if (s.line_state == LINE_ON_TRACK && n.state == NAV_BYPASS && p.y < min_line_seen_y) min_line_seen_y = p.y;
        navigation_core_step(&n, &s, ACT_LINE_FOLLOW, now);
        assert(n.state != NAV_FAULT);
        if (n.request.sequence != last)
        {
            last = n.request.sequence;
            if (n.request.mode == MOTION_TURN && n.state == NAV_BYPASS)
            {
                /* Physical direction of the planner request on this chassis. */
                int physical = SWEEP_CHASSIS_TURN_SIGN * (n.request.angle_ddeg > 0 ? 1 : -1);
                if (!turns) first_turn_physical = physical;
                ++turns;
            }
        }
        bool permitted = s.is_running && !s.safety_stop &&
            s.front_distance_cm > (n.request.mode == MOTION_TURN ? 15U : 25U);
        int16_t lt = 0, rt = 0;
        motion_plan_update(&plan, &n.request, s.left_distance_mm, s.right_distance_mm, now, permitted,
                           ROBOT_TRACK_WIDTH_MM, &lt, &rt);
        double dl = lt * 0.02, dr = rt * 0.02; /* encoder mm per 20 ms */
        double pl = dl * 0.86, pr = dr * 0.86, ds = (pl + pr) / 2.0;
        double dpsi = SWEEP_CHASSIS_TURN_SIGN * (pr - pl) / 115.0, mid = p.heading + dpsi / 2.0;
        p.x -= ds * sin(mid);
        p.y += ds * cos(mid);
        p.heading += dpsi;
        p.left += dl;
        p.right += dr;
        s.left_distance_mm = (int32_t)lround(p.left);
        s.right_distance_mm = (int32_t)lround(p.right);
        s.motion_sequence = plan.sequence;
        s.motion_busy = plan.active;
        s.motion_failed = plan.failed;
        s.motor_stopped = !lt && !rt;
        if (body_hits_box(&p, width, centre, face))
        {
            fprintf(stderr, "collision: w %.0f c %.0f at x %.0f y %.0f h %.1f stage %u\n", width, centre, p.x, p.y,
                    p.heading * 180 / PI, n.stage);
            assert(false);
        }
        if (n.state == NAV_FOLLOW)
        {
            followed = true;
            break;
        }
    }
    if (!followed || first_turn_physical != (expect_left ? 1 : -1) || fabs(p.x) > 40.0 ||
        fabs(p.heading) > 12.0 * PI / 180.0 || p.y < face + 200.0)
        fprintf(stderr, "w %.0f c %.0f: followed %d first %d end x %.0f y %.0f heading %.1f line first seen y %.0f\n",
                width, centre, followed, first_turn_physical, p.x, p.y, p.heading * 180 / PI, min_line_seen_y);
    assert(followed);
    assert(first_turn_physical == (expect_left ? 1 : -1)); /* around the nearer edge */
    assert(turns >= 4);
    assert(fabs(p.x) <= 40.0);                       /* back on the line */
    assert(fabs(p.heading) <= 12.0 * PI / 180.0);    /* heading along it */
    assert(p.y >= face + 200.0);                     /* past the box */
    assert(s.is_running && !s.safety_stop);
}

int main(void)
{
    /* Box offset to the right: the left edge is nearer, go left; and mirrored. */
    run(125, 20, 1);
    run(125, -20, 0);
    run(215, 10, 1);
    run(215, -10, 0);
    run(100, 0, 0); /* tie: right */
    /* No edge found: the mission stays stopped (fault), never guesses a side. */
    NavigationCore n;
    navigation_core_init(&n);
    RobotState s = {0};
    s.is_running = 1;
    s.range_valid = 1;
    s.range_timestamp_ms = 1000;
    n.state = NAV_SCAN;
    s.profile_ready = 1;
    s.profile_sequence = 1;
    s.scan_status = SCAN_NO_RETURNS;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 1000);
    assert(n.state == NAV_FAULT && !s.is_running && s.safety_stop && n.request.mode == MOTION_STOP);
    assert(s.nav_event == 48U && s.nav_event_seq == 1U); /* reported: sweep found no edge */
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 1020);
    assert(s.nav_event_seq == 1U); /* once per fault, not every step */
    /* An aborted sweep (GP21, timeout, fault) also stops the mission. */
    navigation_core_init(&n);
    memset(&s, 0, sizeof(s));
    s.is_running = 1;
    n.state = NAV_SCAN;
    s.scan_status = SCAN_ABORTED;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 1000);
    assert(n.state == NAV_FAULT && !s.is_running);
    assert(s.nav_event == 49U && s.nav_event_seq == 1U); /* reported: sweep aborted */
    puts("Mission bypass: 12.5 / 21.5 / 10 cm boxes offset either way; nearer side, no body contact, line "
         "reacquired along the original heading past the box; no-edge and aborted sweeps stop (simulated).");
    return 0;
}
