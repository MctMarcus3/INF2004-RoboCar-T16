#ifndef ROBOCAR_NAVIGATION_LOGIC_H
#define ROBOCAR_NAVIGATION_LOGIC_H
#include "robot_state.h"
#include "motion_plan.h"
#include "robot_hardware.h"
#include "PID.h"
#if ROBOT_ADAPTIVE_BYPASS
#include "avoid_logic.h"
#endif
#if ROBOT_WIDTH_PROBE
#include "width_probe.h"
#endif
#if ROBOT_OBSTACLE_BYPASS
#include "obstacle_bypass.h"
#endif
enum
{
    NAV_DISARMED,
    NAV_READY,
    NAV_FOLLOW,
    NAV_BARCODE,
    NAV_OBSTACLE_STOP,
    NAV_SCAN,
    NAV_BYPASS,
    NAV_RECOVERY,
    NAV_FAULT
};
enum
{
    LINE_UNKNOWN,
    LINE_ON_TRACK,
    LINE_LEFT,
    LINE_RIGHT,
    LINE_LOST,
    LINE_JUNCTION
};
typedef struct
{
    MotionRequest request;
    uint32_t since_ms;
    uint32_t curve_since_ms;
    uint16_t barcode_sequence, profile_sequence;
    unsigned int state : 4;
    unsigned int stage : 4;      /* bypass uses 0..8 (sweep), recovery 0..6 */
    unsigned int left_side : 1;
    unsigned int search_left : 1;
    unsigned int line_confirmations : 3;
    unsigned int offset_mm : 9; /* body width 50..500 mm: half-width + 200 <= 450 */
    uint16_t forward_mm;        /* sweep bypass: leg alongside the obstacle */
    PIDController line_pid;
    int32_t line_error_milli;
    uint32_t last_step_ms;
#if ROBOT_ADAPTIVE_BYPASS
    AvoidCore avoid;            /* adaptive bypass and line recovery (avoid_logic.c) */
#endif
#if ROBOT_WIDTH_PROBE
    WidthProbe probe;           /* obstacle width by side-stepping (width_probe.c) */
#endif
#if ROBOT_OBSTACLE_BYPASS
    ObstacleBypass bypass;      /* round the box and back onto the line (obstacle_bypass.c) */
#endif
} NavigationCore;
void navigation_core_init(NavigationCore *core);
void navigation_core_step(NavigationCore *core, RobotState *snapshot, RobotAction mapped_barcode,
                          uint32_t now_ms);
#endif
