#include "cmd_dispatcher.h"
#include "robot_state.h"
#include "motor.h"
#include "robot_actions.h"
#include <tm/tmonitor.h>

#define RP_TIMER_RAWL 0x40054028

static inline UW get_time_ms(void) {
    return in_w(RP_TIMER_RAWL) / 1000;
}

static INT parse_int(const char *s) {
    INT res = 0; BOOL neg = FALSE;
    while (*s == ' ' || *s == '=') s++;
    if (*s == '-') { neg = TRUE; s++; }
    while (*s >= '0' && *s <= '9') { res = res * 10 + (*s - '0'); s++; }
    return neg ? -res : res;
}

static INT str_cmp(const char *a, const char *b) {
    while (*a && *a == *b) { a++; b++; }
    return (UB)*a - (UB)*b;
}

static INT str_ncmp(const char *a, const char *b, INT n) {
    while (n && *a && *a == *b) { a++; b++; n--; }
    return (n == 0) ? 0 : ((UB)*a - (UB)*b);
}

void cmd_dispatcher_execute(const char *raw) {
    const char *s = raw;

    /* Strip MQTT protocol prefixes if present */
    if (str_ncmp(s, "CMD:", 4) == 0)  s += 4;
    if (str_ncmp(s, "TUNE:", 5) == 0) s += 5;

    RobotState *st = robot_state_get();
    robot_state_lock();

    /* --- Run / Arm Commands --- */
    if (str_cmp(s, "START") == 0 || str_cmp(s, "RUN") == 0 || str_cmp(s, "RESUME") == 0 ||
        str_cmp(s, "start") == 0 || str_cmp(s, "run") == 0 || str_cmp(s, "resume") == 0) {
        st->is_running = TRUE;
        st->manual_override = FALSE;
        st->current_action = ACT_LINE_FOLLOW;
        tm_printf((UB*)"[DISPATCH] Started Line Following\n");
    }
    /* --- Stop / Standby --- */
    else if (str_cmp(s, "STOP") == 0 || str_cmp(s, "stop") == 0) {
        st->is_running = FALSE;
        st->manual_override = FALSE;
        st->current_action = ACT_STOP;
        motor_stop();
        tm_printf((UB*)"[DISPATCH] Stopped -> STANDBY\n");
    }
    /* --- Directional Maneuver Overrides --- */
    else if (str_cmp(s, "STRAIGHT") == 0) {
        st->current_action = ACT_STRAIGHT; st->manual_override = TRUE;
    } else if (str_cmp(s, "LEFT") == 0) {
        st->current_action = ACT_TURN_LEFT; st->manual_override = TRUE;
    } else if (str_cmp(s, "RIGHT") == 0) {
        st->current_action = ACT_TURN_RIGHT; st->manual_override = TRUE;
    } else if (str_cmp(s, "UTURN_L") == 0) {
        st->current_action = ACT_UTURN_LEFT; st->manual_override = TRUE;
    } else if (str_cmp(s, "UTURN_R") == 0) {
        st->current_action = ACT_UTURN_RIGHT; st->manual_override = TRUE;
    }
    /* --- Live PD Gain & Speed Tuning --- */
    else if (str_ncmp(s, "KP", 2) == 0 || str_ncmp(s, "kp", 2) == 0) {
        st->kp_gain = parse_int(s + 2);
        tm_printf((UB*)"[DISPATCH] KP set to %d\n", st->kp_gain);
    } else if (str_ncmp(s, "KD", 2) == 0 || str_ncmp(s, "kd", 2) == 0) {
        st->kd_gain = parse_int(s + 2);
        tm_printf((UB*)"[DISPATCH] KD set to %d\n", st->kd_gain);
    } else if (str_ncmp(s, "SPD", 3) == 0 || str_ncmp(s, "spd", 3) == 0) {
        st->base_speed = parse_int(s + 3);
        tm_printf((UB*)"[DISPATCH] BASE_SPEED set to %d\n", st->base_speed);
    }
    /* --- Barcode Remapping (MAP:<CHAR>=<ACTION>) --- */
    else if (str_ncmp(raw, "MAP:", 4) == 0) {
        char code = raw[4];
        const char *act_str = raw + 6;
        RobotAction a = ACT_LINE_FOLLOW;

        if (str_cmp(act_str, "STRAIGHT") == 0)    a = ACT_STRAIGHT;
        else if (str_cmp(act_str, "LEFT") == 0)    a = ACT_TURN_LEFT;
        else if (str_cmp(act_str, "RIGHT") == 0)   a = ACT_TURN_RIGHT;
        else if (str_cmp(act_str, "UTURN_L") == 0) a = ACT_UTURN_LEFT;
        else if (str_cmp(act_str, "UTURN_R") == 0) a = ACT_UTURN_RIGHT;
        else if (str_cmp(act_str, "STOP") == 0)    a = ACT_STOP;

        robot_actions_set_mapping(code, a);
        tm_printf((UB*)"[DISPATCH] Mapped '%c' -> %s\n", code, robot_action_to_string(a));
    }

    robot_state_unlock();
}
