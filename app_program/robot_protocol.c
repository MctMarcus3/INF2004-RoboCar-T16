#include "robot_protocol.h"
#include "buddy4_data.h"
#include <string.h>
bool robot_command_decode(const uint8_t *p, size_t size, RobotCommand *out) {
    if (!p || !out || !size || size > 2) return false;
    unsigned value = p[0] | (size == 2 ? (unsigned)p[1] << 8U : 0U);
    unsigned kind = value & 7U;
    if (kind != 7 && (size != 1 || value > 6)) return false;
    if (kind == 7 && (size != 2 || value >> 12U)) return false;
    unsigned code = (value >> 3U) & 63U, action = (value >> 9U) & 7U;
    if (kind == 7 && (code >= 39 || action > ACT_STOP)) return false;
    out->kind = kind; out->code = code; out->action = action;
    return true;
}
void robot_command_apply(const RobotCommand *command, RobotState *s) {
    static const RobotAction manual[] = {ACT_STRAIGHT, ACT_TURN_LEFT, ACT_TURN_RIGHT,
                                         ACT_UTURN_LEFT, ACT_UTURN_RIGHT};
    if (command->kind == 0) {
        s->is_running = 0; s->manual_override = 0; s->current_action = ACT_STOP;
    } else if (command->kind == 1) {
        s->is_running = 1; s->manual_override = 0; s->current_action = ACT_LINE_FOLLOW;
    } else if (command->kind <= 6) {
        s->manual_override = 1; s->current_action = manual[command->kind-2];
    } else robot_actions_set_mapping(robot_barcode_char(command->code), (RobotAction)command->action);
}
static void put(uint8_t *out, unsigned *offset, uint32_t value, unsigned bits) {
    for (unsigned i = 0; i < bits; ++i, ++*offset)
        if (value & (UINT32_C(1) << i)) out[*offset/8U] |= (uint8_t)(1U << (*offset%8U));
}
bool robot_telemetry_encode(const RobotState *s, uint8_t faults, uint16_t seq,
                            uint8_t out[ROBOT_TELEMETRY_BYTES]) {
    if (!s || !out || (faults & (uint8_t)~FAULT_ALL) || s->current_action > ACT_STOP ||
        (s->last_barcode >= 39U && s->last_barcode != ROBOT_BARCODE_NONE) ||
        s->front_distance_cm > 400U ||
        s->left_speed_dcms < -1000 || s->left_speed_dcms > 1000 ||
        s->right_speed_dcms < -1000 || s->right_speed_dcms > 1000 ||
        s->left_target_dcms < -1000 || s->left_target_dcms > 1000 ||
        s->right_target_dcms < -1000 || s->right_target_dcms > 1000 ||
        s->left_pwm < -100 || s->left_pwm > 100 || s->right_pwm < -100 || s->right_pwm > 100)
        return false;
    memset(out, 0, ROBOT_TELEMETRY_BYTES);
    unsigned at = 0;
#define PUT(value,bits) put(out, &at, (uint32_t)(value), bits)
    PUT(seq,16); PUT(s->current_action,3); PUT(s->is_running,1);
    PUT(s->manual_override,1); PUT(s->obstacle_detected,1);
    PUT(s->line_left,1); PUT(s->line_right,1); PUT(s->last_barcode,6);
    PUT(s->encoder_calibrated,1); PUT(s->encoder_valid,1);
    PUT(s->left_speed_dcms+1000,11); PUT(s->right_speed_dcms+1000,11);
    PUT(s->left_target_dcms+1000,11); PUT(s->right_target_dcms+1000,11);
    PUT(s->left_pwm+100,8); PUT(s->right_pwm+100,8);
    PUT(s->front_distance_cm,9); PUT(faults,5);
    PUT(s->left_encoder_count,32); PUT(s->right_encoder_count,32);
    PUT(s->left_encoder_invalid,16); PUT(s->right_encoder_invalid,16);
#undef PUT
    return at == 202U;
}
