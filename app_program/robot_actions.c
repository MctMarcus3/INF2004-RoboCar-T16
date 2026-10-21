#include "robot_actions.h"

#define MAX_MAPPINGS 12

static BarcodeMapping mappings[MAX_MAPPINGS] = {
    {'A', ACT_STRAIGHT},    {'1', ACT_STRAIGHT},
    {'B', ACT_TURN_LEFT},   {'2', ACT_TURN_LEFT},
    {'C', ACT_TURN_RIGHT},  {'3', ACT_TURN_RIGHT},
    {'D', ACT_UTURN_LEFT},  {'4', ACT_UTURN_LEFT},
    {'E', ACT_UTURN_RIGHT}, {'5', ACT_UTURN_RIGHT},
    {'S', ACT_STOP},        {'0', ACT_STOP}
};
static INT mapping_count = 12;

void robot_actions_init(void) {}

void robot_actions_set_mapping(char code, RobotAction act) {
    for (int i = 0; i < mapping_count; i++) {
        if (mappings[i].code == code) {
            mappings[i].action = act;
            return;
        }
    }
    if (mapping_count < MAX_MAPPINGS) {
        mappings[mapping_count].code = code;
        mappings[mapping_count].action = act;
        mapping_count++;
    }
}

RobotAction robot_actions_get_for_code(char code) {
    for (int i = 0; i < mapping_count; i++) {
        if (mappings[i].code == code) {
            return mappings[i].action;
        }
    }
    return ACT_LINE_FOLLOW;
}

const char* robot_action_to_string(RobotAction act) {
    switch (act) {
        case ACT_STRAIGHT:    return "STRAIGHT";
        case ACT_TURN_LEFT:   return "TURN_LEFT";
        case ACT_TURN_RIGHT:  return "TURN_RIGHT";
        case ACT_UTURN_LEFT:  return "UTURN_LEFT";
        case ACT_UTURN_RIGHT: return "UTURN_RIGHT";
        case ACT_STOP:        return "STOP";
        default:              return "LINE_FOLLOW";
    }
}
