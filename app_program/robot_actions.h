#ifndef ROBOT_ACTIONS_H_
#define ROBOT_ACTIONS_H_

#include "buddy4_kernel.h"

typedef enum {
    ACT_LINE_FOLLOW = 0,
    ACT_STRAIGHT,
    ACT_TURN_LEFT,
    ACT_TURN_RIGHT,
    ACT_UTURN_LEFT,
    ACT_UTURN_RIGHT,
    ACT_STOP
} RobotAction;

typedef struct {
    unsigned short code : 6;
    unsigned short action : 3;
} BarcodeMapping;

void robot_actions_init(void);
void robot_actions_set_mapping(char code, RobotAction act);
RobotAction robot_actions_get_for_code(char code);
const char* robot_action_to_string(RobotAction act);

#endif /* ROBOT_ACTIONS_H_ */
