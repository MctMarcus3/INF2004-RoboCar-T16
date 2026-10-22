#include "robot_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void) {
    RobotState s={0};s.current_action=ACT_STOP;s.is_running=1;s.obstacle_detected=1;
    s.line_left=1;s.last_barcode=robot_barcode_id('S');s.encoder_calibrated=1;s.encoder_valid=1;
    s.left_speed_dcms=-1000;s.right_speed_dcms=1000;s.left_target_dcms=0;s.right_target_dcms=-500;
    s.left_pwm=-20;s.right_pwm=55;s.front_distance_cm=400;
    s.left_encoder_count=0x12345678;s.right_encoder_count=0xfedcba98;
    s.left_encoder_invalid=0x4321;s.right_encoder_invalid=0x8765;
    const uint8_t expected[26]={0xaa,0x55,0x6e,0xdc,0x00,0x80,0x3e,0xfa,0xe8,0x03,0xb5,0x09,0xf9,0xe3,0x59,0xd1,0x48,0x60,0xea,0x72,0xfb,0x87,0x0c,0x95,0x1d,0x02};
    uint8_t out[26];assert(robot_telemetry_encode(&s,31,0x55aa,out));
    assert(!memcmp(out,expected,sizeof(out)));
    RobotCommand command;
    robot_actions_init();
    assert(robot_actions_get_for_code('A')==ACT_STRAIGHT);
    for (unsigned code=0;code<39;++code) for (unsigned action=0;action<7;++action) {
        robot_actions_set_mapping(robot_barcode_char((uint8_t)code),(RobotAction)action);
        assert(robot_actions_get_for_code(robot_barcode_char((uint8_t)code))==(RobotAction)action);
    }
    for(unsigned i=0;i<7;++i) {
        uint8_t p=(uint8_t)i;assert(robot_command_decode(&p,1,&command));
        robot_command_apply(&command,&s);
        assert(s.manual_override==(i>=2));
        if(i==0) assert(!s.is_running && s.current_action==ACT_STOP);
        if(i==1) assert(s.is_running && s.current_action==ACT_LINE_FOLLOW);
    }
    for(unsigned code=0;code<39;++code) for(unsigned action=0;action<7;++action) {
        unsigned packed=7|(code<<3)|(action<<9);uint8_t p[2]={(uint8_t)packed,(uint8_t)(packed>>8)};
        assert(robot_command_decode(p,2,&command) && command.code==code && command.action==action);
    }
    uint8_t bad[]={0xff,0xff};assert(!robot_command_decode(bad,2,&command));
    bad[0]=8;assert(!robot_command_decode(bad,1,&command));
    bad[0]=0;assert(!robot_command_decode(bad,2,&command));
    s.last_barcode=63;s.front_distance_cm=401;assert(!robot_telemetry_encode(&s,0,0,out));
    printf("Vehicle protocol: golden 202-bit frame, zero STOP, all 273 mappings and bounds; RobotState=%zu bytes.\n",sizeof(s));
}
