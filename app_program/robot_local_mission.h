#ifndef ROBOT_LOCAL_MISSION_H
#define ROBOT_LOCAL_MISSION_H
#if BUDDY1
/* Local controller task API. Never invoke from an MQTT callback.
 * Physical button / serial start policy must be selected by the team. */
void robot_local_mission_start(void);
void robot_local_mission_stop(void);
#endif
#endif
