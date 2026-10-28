/* Isolated subsystem tests deliberately omit optional diagnostic transport.
 * The dedicated test_robot_diagnostics exercises the real queue and codec. */
#include "robot_diagnostics.h"
bool robot_diagnostics_init(void)
{
    return true;
}
void robot_diagnostics_set_session(uint32_t session)
{
    (void)session;
}
void robot_diagnostics_publish_failed(void)
{
}
#ifndef NETWORK_DIAG_TEST
size_t robot_diagnostics_take(uint8_t out[ROBOT_DIAGNOSTIC_BYTES], uint32_t now)
{
    (void)out;
    (void)now;
    return 0;
}
#endif
void robot_diagnostics_sonar_raw(uint32_t now, unsigned angle, unsigned phase, int cm,
                                 unsigned attempt)
{
    (void)now;
    (void)angle;
    (void)phase;
    (void)cm;
    (void)attempt;
}
void robot_diagnostics_sonar_ray(uint32_t now, unsigned angle, unsigned phase, unsigned cm,
                                 unsigned count, unsigned attempts)
{
    (void)now;
    (void)angle;
    (void)phase;
    (void)cm;
    (void)count;
    (void)attempts;
}
void robot_diagnostics_imu_raw(const imu_sample_t *sample)
{
    (void)sample;
}
void robot_diagnostics_snapshot(uint32_t now, const RobotState *s, const buddy4_snapshot_t *imu,
                                uint8_t faults)
{
    (void)now;
    (void)s;
    (void)imu;
    (void)faults;
}
void robot_diagnostics_command(uint32_t now, unsigned opcode, unsigned operation, unsigned outcome,
                               uint16_t sequence)
{
    (void)now;
    (void)opcode;
    (void)operation;
    (void)outcome;
    (void)sequence;
}
