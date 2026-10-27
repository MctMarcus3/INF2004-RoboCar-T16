#include "task_telemetry.h"
#include "robot_hardware.h"
#if BUDDY1
#include "buddy1.h"
#include "robot_state.h"
#include "robot_shared.h"
#include "robot_protocol.h"
#include "buddy4_runtime.h"
#include "manual_test.h"
#include "robot_scan.h"
_Static_assert(ROBOT_FULL_BYTES == BUDDY1_SNAPSHOT_BYTES, "Wire snapshot size mismatch");

void telemetry_mqtt_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;
    for (;;)
    {
        /* Provisioning and explicit flash save execute in this task on core0,
         * outside all SDK callbacks. USB/network owners never wait on flash. */
        buddy1_console_poll();
        for (unsigned budget = 0; budget < 16U; ++budget)
        {
            uint8_t payload[BUDDY1_MAX_COMMAND_BYTES];
            int size = buddy1_command_receive(payload);
            if (size <= 0)
            {
                break;
            }
            if (size == MANUAL_COMMAND_BYTES)
            {
                (void)robot_manual_receive(payload, (size_t)size, buddy1_session_id(),
                                           (uint32_t)(buddy4_time_us() / 1000U));
                continue;
            }
            RobotCommand command;
            if (!robot_command_decode(payload, (size_t)size, &command))
            {
                continue;
            }
            if (command.kind == 0)
            {
                if (command.code == 1)
                {
                    robot_state_lock();
                    (void)robot_scan_request_locked(robot_state_get());
                    robot_state_unlock();
                }
                buddy1_request_status();
            }
            else if (command.kind == 1)
            {
                buddy1_set_period_ms((uint16_t)(command.period_offset + 100U));
                buddy1_request_status();
            }
            else
            {
                robot_state_lock();
                robot_command_apply(&command, robot_state_get());
                robot_state_unlock();
                buddy1_request_status();
            }
        }
        Buddy1Link link;
        uint64_t now = buddy4_time_us();
        if (buddy1_link_read(&link))
        {
            robot_state_lock();
            RobotState *s = robot_state_get();
            s->wifi_connected = link.wifi_connected;
            s->mqtt_connected = link.mqtt_connected;
            s->wifi_phase = (WifiPhase)link.wifi_phase;
            s->ip_addr = link.ip_addr;
            s->wifi_elapsed_sec = ((uint32_t)(now / 1000U)) / 1000U;
            robot_state_unlock();
            (void)robot_shared_update_fault(FAULT_WIFI_LOSS, !link.wifi_connected);
        }
        RobotState vehicle;
        robot_state_lock();
        vehicle = *robot_state_get();
        robot_state_unlock();
        buddy4_snapshot_t imu = {0};
        uint8_t faults = FAULT_IMU_FAIL;
        if (!robot_shared_read_imu(now, &imu, &faults))
        {
            imu.flags = IMU_HEIGHT_EXPERIMENTAL;
        }
        uint32_t session = buddy1_session_id();
        if (session)
        {
            uint8_t payload[ROBOT_FULL_BYTES];
            if (robot_full_encode(&vehicle, &imu, faults, session, 0, (uint32_t)(now / 1000U),
                                  buddy1_period_ms(), payload))
            {
                buddy1_snapshot_publish(payload);
            }
        }
        (void)tk_dly_tsk(20);
    }
}
#else
void telemetry_mqtt_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;
    for (;;)
    {
        (void)tk_dly_tsk(1000);
    }
}
#endif
