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
#include "robot_diagnostics.h"
_Static_assert(ROBOT_FULL_BYTES == BUDDY1_SNAPSHOT_BYTES, "Wire snapshot size mismatch");

void telemetry_mqtt_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;
#if ROBOT_MQTT_MANUAL_TEST
    unsigned previous_manual_operation = 7U;
#endif
    for (;;)
    {
        bool manual_status = false;
        /* Provisioning and explicit flash save execute in this task on core0,
         * outside all SDK callbacks. USB/network owners never wait on flash. */
        buddy1_console_poll();
        robot_diagnostics_set_session(buddy1_session_id());
        Buddy1Link link;
        uint64_t now = buddy4_time_us();
        if (buddy1_link_read(&link))
        {
            robot_state_lock();
            RobotState *s = robot_state_get();
            s->wifi_connected = link.wifi_connected;
            s->mqtt_connected = link.mqtt_connected;
            if (s->manual_override && (!s->wifi_connected || !s->mqtt_connected))
                robot_manual_safety_stop_locked(s, (uint32_t)(now / 1000U));
            s->wifi_phase = (WifiPhase)link.wifi_phase;
            s->ip_addr = link.ip_addr;
            s->wifi_elapsed_sec = ((uint32_t)(now / 1000U)) / 1000U;
            robot_state_unlock();
            (void)robot_shared_update_fault(FAULT_WIFI_LOSS, !link.wifi_connected);
        }
        for (unsigned budget = 0; budget < 16U; ++budget)
        {
            uint8_t payload[BUDDY1_MAX_COMMAND_BYTES];
            int size = buddy1_command_receive(payload);
            if (size <= 0)
            {
                break;
            }
#if ROBOT_MQTT_MANUAL_TEST
            if (size == MANUAL_COMMAND_BYTES)
            {
                unsigned operation = (payload[0] >> 2U) & 7U;
                uint64_t received_at = buddy4_time_us();
                uint32_t stamp = (uint32_t)(received_at / 1000U);
                bool imu_ready = false;
                if (operation == MANUAL_ARM)
                {
                    buddy4_snapshot_t imu = {0};
                    uint8_t faults;
                    imu_ready = robot_shared_read_imu(received_at, &imu, &faults) &&
                        (imu.flags & IMU_VALID) && (imu.flags & IMU_CALIBRATED) &&
                        !(imu.state & (1U << 5));
                }
                bool accepted = robot_manual_receive_checked(payload, (size_t)size,
                    buddy1_session_id(), stamp, imu_ready) == MANUAL_RESULT_ACCEPTED;
                uint16_t command_sequence = 0;
                for (unsigned bit = 0; bit < 16U; ++bit)
                {
                    command_sequence |=
                        ((uint16_t)(payload[(37U + bit) / 8U] >> ((37U + bit) % 8U)) & 1U) << bit;
                }
                if (operation <= MANUAL_ARM || operation != previous_manual_operation || !accepted)
                    robot_diagnostics_command(stamp, 3U, operation, accepted ? 0U : 1U, command_sequence);
                previous_manual_operation = operation;
                /* The 10 Hz held-button stream can otherwise double the full
                 * telemetry load. ARM and STOP get priority; other results
                 * travel in the regularly scheduled snapshot. */
                manual_status |= operation == MANUAL_ARM || operation == MANUAL_STOP;
                continue;
            }
#endif
            RobotCommand command;
            if (!robot_command_decode(payload, (size_t)size, &command))
            {
                robot_diagnostics_command((uint32_t)(buddy4_time_us() / 1000U), payload[0] & 3U,
                                          63U, 2U, 0);
                continue;
            }
            unsigned outcome = 0;
            if (command.kind == 0)
            {
                if (command.code == 1)
                {
                    robot_state_lock();
                    outcome = robot_scan_request_locked(robot_state_get()) ? 0U : 3U;
                    robot_state_unlock();
                }
                else if (command.code == 2) {
                    robot_state_lock();
                    outcome = buddy4_calibration_request_locked(robot_state_get(),
                        (uint32_t)(buddy4_time_us()/1000U)) ? 0U : 3U;
                    robot_state_unlock();
                }
                else if (command.code == 3) {
                    robot_state_lock();
                    robot_auto_scan_configure_locked(robot_state_get(), command.auto_scan_enabled,
                        command.auto_scan_period_offset, (uint32_t)(buddy4_time_us()/1000U));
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
            robot_diagnostics_command((uint32_t)(buddy4_time_us() / 1000U), command.kind,
                                      command.kind == 0   ? command.code
                                      : command.kind == 2 ? command.code
                                                          : 0,
                                      outcome, 0);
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
        /* Timestamp after both copies: another core can publish between the
         * earlier clock read and acquisition of the snapshot mutex. */
        now = buddy4_time_us();
        uint32_t session = buddy1_session_id();
        if (session)
        {
            robot_diagnostics_snapshot((uint32_t)(now / 1000U), &vehicle, &imu, faults);
            uint8_t payload[ROBOT_FULL_BYTES];
            if (robot_full_encode(&vehicle, &imu, faults, session, 0, (uint32_t)(now / 1000U),
                                  buddy1_period_ms(), payload))
            {
                buddy1_snapshot_publish(payload);
                /* Wake the network owner after the result reaches the bridge.
                 * Otherwise it can spend the request on the previous snapshot. */
                if (manual_status)
                    buddy1_request_status();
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
