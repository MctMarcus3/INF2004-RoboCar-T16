.DEFAULT_GOAL := all
CC ?= cc
PYTHON ?= python3
CFLAGS ?= -std=c11 -Wall -Wextra -Wpedantic -Werror -O2
CPPFLAGS += -I../app_program -I../config
ifeq ($(shell uname -s),Darwin)
HOST_GC_SECTIONS = -Wl,-dead_strip
# Apple Clang warns about compile-time encoder capability constants in &&.
CFLAGS += -Wno-constant-logical-operand
else
HOST_GC_SECTIONS = -Wl,--gc-sections
endif
TARGETS = test_control_cadence test_oled_preemption test_lsm303_driver test_robot_diagnostics test_diagnostic_scan test_sonar_gate test_navigation_integration test_barcode_capture test_terrain_height test_config_record test_runtime_profile test_full_protocol test_buddy1_bridge test_offline_test test_wifi_retry test_encoder test_fixed_math test_imu_numeric test_robot_protocol test_motion_feedback test_speed_loop test_mqtt_receive test_pid test_robot_state test_imu_monitor test_buddy4_codec test_robot_shared test_mqtt_publish test_buddy4_runtime buddy4_layout_report
ifneq ($(strip $(PICO_SDK_PATH)),)
TARGETS += test_buddy1_network
TARGETS += test_buddy1_network_manual

test_buddy1_network: test_buddy1_network.c ../app_program/buddy1_network.c diagnostics_stubs.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY1=1 -DNETWORK_DIAG_TEST -DTM_WIFI_DHCP=1 -DTM_WIFI_TCP=0 -DTM_WIFI_STATIC=0 -DTM_WIFI_DNS=1 -DTM_WIFI_JOIN=1 -I../lib/libnet/lwip/include -I"$(PICO_SDK_PATH)/lib/lwip/src/include" -I"$(PICO_SDK_PATH)/src/rp2_common/pico_lwip/include" $^ -o $@

test_buddy1_network_manual: test_buddy1_network.c ../app_program/buddy1_network.c diagnostics_stubs.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY1=1 -DNETWORK_DIAG_TEST -DROBOT_MQTT_MANUAL_TEST=1 -DTM_WIFI_DHCP=1 -DTM_WIFI_TCP=0 -DTM_WIFI_STATIC=0 -DTM_WIFI_DNS=1 -DTM_WIFI_JOIN=1 -I../lib/libnet/lwip/include -I"$(PICO_SDK_PATH)/lib/lwip/src/include" -I"$(PICO_SDK_PATH)/src/rp2_common/pico_lwip/include" $^ -o $@
endif
.PHONY: all test clean syntax
TARGETS += test_imu_recalibration test_manual_actuation
TARGETS += test_motor_output
TARGETS += test_line_follow_test
TARGETS += test_body_scan test_body_scan_wide
TARGETS += test_body_scan_local
TARGETS += test_body_scan_floor
TARGETS += test_body_scan_wide_floor
test_body_scan_wide_floor: test_body_scan.c ../app_program/body_scan.c ../app_program/body_scan_perception.c ../app_program/task_motion.c ../app_program/motion_plan.c ../app_program/PID.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DROBOT_BODY_SCAN=2 -DROBOT_SERVO_RESTRICTED_TRIAL=1 -DROBOT_BODY_SCAN_PWM_LIMIT=35 $^ -o $@
test_body_scan_floor: test_body_scan.c ../app_program/body_scan.c ../app_program/body_scan_perception.c ../app_program/task_motion.c ../app_program/motion_plan.c ../app_program/PID.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DROBOT_BODY_SCAN=1 -DROBOT_SERVO_RESTRICTED_TRIAL=1 -DROBOT_BODY_SCAN_PWM_LIMIT=35 $^ -o $@
test_body_scan_local: test_body_scan_local.c fake_kernel.c ../app_program/body_scan.c ../app_program/robot_navigation.c ../app_program/robot_state.c ../app_program/robot_protocol.c ../app_program/navigation_logic.c ../app_program/robot_values.c ../app_program/robot_actions.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DROBOT_BODY_SCAN=1 -DROBOT_SERVO_RESTRICTED_TRIAL=1 -include stubs/sonar_mmio.h -ffunction-sections -fdata-sections $^ $(HOST_GC_SECTIONS) -pthread -o $@
test_body_scan: test_body_scan.c ../app_program/body_scan.c ../app_program/body_scan_perception.c ../app_program/task_motion.c ../app_program/motion_plan.c ../app_program/PID.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DROBOT_BODY_SCAN=1 -DROBOT_SERVO_RESTRICTED_TRIAL=1 $^ -o $@
test_body_scan_wide: test_body_scan.c ../app_program/body_scan.c ../app_program/body_scan_perception.c ../app_program/task_motion.c ../app_program/motion_plan.c ../app_program/PID.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DROBOT_BODY_SCAN=2 -DROBOT_SERVO_RESTRICTED_TRIAL=1 $^ -o $@
all: $(TARGETS)

test_line_follow_test: test_line_follow_test.c fake_kernel.c ../app_program/line_follow_test.c ../app_program/robot_navigation.c ../app_program/navigation_logic.c ../app_program/task_motion.c ../app_program/motion_plan.c ../app_program/PID.c ../app_program/robot_state.c ../app_program/robot_protocol.c ../app_program/robot_values.c ../app_program/robot_actions.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_LINE_FOLLOW_TEST=1 -include stubs/sonar_mmio.h -ffunction-sections -fdata-sections $^ $(HOST_GC_SECTIONS) -pthread -o $@

test_motor_output: test_motor_output.c ../app_program/motor.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -include stubs/motor_mmio.h $^ -o $@

TARGETS += test_servo_wide
all: test_servo_wide
test_servo_wide: test_servo_output.c ../app_program/servo.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_SERVO_WIDE_TRIAL=1 -include stubs/servo_mmio.h $^ -o $@

TARGETS += test_servo_restricted
all: test_servo_restricted
test_servo_restricted: test_servo_output.c ../app_program/servo.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_SERVO_RESTRICTED_TRIAL=1 -include stubs/servo_mmio.h $^ -o $@

TARGETS += test_edge_focus
all: test_edge_focus
test_edge_focus: test_edge_focus.c ../app_program/obstacle_profile.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@

test_manual_actuation: test_manual_actuation.c fake_kernel.c ../app_program/manual_test.c ../app_program/task_motion.c ../app_program/motion_plan.c ../app_program/PID.c ../app_program/robot_state.c ../app_program/width_sweep.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_MQTT_MANUAL_TEST=1 $^ -pthread -o $@

TARGETS += test_mqtt_manual test_manual_assessment
all: test_mqtt_manual test_manual_assessment
test_mqtt_manual: test_mqtt_manual.c fake_kernel.c ../app_program/manual_test.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DROBOT_MQTT_MANUAL_TEST=1 $^ -pthread -o $@
test_manual_assessment: test_mqtt_manual.c fake_kernel.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@

# Head-scan (no width sweep) configuration; the sweep path has test_width_sweep and test_mission_bypass.
test_sonar_gate: test_sonar_gate.c ../app_program/robot_navigation.c ../app_program/robot_state.c ../app_program/ultrasonic.c ../app_program/navigation_logic.c ../app_program/robot_actions.c ../app_program/robot_values.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DULTRASONIC_HOST_TEST -DROBOT_WIDTH_SWEEP=0 -DROBOT_ADAPTIVE_BYPASS=0 -include stubs/sonar_mmio.h $^ -pthread -o $@

test_navigation_integration: test_navigation_integration.c ../app_program/motion_plan.c ../app_program/navigation_logic.c ../app_program/obstacle_profile.c ../app_program/barcode_decode.c ../app_program/robot_values.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_WIDTH_SWEEP=0 -DROBOT_ADAPTIVE_BYPASS=0 $^ -o $@

test_barcode_capture: test_barcode_capture.c ../app_program/barcode.c ../app_program/barcode_decode.c ../app_program/robot_values.c ../app_program/encoder.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DBARCODE_HOST_TEST $^ -pthread -o $@

test_terrain_height: test_terrain_height.c ../app_program/terrain_height.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@

test_config_record: test_config_record.c ../app_program/config_record.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@

test_runtime_profile: test_runtime_profile.c ../app_program/runtime_profile.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@

test_full_protocol: test_full_protocol.c ../app_program/robot_protocol.c ../app_program/robot_actions.c ../app_program/robot_values.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -o $@

test_buddy1_bridge: test_buddy1_bridge.c ../app_program/buddy1_kernel.c ../app_program/runtime_profile.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY1=1 $^ -pthread -o $@

test_offline_test: test_offline_test.c ../app_program/offline_test.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config $^ -o $@

test_wifi_retry: test_wifi_retry.c ../lib/libwifi/sysdepend/pico_rp2040/wifi_retry.h
	$(CC) $(CFLAGS) $(CPPFLAGS) $< -o $@
test_imu_numeric: test_imu_numeric.c ../app_program/imu_monitor.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_encoder: test_encoder.c ../app_program/encoder.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@
test_fixed_math: test_fixed_math.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_robot_protocol: test_robot_protocol.c ../app_program/robot_protocol.c ../app_program/robot_actions.c ../app_program/robot_values.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -o $@
test_motion_feedback: test_motion_feedback.c fake_kernel.c ../app_program/motion_feedback.c ../app_program/encoder.c ../app_program/robot_state.c ../app_program/robot_shared.c ../app_program/buddy4_data.c ../app_program/offline_test.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_ENCODER_LEFT_COUNTS_PER_METRE=1000 -DROBOT_ENCODER_RIGHT_COUNTS_PER_METRE=1000 $^ -pthread -o $@
test_speed_loop: test_speed_loop.c ../app_program/PID.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_mqtt_receive: test_mqtt_receive.c ../app_program/mqtt_receive.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@
test_pid: test_pid.c ../app_program/PID.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_imu_monitor: test_imu_monitor.c ../app_program/imu_monitor.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_buddy4_codec: test_buddy4_codec.c ../app_program/buddy4_codec.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@
test_robot_shared: test_robot_shared.c fake_kernel.c ../app_program/robot_shared.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@
test_mqtt_publish: test_mqtt_publish.c ../app_program/mqtt_publish_packet.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@
test_buddy4_runtime: test_buddy4_runtime.c fake_kernel.c ../app_program/terrain_height.c ../app_program/buddy4_runtime.c ../app_program/buddy4_utk.c ../app_program/imu_monitor.c ../app_program/fixed_math.c ../app_program/robot_shared.c ../app_program/buddy4_data.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY4_HOST_TEST $^ -pthread -lm -o $@
test_robot_state: test_robot_state.c fake_kernel.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@
buddy4_layout_report: buddy4_layout_report.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -o $@
syntax:
	$(CC) $(CFLAGS) -Wno-unused-parameter -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/buddy4_runtime.c ../app_program/mqtt_client.c ../app_program/buddy4_utk.c ../app_program/PID.c ../app_program/task_motion.c ../app_program/encoder.c ../app_program/encoder_rp2040.c ../app_program/motion_feedback.c ../app_program/task_perception.c ../app_program/task_display.c ../app_program/task_telemetry.c ../app_program/barcode.c ../app_program/motor.c ../app_program/robot_protocol.c ../app_program/robot_actions.c ../app_program/robot_values.c ../app_program/mqtt_receive.c ../app_program/robot_navigation.c ../app_program/motion_plan.c ../app_program/navigation_logic.c ../app_program/obstacle_profile.c ../app_program/barcode_decode.c ../app_program/task_perception.c ../app_program/ultrasonic.c ../app_program/avoid_logic.c ../app_program/scan_profile.c ../app_program/robot_diagnostics.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DTK_SUPPORT_SMP=1 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DROBOT_OFFLINE_TEST=0 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/task_motion.c ../app_program/task_display.c ../app_program/task_telemetry.c ../app_program/mqtt_client.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DROBOT_WHEEL_SPEED_TEST=0 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/task_motion.c ../app_program/task_display.c
# Execute independently so a failing binary stops make immediately.
test: all syntax
	./test_motor_output
	./test_mqtt_manual
	./test_manual_assessment
	./test_control_cadence
	./test_oled_preemption
	./test_lsm303_driver
	./test_robot_diagnostics
	./test_diagnostic_scan
	./test_sonar_gate
	./test_navigation_integration
	./test_barcode_capture
	./test_terrain_height
	./test_config_record
	./test_runtime_profile
	./test_full_protocol
	./test_buddy1_bridge
ifneq ($(strip $(PICO_SDK_PATH)),)
	./test_buddy1_network
	./test_buddy1_network_manual
endif
	$(PYTHON) test_debug_protocol.py
	$(PYTHON) test_full_protocol.py
	./test_offline_test
	./test_wifi_retry
	./test_encoder
	./test_fixed_math
	./test_imu_numeric
	./test_robot_protocol
	./test_motion_feedback
	./test_speed_loop
	./test_mqtt_receive
	$(PYTHON) test_robot_protocol.py
	$(PYTHON) test_dashboard.py
	$(PYTHON) ../tools/check_minimum_bits.py
	./test_pid
	./test_robot_state
	./test_imu_monitor
	./test_buddy4_codec
	./test_robot_shared
	./test_mqtt_publish
	./test_buddy4_runtime
	./buddy4_layout_report
	$(PYTHON) test_decode_imu.py
clean:
	rm -f $(TARGETS)

test_imu_recalibration: test_imu_recalibration.c fake_kernel.c ../app_program/terrain_height.c ../app_program/buddy4_runtime.c ../app_program/buddy4_utk.c ../app_program/imu_monitor.c ../app_program/fixed_math.c ../app_program/robot_shared.c ../app_program/buddy4_data.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY4_HOST_TEST $^ -pthread -lm -o $@


# Head-scan (no width sweep) configuration, as test_diagnostic_scan_bench.
test_diagnostic_scan: test_diagnostic_scan.c fake_kernel.c ../app_program/task_perception.c ../app_program/robot_state.c ../app_program/obstacle_profile.c ../app_program/fixed_math.c ../app_program/navigation_logic.c ../app_program/robot_protocol.c ../app_program/robot_actions.c ../app_program/robot_values.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_WIDTH_SWEEP=0 -DROBOT_ADAPTIVE_BYPASS=0 $^ -pthread -o $@

TARGETS += test_diagnostic_scan_settled
TARGETS += test_diagnostic_scan_bench
all: test_diagnostic_scan_settled
all: test_diagnostic_scan_bench
test_diagnostic_scan_settled: test_diagnostic_scan.c fake_kernel.c ../app_program/task_perception.c ../app_program/robot_state.c ../app_program/obstacle_profile.c ../app_program/fixed_math.c ../app_program/navigation_logic.c ../app_program/robot_protocol.c ../app_program/robot_actions.c ../app_program/robot_values.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DTEST_STOPPED_SETTLE_MS=1000 -DROBOT_WIDTH_SWEEP=0 -DROBOT_ADAPTIVE_BYPASS=0 $^ -pthread -o $@
test_diagnostic_scan_bench: test_diagnostic_scan.c fake_kernel.c ../app_program/task_perception.c ../app_program/robot_state.c ../app_program/obstacle_profile.c ../app_program/fixed_math.c ../app_program/navigation_logic.c ../app_program/robot_protocol.c ../app_program/robot_actions.c ../app_program/robot_values.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_MQTT_MANUAL_TEST=1 -DROBOT_WIDTH_SWEEP=0 $^ -pthread -o $@


test_lsm303_driver: test_lsm303_driver.c ../app_program/lsm303dlhc_utk.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Ilsm303_stubs -Istubs -DLSM303_HOST_TEST $^ -o $@

test_robot_diagnostics: test_robot_diagnostics.c ../app_program/robot_diagnostics.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@


test_oled_preemption: test_oled_preemption.c ../app_program/sh1106.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -include stubs/oled_mmio.h $^ -o $@


test_control_cadence: test_control_cadence.c ../config/config.h
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../config $< -o $@

TARGETS += test_servo_output test_scan_scheduler
TARGETS += test_obstacle_profiling
all: test_obstacle_profiling

test_obstacle_profiling: test_obstacle_profiling.c ../app_program/obstacle_profile.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@

all: test_servo_output test_scan_scheduler
all: test_width_sweep test_mission_bypass
# The earlier fixed-distance bypass after a width sweep (ROBOT_ADAPTIVE_BYPASS=0).
test_mission_bypass: test_mission_bypass.c ../app_program/navigation_logic.c ../app_program/motion_plan.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DROBOT_ADAPTIVE_BYPASS=0 $^ -lm -o $@
test_width_sweep: test_width_sweep.c ../app_program/width_sweep.c ../app_program/motion_plan.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DROBOT_MQTT_MANUAL_TEST=1 -DSWEEP_CAL_SCALE_PERMILLE=1000 -DSWEEP_CAL_OFFSET_MM=0 $^ -lm -o $@
test_servo_output: test_servo_output.c ../app_program/servo.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -include stubs/servo_mmio.h $^ -o $@

test_scan_scheduler: test_scan_scheduler.c fake_kernel.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@

# Adaptive bypass (mission configuration): stopped-scan profile, planning and
# gates, the closed-loop simulation and the perception probe mode.
AVOID_SOURCES = ../app_program/avoid_logic.c ../app_program/scan_profile.c ../app_program/fixed_math.c
TARGETS += test_scan_profile test_scan_profile_wide test_avoid_logic test_adaptive_bypass test_probe_perception
all: test_scan_profile test_scan_profile_wide test_avoid_logic test_adaptive_bypass test_probe_perception
test_scan_profile: test_scan_profile.c ../app_program/scan_profile.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -lm -o $@
test_scan_profile_wide: test_scan_profile.c ../app_program/scan_profile.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DWIDE_HEAD -DAVOID_HEAD_RIGHT_PHYS_DEG=60 -DAVOID_HEAD_LEFT_PHYS_DEG=60 -DAVOID_BEAM_HALF_DEG=15 $^ -lm -o $@
test_avoid_logic: test_avoid_logic.c $(AVOID_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -lm -o $@
test_adaptive_bypass: test_adaptive_bypass.c ../app_program/navigation_logic.c ../app_program/motion_plan.c $(AVOID_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -lm -o $@
test_probe_perception: test_probe_perception.c fake_kernel.c ../app_program/task_perception.c ../app_program/robot_state.c ../app_program/obstacle_profile.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@
