.DEFAULT_GOAL := all
CC ?= cc
PYTHON ?= python3
CFLAGS ?= -std=c11 -Wall -Wextra -Wpedantic -Werror -O2
CPPFLAGS += -I../app_program
TARGETS = test_buddy4_diagnostics test_buddy4_integration test_hump_height test_buddy4_requirements test_buddy4_odometry test_lsm303_driver test_robot_diagnostics test_diagnostic_scan test_sonar_gate test_navigation_integration test_barcode_capture test_terrain_height test_config_record test_runtime_profile test_full_protocol test_buddy1_bridge test_offline_test test_wifi_retry test_encoder test_fixed_math test_imu_numeric test_robot_protocol test_motion_feedback test_speed_loop test_mqtt_receive test_pid test_robot_state test_imu_monitor test_buddy4_codec test_robot_shared test_mqtt_publish test_buddy4_runtime buddy4_layout_report
ifneq ($(strip $(PICO_SDK_PATH)),)
TARGETS += test_buddy1_network
TARGETS += test_buddy1_network_manual

test_buddy1_network: test_buddy1_network.c ../app_program/buddy1_network.c diagnostics_stubs.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY1=1 -DTM_WIFI_DHCP=1 -DTM_WIFI_TCP=0 -DTM_WIFI_STATIC=0 -DTM_WIFI_DNS=1 -DTM_WIFI_JOIN=1 -I../lib/libnet/lwip/include -I"$(PICO_SDK_PATH)/lib/lwip/src/include" -I"$(PICO_SDK_PATH)/src/rp2_common/pico_lwip/include" $^ -o $@

test_buddy1_network_manual: test_buddy1_network.c ../app_program/buddy1_network.c diagnostics_stubs.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY1=1 -DROBOT_MQTT_MANUAL_TEST=1 -DTM_WIFI_DHCP=1 -DTM_WIFI_TCP=0 -DTM_WIFI_STATIC=0 -DTM_WIFI_DNS=1 -DTM_WIFI_JOIN=1 -I../lib/libnet/lwip/include -I"$(PICO_SDK_PATH)/lib/lwip/src/include" -I"$(PICO_SDK_PATH)/src/rp2_common/pico_lwip/include" $^ -o $@
endif
.PHONY: all test clean syntax
all: $(TARGETS)

TARGETS += test_mqtt_manual test_manual_assessment
all: test_mqtt_manual test_manual_assessment
test_mqtt_manual: test_mqtt_manual.c fake_kernel.c ../app_program/manual_test.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DROBOT_MQTT_MANUAL_TEST=1 $^ -pthread -o $@
test_manual_assessment: test_mqtt_manual.c fake_kernel.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@

test_sonar_gate: test_sonar_gate.c ../app_program/robot_navigation.c ../app_program/robot_state.c ../app_program/ultrasonic.c ../app_program/navigation_logic.c ../app_program/robot_actions.c ../app_program/robot_values.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config -DULTRASONIC_HOST_TEST -include stubs/sonar_mmio.h $^ -pthread -o $@

test_navigation_integration: test_navigation_integration.c ../app_program/motion_plan.c ../app_program/navigation_logic.c ../app_program/obstacle_profile.c ../app_program/barcode_decode.c ../app_program/robot_values.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config $^ -o $@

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
test_imu_numeric: test_imu_numeric.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c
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
test_imu_monitor: test_imu_monitor.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_buddy4_codec: test_buddy4_codec.c ../app_program/buddy4_codec.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@
test_robot_shared: test_robot_shared.c fake_kernel.c ../app_program/robot_shared.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@
test_mqtt_publish: test_mqtt_publish.c ../app_program/mqtt_publish_packet.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@
test_buddy4_runtime: test_buddy4_runtime.c fake_kernel.c ../app_program/buddy4_odometry.c ../app_program/robot_state.c ../app_program/terrain_height.c ../app_program/buddy4_runtime.c ../app_program/buddy4_utk.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c ../app_program/robot_shared.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY4_HOST_TEST $^ -pthread -lm -o $@
test_robot_state: test_robot_state.c fake_kernel.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@
buddy4_layout_report: buddy4_layout_report.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -o $@
syntax:
	$(CC) $(CFLAGS) -Wno-unused-parameter -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/buddy4_runtime.c ../app_program/mqtt_client.c ../app_program/buddy4_utk.c ../app_program/PID.c ../app_program/task_motion.c ../app_program/encoder.c ../app_program/encoder_rp2040.c ../app_program/motion_feedback.c ../app_program/task_perception.c ../app_program/task_display.c ../app_program/task_telemetry.c ../app_program/barcode.c ../app_program/motor.c ../app_program/robot_protocol.c ../app_program/robot_actions.c ../app_program/robot_values.c ../app_program/mqtt_receive.c ../app_program/robot_navigation.c ../app_program/motion_plan.c ../app_program/navigation_logic.c ../app_program/obstacle_profile.c ../app_program/barcode_decode.c ../app_program/task_perception.c ../app_program/ultrasonic.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DTK_SUPPORT_SMP=1 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DROBOT_OFFLINE_TEST=0 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/task_motion.c ../app_program/task_display.c ../app_program/task_telemetry.c ../app_program/mqtt_client.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DROBOT_WHEEL_SPEED_TEST=0 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/task_motion.c ../app_program/task_display.c
# Execute independently so a failing binary stops make immediately.
test: all syntax
	CC="$(CC)" CFLAGS="$(CFLAGS)" $(PYTHON) test_imu_startup.py
	./test_hump_height
	./test_buddy4_requirements
	./test_buddy4_odometry
	./test_buddy4_integration
	./test_buddy4_diagnostics
	./test_mqtt_manual
	./test_manual_assessment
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
	./test_buddy4_runtime wrap
	./buddy4_layout_report
	$(PYTHON) test_decode_imu.py
clean:
	rm -f $(TARGETS)


test_diagnostic_scan: test_diagnostic_scan.c fake_kernel.c diagnostics_stubs.c ../app_program/task_perception.c ../app_program/robot_state.c ../app_program/obstacle_profile.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -I../config $^ -pthread -o $@


test_lsm303_driver: test_lsm303_driver.c ../app_program/lsm303dlhc_utk.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Ilsm303_stubs -Istubs -DLSM303_HOST_TEST $^ -o $@

test_robot_diagnostics: test_robot_diagnostics.c ../app_program/robot_diagnostics.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@

# Focused Buddy 4 checks do not need the dashboard's optional GUI packages.
.PHONY: test-buddy4
test-buddy4: test_buddy4_diagnostics test_buddy4_integration test_hump_height test_buddy4_requirements test_buddy4_odometry test_buddy4_runtime test_imu_monitor test_imu_numeric test_lsm303_driver test_buddy4_codec test_robot_shared
	CC="$(CC)" CFLAGS="$(CFLAGS)" $(PYTHON) test_imu_startup.py
	./test_hump_height
	./test_buddy4_requirements
	./test_buddy4_odometry
	./test_buddy4_integration
	./test_buddy4_diagnostics
	./test_buddy4_runtime
	./test_buddy4_runtime wrap
	./test_imu_monitor
	./test_imu_numeric
	./test_lsm303_driver
	./test_buddy4_codec
	./test_robot_shared

test_hump_height: test_hump_height.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_buddy4_requirements: test_buddy4_requirements.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_buddy4_odometry: test_buddy4_odometry.c fake_kernel.c ../app_program/buddy4_odometry.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@

test_buddy4_integration: test_buddy4_integration.c fake_kernel.c ../app_program/buddy4_odometry.c ../app_program/robot_state.c ../app_program/buddy4_utk.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -lm -o $@

test_buddy4_diagnostics: test_buddy4_diagnostics.c fake_kernel.c ../app_program/buddy4_runtime.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c ../app_program/robot_shared.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY4_HOST_TEST $^ -pthread -o $@
