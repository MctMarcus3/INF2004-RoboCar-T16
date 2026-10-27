CC ?= cc
CFLAGS ?= -std=c11 -Wall -Wextra -Wpedantic -Werror -O2
CPPFLAGS += -I../app_program
TARGETS = test_hump_height test_buddy4_requirements test_offline_test test_wifi_retry test_encoder test_fixed_math test_imu_numeric test_robot_protocol test_motion_feedback test_speed_loop test_mqtt_receive test_pid test_robot_state test_imu_monitor test_buddy4_codec test_robot_shared test_mqtt_publish test_buddy4_runtime buddy4_layout_report
.PHONY: all test clean syntax
all: $(TARGETS)

test_hump_height: test_hump_height.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@

test_buddy4_requirements: test_buddy4_requirements.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@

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
test_buddy4_runtime: test_buddy4_runtime.c fake_kernel.c ../app_program/buddy4_runtime.c ../app_program/buddy4_utk.c ../app_program/imu_monitor.c ../app_program/hump_height.c ../app_program/fixed_math.c ../app_program/robot_shared.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY4_HOST_TEST $^ -pthread -lm -o $@
test_robot_state: test_robot_state.c fake_kernel.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@
buddy4_layout_report: buddy4_layout_report.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -o $@
syntax:
	$(CC) $(CFLAGS) -Wno-unused-parameter -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/buddy4_runtime.c ../app_program/mqtt_client.c ../app_program/buddy4_utk.c ../app_program/PID.c ../app_program/task_motion.c ../app_program/encoder.c ../app_program/encoder_rp2040.c ../app_program/motion_feedback.c ../app_program/task_perception.c ../app_program/task_display.c ../app_program/task_telemetry.c ../app_program/barcode.c ../app_program/motor.c ../app_program/robot_protocol.c ../app_program/robot_actions.c ../app_program/robot_values.c ../app_program/mqtt_receive.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DTK_SUPPORT_SMP=1 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DROBOT_OFFLINE_TEST=0 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/task_motion.c ../app_program/task_display.c ../app_program/task_telemetry.c ../app_program/mqtt_client.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DROBOT_WHEEL_SPEED_TEST=0 -Istubs $(CPPFLAGS) -I../config -fsyntax-only ../app_program/app_main.c ../app_program/task_motion.c ../app_program/task_display.c
# Execute independently so a failing binary stops make immediately.
test: all syntax
	CC="$(CC)" CFLAGS="$(CFLAGS)" python3 test_imu_startup.py
	./test_hump_height
	./test_buddy4_requirements
	./test_offline_test
	./test_wifi_retry
	./test_encoder
	./test_fixed_math
	./test_imu_numeric
	./test_robot_protocol
	./test_motion_feedback
	./test_speed_loop
	./test_mqtt_receive
	python3 test_robot_protocol.py
	python3 test_dashboard.py
	python3 ../tools/check_minimum_bits.py
	./test_pid
	./test_robot_state
	./test_imu_monitor
	./test_buddy4_codec
	./test_robot_shared
	./test_mqtt_publish
	./test_buddy4_runtime
	./buddy4_layout_report
	python3 test_decode_imu.py
clean:
	rm -f $(TARGETS)
