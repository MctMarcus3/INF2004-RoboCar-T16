CC ?= cc
CFLAGS ?= -std=c11 -Wall -Wextra -Wpedantic -Werror -O2
CPPFLAGS += -I../app_program
TARGETS = test_robot_state test_imu_monitor test_buddy4_codec test_robot_shared test_mqtt_publish test_buddy4_runtime buddy4_layout_report
.PHONY: all test clean syntax
all: $(TARGETS)
test_imu_monitor: test_imu_monitor.c ../app_program/imu_monitor.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -lm -o $@
test_buddy4_codec: test_buddy4_codec.c ../app_program/buddy4_codec.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@
test_robot_shared: test_robot_shared.c fake_kernel.c ../app_program/robot_shared.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@
test_mqtt_publish: test_mqtt_publish.c ../app_program/mqtt_publish_packet.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@
test_buddy4_runtime: test_buddy4_runtime.c fake_kernel.c ../app_program/buddy4_runtime.c ../app_program/buddy4_utk.c ../app_program/imu_monitor.c ../app_program/robot_shared.c ../app_program/buddy4_data.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs -DBUDDY4_HOST_TEST $^ -pthread -lm -o $@
test_robot_state: test_robot_state.c fake_kernel.c ../app_program/robot_state.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -pthread -o $@
buddy4_layout_report: buddy4_layout_report.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -Istubs $^ -o $@
syntax:
	$(CC) $(CFLAGS) -Wno-unused-parameter -Istubs $(CPPFLAGS) -fsyntax-only ../app_program/app_main.c ../app_program/buddy4_runtime.c ../app_program/mqtt_client.c ../app_program/buddy4_utk.c
	$(CC) $(CFLAGS) -Wno-unused-parameter -DTK_SUPPORT_SMP=1 -Istubs $(CPPFLAGS) -fsyntax-only ../app_program/app_main.c
# Execute independently so a failing binary stops make immediately.
test: all syntax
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
