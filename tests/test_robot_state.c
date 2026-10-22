#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include "robot_state.h"
static void *writer(void *arg) {
    (void)arg;
    for (int i = 1; i <= 20000; i++) {
        robot_state_lock();
        RobotState *s = robot_state_get();
        s->base_speed_dcms = i % 1001;
        s->kp_gain = (i % 1001) * 2;
        s->ki_gain = (i % 1001) * 4;
        s->kd_gain = (i % 1001) * 3;
        robot_state_unlock();
    }
    return NULL;
}
int main(void) {
    assert(robot_state_init());
    assert(!robot_state_get()->is_running);
    assert(robot_state_get()->kp_gain == 14000);
    assert(robot_state_get()->ki_gain == 0);
    assert(robot_state_get()->kd_gain == 150);
    robot_state_lock();
    robot_state_get()->base_speed_dcms = 0;
    robot_state_get()->kp_gain = 0;
    robot_state_get()->ki_gain = 0;
    robot_state_get()->kd_gain = 0;
    robot_state_unlock();
    pthread_t thread;
    assert(pthread_create(&thread, NULL, writer, NULL) == 0);
    for (int i = 0; i < 20000; i++) {
        robot_state_lock();
        RobotState copy = *robot_state_get();
        robot_state_unlock();
        assert(copy.kp_gain == copy.base_speed_dcms * 2);
        assert(copy.ki_gain == copy.base_speed_dcms * 4);
        assert(copy.kd_gain == copy.base_speed_dcms * 3);
    }
    assert(pthread_join(thread, NULL) == 0);
    puts("Marcus shared state: stopped startup and coherent concurrent reads passed (host mutex model).");
    return 0;
}
