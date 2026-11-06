#include "robot_navigation.h"
#include "robot_state.h"
#include "ultrasonic.h"
#include "robot_shared.h"
#include "robot_scan.h"
#include <assert.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>

static pthread_mutex_t state_mutex = PTHREAD_MUTEX_INITIALIZER;
static _Thread_local bool state_locked;
static atomic_uint timer_us, trigger_count;
static atomic_bool trigger_high, race_enabled, trigger_started, revoke_attempted, revoke_completed;
static atomic_uint paused_edge;
static atomic_bool edge_paused, release_edge;

static void wait_for(atomic_bool *flag)
{
    for (unsigned attempts = 0; attempts < 1000000U; ++attempts)
    {
        if (atomic_load(flag))
        {
            return;
        }
        sched_yield();
    }
    assert(!"Timed out waiting for concurrent test checkpoint");
}
void ultrasonic_test_edge_checkpoint(unsigned point)
{
    if (atomic_load(&paused_edge) == point)
    {
        atomic_store(&edge_paused, true);
        wait_for(&release_edge);
    }
}

/* Unrelated runtime dependencies are never entered by this gate/driver test. */
uint64_t buddy4_time_us(void)
{
    return atomic_load(&timer_us);
}
bool robot_shared_read_imu(uint64_t now, buddy4_snapshot_t *out, uint8_t *faults)
{
    (void)now;
    (void)out;
    (void)faults;
    assert(!"Unexpected IMU access");
    return false;
}
void line_sensor_read(UB *left, UB *right)
{
    (void)left;
    (void)right;
    assert(!"Unexpected line sensor access");
}
BOOL barcode_poll(char *out)
{
    (void)out;
    assert(!"Unexpected barcode access");
    return FALSE;
}
uint32_t barcode_dropped_edges(void)
{
    assert(!"Unexpected barcode access");
    return 0;
}
ER tk_dly_tsk(RELTIM milliseconds)
{
    (void)milliseconds;
    assert(!"Unexpected task delay");
    return E_SYS;
}

ID tk_cre_mtx(const T_CMTX *spec)
{
    assert(spec->mtxatr == TA_INHERIT);
    return 1;
}
ER tk_loc_mtx(ID id, TMO timeout)
{
    assert(id == 1 && timeout == TMO_FEVR && !state_locked);
    assert(pthread_mutex_lock(&state_mutex) == 0);
    state_locked = true;
    return E_OK;
}
ER tk_unl_mtx(ID id)
{
    assert(id == 1 && state_locked);
    state_locked = false;
    assert(pthread_mutex_unlock(&state_mutex) == 0);
    return E_OK;
}
UW sonar_test_in(uintptr_t address)
{
    if (address == UINT32_C(0x40054028))
    {
        return atomic_fetch_add(&timer_us, 1U);
    }
    return 0; /* ECHO starts low. */
}
void sonar_test_out(uintptr_t address, UW value)
{
    if (value != (1U << ULTRASONIC_TRIG_PIN))
    {
        return;
    }
    if (address == UINT32_C(0xd0000014))
    {
        assert(state_locked); /* Electrical admission and revoke share the mutex. */
        atomic_store(&trigger_high, true);
        atomic_fetch_add(&trigger_count, 1U);
        if (atomic_load(&race_enabled))
        {
            atomic_store(&trigger_started, true);
            wait_for(&revoke_attempted);
        }
    }
    else if (address == UINT32_C(0xd0000018))
    {
        if (atomic_load(&race_enabled))
        {
            assert(!atomic_load(&revoke_completed));
        }
        atomic_store(&trigger_high, false);
    }
}
static void *begin_during_revoke(void *unused)
{
    (void)unused;
    assert(robot_ultrasonic_begin(200000U));
    return NULL;
}
typedef struct
{
    uint32_t timestamp;
    bool high;
} EchoEdge;
static void *delayed_edge(void *context)
{
    const EchoEdge *edge = context;
    ultrasonic_echo_edge(edge->timestamp, edge->high);
    return NULL;
}
static void test_stale_isr(bool rising, uint32_t base)
{
    robot_hardware_confirm(true);
    assert(robot_ultrasonic_begin(base));
    if (!rising)
    {
        ultrasonic_echo_edge(base + 100U, true);
    }
    atomic_store(&paused_edge, rising ? 1U : 2U);
    atomic_store(&edge_paused, false);
    atomic_store(&release_edge, false);
    EchoEdge edge = {base + (rising ? 100U : 1260U), rising};
    pthread_t isr;
    assert(pthread_create(&isr, NULL, delayed_edge, &edge) == 0);
    wait_for(&edge_paused); /* The real ISR validated the old request, before commit. */
    robot_hardware_confirm(false);
    robot_hardware_confirm(true);
    assert(robot_ultrasonic_begin(base + 100000U));
    atomic_store(&release_edge, true);
    assert(pthread_join(isr, NULL) == 0);
    atomic_store(&paused_edge, 0U);
    INT distance = 400;
    assert(ultrasonic_poll(base + 100100U, &distance) && distance == -1);
    /* An obsolete ISR state cannot remain busy or poison the next clean ping. */
    assert(robot_ultrasonic_begin(base + 200000U));
    ultrasonic_echo_edge(base + 200100U, true);
    ultrasonic_echo_edge(base + 201260U, false);
    assert(ultrasonic_poll(base + 201300U, &distance) && distance == 20);
    robot_hardware_confirm(false);
}
int main(void)
{
    assert(robot_state_init());
    ultrasonic_init();
    /* Startup before acquisition has no admission. The real boot helper then
     * enables this configured robot, without fabricating valid data or arming. */
    assert(!robot_ultrasonic_begin(100000U));
    assert(atomic_load(&trigger_count) == 0U);
    robot_ultrasonic_startup();
    RobotState *boot = robot_state_get();
    assert(boot->ultrasonic_enabled && !boot->is_running && !boot->manual_override);
    assert(boot->safety_stop && boot->motor_stopped && !boot->range_valid);
    assert(!boot->profile_valid && !boot->profile_ready && !boot->application_ready);
    assert(robot_ultrasonic_begin(100000U));
    ultrasonic_echo_edge(100100U, true);
    ultrasonic_echo_edge(101260U, false);
    INT distance = -1;
    assert(ultrasonic_poll(101300U, &distance) && distance == 20);
    assert(atomic_load(&trigger_count) == 1U);

    robot_state_lock();
    RobotState *state = robot_state_get();
    state->is_running = 1;
    state->safety_stop = 0;
    state->range_valid = state->profile_valid = state->profile_ready = 1;
    robot_state_unlock();
    atomic_store(&race_enabled, true);
    pthread_t producer;
    assert(pthread_create(&producer, NULL, begin_during_revoke, NULL) == 0);
    wait_for(&trigger_started);
    atomic_store(&revoke_attempted, true);
    robot_hardware_confirm(false);
    atomic_store(&revoke_completed, true);
    assert(pthread_join(producer, NULL) == 0);
    assert(!atomic_load(&trigger_high));
    assert(!ultrasonic_poll(201000U, &distance)); /* Revocation cancels the in-flight echo. */
    for (unsigned i = 0; i < 1000U; ++i)
    {
        assert(!robot_ultrasonic_begin(300000U + i * 60000U));
    }
    assert(atomic_load(&trigger_count) == 2U);
    robot_state_lock();
    assert(!state->ultrasonic_enabled && !state->is_running && state->safety_stop);
    assert(!state->range_valid && !state->profile_valid && !state->profile_ready);
    robot_state_unlock();
    atomic_store(&race_enabled, false);
    /* Pause a real navigation publication across a local stop/new permission.
     * No scheduler timing assumption: exercise the same commit used by the task. */
    robot_state_lock();
    RobotState old = *state;
    MotionRequest request = {0};
    state->auto_scan_enabled = 1;
    state->auto_scan_state = AUTO_SCAN_WAITING;
    robot_state_unlock();
    robot_local_mission_stop();
    robot_state_lock();
    assert(!state->auto_scan_enabled && state->auto_scan_state == AUTO_SCAN_OFF);
    assert(!robot_navigation_commit_locked(&old, &request, 500));
    state->manual_override = 1;
    state->safety_stop = 0;
    state->nav_state = 9;
    assert(!robot_navigation_commit_locked(&old, &request, 501));
    assert(state->manual_override && !state->safety_stop && state->nav_state == 9);
    state->manual_override = 0;
    state->auto_scan_enabled = 1;
    RobotState fault = *state;
    fault.nav_state = NAV_FAULT;
    fault.is_running = 0;
    fault.safety_stop = 1;
    assert(robot_navigation_commit_locked(&fault, &request, 502));
    assert(!state->auto_scan_enabled && state->auto_scan_state == AUTO_SCAN_OFF);
    state->ultrasonic_enabled = state->application_ready = state->motor_stopped = 1;
    state->motion_busy = 0;
    old = *state;
    assert(robot_scan_request_locked(state));
    assert(!robot_navigation_commit_locked(&old, &request, 502));
    assert(state->diagnostic_scan);
    state->diagnostic_scan = 0;
    robot_state_unlock();

    robot_hardware_confirm(true);
    assert(robot_ultrasonic_begin(400000U));
    ultrasonic_cancel();
    assert(!ultrasonic_poll(401000U, &distance));
    assert(robot_ultrasonic_begin(500000U)); /* Cancel never revokes or reauthorizes. */
    robot_hardware_confirm(false);
    test_stale_isr(true, 1000000U);
    test_stale_isr(false, 2000000U);
    /* Simulate a restart after an explicit session disable. Shared state and
     * driver are reinitialized; no USB command is needed to resume acquisition. */
    assert(robot_state_init());
    ultrasonic_init();
    robot_ultrasonic_startup();
    boot = robot_state_get();
    assert(boot->ultrasonic_enabled && boot->safety_stop && boot->motor_stopped);
    assert(!boot->is_running && !boot->manual_override && !boot->range_valid);
    assert(robot_ultrasonic_begin(3000000U));
    ultrasonic_echo_edge(3000100U, true);
    ultrasonic_echo_edge(3001260U, false);
    assert(ultrasonic_poll(3001300U, &distance) && distance == 20);
    assert(robot_ultrasonic_begin(4000000U));
    assert(ultrasonic_poll(4030000U,&distance) && distance == ULTRASONIC_NO_RETURN);
    assert(robot_ultrasonic_begin(4100000U));
    ultrasonic_echo_edge(4100100U,true);
    assert(!ultrasonic_poll(4130000U,&distance)); /* allow a normal no-return pulse to end */
    assert(!ultrasonic_poll(4145000U,&distance));
    assert(ultrasonic_poll(4190000U,&distance) && distance == -1); /* missing falling edge */
    UltrasonicObservation observation;
    assert(ultrasonic_last_observation(&observation) && observation.status == ECHO_NO_FALL);
    assert(observation.elapsed_us == 90000U && observation.timestamp_us == 4190000U);
    assert(robot_ultrasonic_begin(4200000U));
    ultrasonic_echo_edge(4200100U,true);
    ultrasonic_echo_edge(4200110U,false);
    assert(ultrasonic_poll(4200200U,&distance) && distance == -1); /* malformed pulse */
    assert(robot_ultrasonic_begin(4300000U));
    ultrasonic_echo_edge(4300100U,true);
    ultrasonic_echo_edge(4338100U,false);
    assert(ultrasonic_poll(4338200U,&distance) && distance == ULTRASONIC_NO_RETURN);
    assert(robot_ultrasonic_begin(4400000U));
    ultrasonic_echo_edge(4400100U,true);
    ultrasonic_echo_edge(4425100U,false);
    assert(ultrasonic_poll(4425200U,&distance) && distance == ULTRASONIC_NO_RETURN);
    assert(ultrasonic_last_observation(&observation) && observation.status == ECHO_OUT_OF_RANGE);
    assert(observation.pulse_us == 25000U);
    assert(robot_ultrasonic_begin(4500000U));
    ultrasonic_echo_edge(4500100U,true);
    ultrasonic_echo_edge(4564100U,false);
    assert(ultrasonic_poll(4564200U,&distance) && distance == ULTRASONIC_NO_RETURN);
    assert(ultrasonic_last_observation(&observation) && observation.pulse_us == 64000U);
    assert(robot_ultrasonic_begin(4600000U));
    ultrasonic_echo_edge(4600100U,true);
    ultrasonic_echo_edge(4691000U,false); /* late falling edge must not validate a timed-out pulse */
    assert(ultrasonic_poll(4692000U,&distance) && distance == -1);
    assert(ultrasonic_last_observation(&observation) && observation.status == ECHO_NO_FALL);
    assert(!ultrasonic_last_observation(NULL));
    robot_hardware_confirm(false);
    puts("Sonar gate: enabled disarmed boot/restart without USB, real echo, serialized concurrent revoke, canceled echo, "
         "1000 denied admissions, stale rising/falling ISR rejection across revoke/re-enable "
         "and clean acquisition recovery passed (MMIO simulated).");
}
