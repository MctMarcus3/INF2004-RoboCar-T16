#include "buddy1.h"
#include "ultrasonic.h"
#include "robot_state.h"
#include "servo.h"
const ServoPulseProfile servo_pulse_profile = {0, 0, 1000, 1000, 180, 500, 2500};
const uint16_t servo_stopped_settle_ms = 0;
#include <tk/tkernel.h>
#include <pthread.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
uint64_t buddy4_time_us(void) { return 1000000U; }
bool ultrasonic_last_observation(UltrasonicObservation *out)
{
    *out=(UltrasonicObservation){.status=ECHO_OUT_OF_RANGE,.pulse_us=64000U,
                                .elapsed_us=65000U,.timestamp_us=900000U};
    return true;
}
int tm_printf(UB *format, ...)
{
    char message[160];
    va_list args;
    va_start(args,format);
    int result=vsnprintf(message,sizeof(message),(const char *)format,args);
    va_end(args);
    assert(result > 0 && result < (int)sizeof(message));
    extern int tm_putstring(const UB *text);
    return tm_putstring((const UB *)message);
}
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static RobotState state;
static pthread_mutex_t state_mutex = PTHREAD_MUTEX_INITIALIZER;
void robot_state_lock(void) { assert(!pthread_mutex_lock(&state_mutex)); }
void robot_state_unlock(void) { assert(!pthread_mutex_unlock(&state_mutex)); }
RobotState *robot_state_get(void) { return &state; }
static char output[4096];
static size_t output_used;
static RuntimeProfile saved;
static unsigned save_count, sonar;
static uint8_t queued[2];
static int queued_size;
static const char valid[] =
    "ROBOCFG1 526f626f744c6162 726f626f7431323334 1 3139322e3136382e312e3130 1883 - - "
    "726f626f742f74656c656d65747279 726f626f742f686561727462656174 726f626f742f636f6d6d616e64";
ID tk_cre_mtx(const T_CMTX *spec)
{
    assert(spec->mtxatr == TA_INHERIT);
    return 1;
}
ER tk_loc_mtx(ID id, TMO timeout)
{
    assert(id == 1);
    int result = timeout == TMO_POL ? pthread_mutex_trylock(&mutex) : pthread_mutex_lock(&mutex);
    return result ? E_BUSY : E_OK;
}
ER tk_unl_mtx(ID id)
{
    assert(id == 1);
    return pthread_mutex_unlock(&mutex) ? E_SYS : E_OK;
}
ID tk_cre_mbf(const T_CMBF *spec)
{
    assert(spec->maxmsz == 2 && spec->bufsz == 128);
    return 2;
}
ER tk_snd_mbf(ID id, const void *message, INT size, TMO timeout)
{
    assert(id == 2 && timeout == TMO_POL);
    if (queued_size || size < 1 || size > 2)
    {
        return E_BUSY;
    }
    memcpy(queued, message, (size_t)size);
    queued_size = size;
    return E_OK;
}
INT tk_rcv_mbf(ID id, void *message, TMO timeout)
{
    assert(id == 2 && timeout == TMO_POL);
    int size = queued_size;
    memcpy(message, queued, (size_t)size);
    queued_size = 0;
    return size;
}
int tm_putstring(const UB *text)
{
    size_t size = strlen((const char *)text);
    assert(output_used + size < sizeof(output));
    memcpy(output + output_used, text, size + 1);
    output_used += size;
    return (int)size;
}
bool config_store_load(void *out, size_t cap, size_t *length)
{
    assert(cap >= sizeof(saved));
    memcpy(out, &saved, sizeof(saved));
    *length = sizeof(saved);
    return true;
}
bool config_store_save(const void *data, size_t length)
{
    assert(length == sizeof(saved));
    memcpy(&saved, data, length);
    save_count++;
    return true;
}
void robot_hardware_confirm(bool enabled)
{
    sonar = enabled;
}
static void console(const char *text)
{
    for (const unsigned char *c = (const unsigned char *)text; *c; ++c)
    {
        buddy1_usb_byte(*c);
    }
    buddy1_usb_byte('\n');
    buddy1_console_poll();
    buddy1_console_poll();
    buddy1_console_poll();
}
static void *writer(void *unused)
{
    (void)unused;
    for (unsigned i = 1; i < 10000; ++i)
    {
        uint8_t payload[BUDDY1_SNAPSHOT_BYTES];
        memset(payload, (int)(i & 255U), sizeof(payload));
        buddy1_snapshot_publish(payload);
    }
    return NULL;
}
int main(void)
{
    assert(runtime_profile_decode(valid, strlen(valid), &saved));
    assert(buddy1_init());
    assert(!buddy1_init());
    RuntimeProfile p;
    assert(buddy1_profile_export(&p));
    assert(p.port == 1883);
    console("ROBOCFG1 invalid");
    assert(strstr(output, "ROBOCFG ERROR"));
    RuntimeProfile before = p;
    assert(buddy1_profile_export(&p));
    assert(!memcmp(&before, &p, sizeof(p)));
    console(valid);
    assert(strstr(output, "ROBOCFG OK RAM"));
    console("ROBOSAVE");
    assert(save_count == 1 && strstr(output, "ROBOSAVE OK SAVED"));
    console("ROBOSONAR 1");
    assert(sonar == 1);
    console("ROBOSONAR 0");
    assert(sonar == 0);
    console("ROBOHW AUTO_START");
    assert(strstr(output, "ROBOCMD ERROR"));
    console("ROBOECHO");
    assert(strstr(output,"ROBOECHO status=3 pulse_us=64000 elapsed_us=65000 age_ms=100"));
    console("ROBOSERVO");
    assert(strstr(output,"ROBOSERVO profile=0 origin_deg=0 origin_us=1000 span_us=1000 span_deg=180 min_us=500 max_us=2500"));
    console("ROBOPAN 30");
    assert(!state.servo_hold_active && strstr(output, "ROBOPAN ERROR"));
    state.application_ready = state.ultrasonic_enabled = state.motor_stopped = 1;
    console("ROBOPAN 150");
    assert(state.servo_hold_active && state.servo_hold_angle == 150 &&
           state.servo_hold_deadline_ms == 46000 && strstr(output, "ROBOPAN OK HOLD"));
    console("ROBOPAN RELEASE");
    assert(state.servo_hold_deadline_ms == 1000 && strstr(output, "ROBOPAN OK RELEASE"));
    console("ROBOPAN 180");
    assert(state.servo_hold_angle == 150);
    uint8_t stop = 0, received[2];
    assert(buddy1_command_queue(&stop, 1));
    assert(!buddy1_command_queue(&stop, 1));
    assert(buddy1_command_receive(received) == 1 && received[0] == 0);
    assert(!buddy1_command_queue(&stop, 0));
    assert(!buddy1_command_queue(&stop, 3));
    for (unsigned i = 0; i < 5000; ++i)
    {
        buddy1_usb_byte('x');
    }
    for (unsigned i = 0; i < 5; ++i)
    {
        buddy1_console_poll();
    }
    buddy1_usb_byte('\n');
    buddy1_console_poll();
    console(valid);
    assert(buddy1_profile_export(&p) && !strcmp(p.ssid, "RobotLab"));
    pthread_t thread;
    assert(!pthread_create(&thread, NULL, writer, NULL));
    for (unsigned i = 0; i < 10000; ++i)
    {
        uint8_t payload[BUDDY1_SNAPSHOT_BYTES];
        if (buddy1_snapshot_read(payload))
        {
            for (unsigned j = 1; j < sizeof(payload); ++j)
            {
                assert(payload[j] == payload[0]);
            }
        }
    }
    pthread_join(thread, NULL);
    buddy1_set_period_ms(100);
    assert(buddy1_period_ms() == 100);
    buddy1_set_period_ms(99);
    assert(buddy1_period_ms() == 100);
    buddy1_set_period_ms(10000);
    assert(buddy1_period_ms() == 10000);
    buddy1_set_session(123);
    assert(buddy1_session_id() == 123);
    buddy1_request_status();
    assert(buddy1_status_generation() == 1);
    assert(!strstr(output, "robot1234"));
    puts("Buddy1 bridge: saved boot profile, bounded USB, malformed/overflow recovery, binary "
         "zero, diagnostic ownership and concurrent snapshots passed.");
}
