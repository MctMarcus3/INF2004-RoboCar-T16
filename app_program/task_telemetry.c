#include <stdint.h>
#include "buddy4_kernel.h"
#include <tm/tmonitor.h>

#include "mqtt_client.h"
#include "robot_actions.h"
#include "robot_state.h"
#include "task_telemetry.h"
#include "mqtt_broker.h"
#include "buddy4_runtime.h"
#include "buddy4_codec.h"
#include "robot_shared.h"

#define RP_TIMER_RAWL 0x40054028

/* CYW43 driver symbols linked in libwifi */
extern int cyw43_tcpip_link_status(void *self, int itf);
extern uint8_t cyw43_state[];

static inline UW get_time_ms(void) { return (UW)(buddy4_time_us() / 1000U); }

static INT str_cmp(const char *s1, const char *s2) {
  while (*s1 && (*s1 == *s2)) {
    s1++;
    s2++;
  }
  return (UB)*s1 - (UB)*s2;
}

static INT str_ncmp(const char *s1, const char *s2, UW n) {
  while (n && *s1 && (*s1 == *s2)) {
    s1++;
    s2++;
    n--;
  }
  if (n == 0)
    return 0;
  return (UB)*s1 - (UB)*s2;
}

static ID command_buffer;
/* Callback never waits on application mutexes or performs motor I/O. */
static void on_mqtt_command(const char *topic, const char *payload) {
  (void)topic;
  INT length = 0;
  while (payload[length] && length < 63) length++;
  if (command_buffer > 0)
    (void)tk_snd_mbf(command_buffer, payload, length + 1, TMO_POL);
}

static void apply_mqtt_command(const char *topic, const char *payload) {
  tm_printf((UB *)"[MQTT] Recv '%s': %s\n", topic, payload);

  if (str_ncmp(payload, "CMD:", 4) == 0) {
    const char *cmd = payload + 4;
    robot_state_lock();
    RobotState *st = robot_state_get();

    if (str_cmp(cmd, "START") == 0 || str_cmp(cmd, "RUN") == 0 ||
        str_cmp(cmd, "RESUME") == 0) {
      st->is_running = TRUE;
      st->manual_override = FALSE;
      st->current_action = ACT_LINE_FOLLOW;

    } else if (str_cmp(cmd, "STOP") == 0) {
      st->is_running = FALSE;
      st->manual_override = FALSE;
      st->current_action = ACT_STOP;

    } else if (str_cmp(cmd, "STRAIGHT") == 0) {
      st->current_action = ACT_STRAIGHT;
      st->manual_override = TRUE;
    } else if (str_cmp(cmd, "LEFT") == 0) {
      st->current_action = ACT_TURN_LEFT;
      st->manual_override = TRUE;
    } else if (str_cmp(cmd, "RIGHT") == 0) {
      st->current_action = ACT_TURN_RIGHT;
      st->manual_override = TRUE;
    } else if (str_cmp(cmd, "UTURN_L") == 0) {
      st->current_action = ACT_UTURN_LEFT;
      st->manual_override = TRUE;
    } else if (str_cmp(cmd, "UTURN_R") == 0) {
      st->current_action = ACT_UTURN_RIGHT;
      st->manual_override = TRUE;
    }
    robot_state_unlock();
  } else if (str_ncmp(payload, "MAP:", 4) == 0 &&
             payload[4] && payload[5] == ':' && payload[6]) {
    char code = payload[4];
    const char *act_str = payload + 6;
    RobotAction a = ACT_LINE_FOLLOW;

    if (str_cmp(act_str, "STRAIGHT") == 0)
      a = ACT_STRAIGHT;
    else if (str_cmp(act_str, "LEFT") == 0)
      a = ACT_TURN_LEFT;
    else if (str_cmp(act_str, "RIGHT") == 0)
      a = ACT_TURN_RIGHT;
    else if (str_cmp(act_str, "UTURN_L") == 0)
      a = ACT_UTURN_LEFT;
    else if (str_cmp(act_str, "UTURN_R") == 0)
      a = ACT_UTURN_RIGHT;
    else if (str_cmp(act_str, "STOP") == 0)
      a = ACT_STOP;

    robot_state_lock();
    robot_actions_set_mapping(code, a);
    robot_state_unlock();
    tm_printf((UB *)"[CONFIG] Mapped '%c' -> %s\n", code,
              robot_action_to_string(a));
  }
}

void telemetry_mqtt_task(INT stacd, void *exinf) {
  (void)stacd;
  (void)exinf;

  T_CMBF mbf = {0};
  mbf.bufsz = 512;
  mbf.maxmsz = 64;
  command_buffer = tk_cre_mbf(&mbf);
  if (command_buffer <= 0) {
    tm_printf((UB *)"[MQTT] Command buffer creation failed\n");
    return;
  }
  tk_dly_tsk(1000);

  mqtt_init(MQTT_BROKER_IP, MQTT_BROKER_PORT, "RoboCarPicoW");
  mqtt_set_callback(on_mqtt_command);

  char telem[128];
  char ip_buf[20] = {0};
  UW boot_time = get_time_ms();
  BOOL subscribed = FALSE;

  while (1) {
    char command[64];
    INT command_size;
    while ((command_size = tk_rcv_mbf(command_buffer, command, TMO_POL)) > 0) {
      command[command_size - 1] = '\0';
      apply_mqtt_command("robocar/cmd", command);
    }
    RobotState local;
    robot_state_lock();
    local = *robot_state_get();
    robot_state_unlock();
    RobotState *st = &local;
    UW now = get_time_ms();
    st->wifi_elapsed_sec = (now - boot_time) / 1000;

    /* Query real-time CYW43 hardware link status */
    int link = cyw43_tcpip_link_status(cyw43_state, 0);

    if (link == 3) { /* CYW43_LINK_UP: IP verified */
      st->wifi_phase = WIFI_PHASE_CONNECTED;
      st->wifi_connected = TRUE;

      wifi_get_ip_str(ip_buf);
      for (int i = 0; i < 16; i++) {
        st->ip_addr[i] = ip_buf[i];
      }
    } else if (link == 2) { /* CYW43_LINK_NOIP: Associated to router, awaiting
                               DHCP lease */
      st->wifi_phase = WIFI_PHASE_WAIT_DHCP;
      st->wifi_connected = FALSE;
      st->ip_addr[0] = '\0';
    } else if (link == 1) { /* CYW43_LINK_JOIN: Handshaking with AP */
      st->wifi_phase = WIFI_PHASE_JOINING;
      st->wifi_connected = FALSE;
      st->ip_addr[0] = '\0';
    } else if (link == -2) { /* CYW43_LINK_NONET: SSID not found */
      st->wifi_phase = WIFI_PHASE_NO_SSID;
      st->wifi_connected = FALSE;
      st->ip_addr[0] = '\0';
    } else if (link == -3) { /* CYW43_LINK_BADAUTH: Password rejected */
      st->wifi_phase = WIFI_PHASE_BAD_AUTH;
      st->wifi_connected = FALSE;
      st->ip_addr[0] = '\0';
    } else if (link < 0) {
      st->wifi_phase = WIFI_PHASE_FAILED;
      st->wifi_connected = FALSE;
      st->ip_addr[0] = '\0';
    } else {
      st->wifi_phase = WIFI_PHASE_SCANNING;
      st->wifi_connected = FALSE;
      st->ip_addr[0] = '\0';
    }

    /* MQTT management only runs when Wi-Fi is fully up with an IP */
    if (st->wifi_connected) {
      MqttStatus mst = mqtt_get_status();
      st->mqtt_connected = (mst == MQTT_ST_CONNECTED);

      if (mst != MQTT_ST_CONNECTED) {
        subscribed = FALSE;
        mqtt_connect();
      } else {
        if (!subscribed) subscribed = mqtt_subscribe("robocar/cmd") >= E_OK;
        buddy4_snapshot_t imu_data;
        uint8_t faults;
        uint8_t payload[BUDDY4_WIRE_SIZE];
        uint64_t timestamp = buddy4_time_us();
        if (robot_shared_read_imu(timestamp, &imu_data, &faults) &&
            buddy4_encode(&imu_data, faults, timestamp, payload, sizeof(payload)))
          (void)mqtt_publish_binary("robocar/imu", payload, sizeof(payload));
        const char *act_label =
            (!st->is_running && !st->manual_override)
                ? "STANDBY"
                : robot_action_to_string(st->current_action);
        tm_sprintf((UB *)telem,
                   (UB *)"{\"act\":\"%s\",\"code\":\"%s\",\"l\":%d,\"r\":%d}",
                   act_label, st->last_barcode, st->line_left, st->line_right);
        mqtt_publish("robocar/telemetry", telem);
      }
    } else {
      st->mqtt_connected = FALSE;
      subscribed = FALSE;
    }
    /* Publish only this task's fields; never overwrite motion/perception updates. */
    robot_state_lock();
    RobotState *shared = robot_state_get();
    shared->wifi_connected = st->wifi_connected;
    shared->mqtt_connected = st->mqtt_connected;
    shared->wifi_phase = st->wifi_phase;
    shared->wifi_elapsed_sec = st->wifi_elapsed_sec;
    for (int i = 0; i < 16; i++) shared->ip_addr[i] = st->ip_addr[i];
    robot_state_unlock();

    tk_dly_tsk(300);
  }
}
