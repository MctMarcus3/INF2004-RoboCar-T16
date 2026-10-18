#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "cmd_dispatcher.h"
#include "mqtt_client.h"
#include "robot_state.h"
#include "wifi_credentials.h"

/* Adapter matching mqtt_msg_cb_t */
static void on_mqtt_message_received(const char *topic, const char *payload) {
  tm_printf((UB *)"[MQTT RX] '%s' -> %s\n", topic, payload);
  cmd_dispatcher_execute(payload);
}

void telemetry_mqtt_task(INT stacd, void *exinf) {
  /* Allow network stack and CYW43 background thread to stabilize on boot */
  tk_dly_tsk(2000);

  mqtt_init(MQTT_BROKER_IP, MQTT_BROKER_PORT, "RoboCarPicoW");
  mqtt_set_callback(on_mqtt_message_received);

  char telem_json[220];
  char ip_buf[20];

  while (1) {
    BOOL wifi_up = wifi_is_connected();
    MqttStatus mst = mqtt_get_status();

    /* Continuously update network flags in the Blackboard */
    robot_state_lock();
    RobotState *st = robot_state_get();
    st->wifi_connected = wifi_up;
    st->mqtt_connected = (wifi_up && (mst == MQTT_ST_CONNECTED));

    if (wifi_up) {
      wifi_get_ip_str(ip_buf);
      for (int i = 0; i < 15 && ip_buf[i] != '\0'; i++) {
        st->ip_addr[i] = ip_buf[i];
        st->ip_addr[i + 1] = '\0';
      }
    } else {
      st->ip_addr[0] = '\0';
    }
    robot_state_unlock();

    /* If Wi-Fi is down, wait for the background kernel driver to re-associate
     */
    if (!wifi_up) {
      tk_dly_tsk(500);
      continue;
    }

    /* Wi-Fi is UP: establish/maintain MQTT connection */
    if (mst != MQTT_ST_CONNECTED) {
      mqtt_connect();
    } else {
      /* Broadcast telemetry at 2 Hz */
      robot_state_lock();
      const char *act_name = (!st->is_running && !st->manual_override)
                                 ? "STANDBY"
                                 : robot_action_to_string(st->current_action);

      tm_sprintf((UB *)telem_json,
                 (UB *)"{\"act\":\"%s\",\"code\":\"%s\",\"l\":%d,\"r\":%d,"
                       "\"dist\":%d,\"servo\":%d,\"h\":%d,\"pitch\":%d,"
                       "\"kp\":%d,\"kd\":%d,\"spd\":%d}",
                 act_name, st->last_barcode, (INT)st->line_left,
                 (INT)st->line_right, st->front_distance_cm, st->servo_angle,
                 st->height_mm, st->pitch_deg, st->kp_gain, st->kd_gain,
                 st->base_speed);
      robot_state_unlock();

      mqtt_publish("robocar/telemetry", telem_json);
    }

    tk_dly_tsk(500);
  }
}
