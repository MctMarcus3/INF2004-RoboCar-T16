#ifndef APP_PROGRAM_MQTT_CLIENT_H_
#define APP_PROGRAM_MQTT_CLIENT_H_

#include <tk/tkernel.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  MQTT_ST_DISCONNECTED = 0,
  MQTT_ST_CONNECTING,
  MQTT_ST_CONNECTED,
  MQTT_ST_ERROR
} MqttStatus;

typedef void (*mqtt_msg_cb_t)(const char *topic, const char *payload);

MqttStatus mqtt_get_status(void);
BOOL wifi_is_connected(void);
void wifi_get_ip_str(char *buf);

ER mqtt_init(const char *broker_ip, UH broker_port, const char *client_id);
void mqtt_set_callback(mqtt_msg_cb_t cb);
ER mqtt_connect(void);
void mqtt_disconnect(void);

ER mqtt_subscribe(const char *topic);
ER mqtt_publish(const char *topic, const char *payload);

/* Inline connection check to avoid unresolved linker symbols */
static inline BOOL mqtt_is_connected(void) {
  return (mqtt_get_status() == MQTT_ST_CONNECTED);
}

#ifdef __cplusplus
}
#endif

#endif /* APP_PROGRAM_MQTT_CLIENT_H_ */
