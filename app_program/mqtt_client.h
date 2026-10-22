#ifndef MQTT_CLIENT_H_
#define MQTT_CLIENT_H_

#include "buddy4_kernel.h"

typedef void (*mqtt_msg_cb_t)(const char *topic, const void *payload, UW size);

typedef enum {
    MQTT_ST_DISCONNECTED = 0,
    MQTT_ST_CONNECTING,
    MQTT_ST_CONNECTED
} MqttStatus;

ER         mqtt_init(const char *broker_ip, UH broker_port, const char *client_id);
ER         mqtt_connect(void);
ER         mqtt_publish_binary(const char *topic, const void *payload, UW length);
ER         mqtt_publish(const char *topic, const char *payload);
ER         mqtt_subscribe(const char *topic);
void       mqtt_set_callback(mqtt_msg_cb_t cb);
MqttStatus mqtt_get_status(void);
BOOL       wifi_is_connected(void);
void       wifi_get_ip_str(char *buf);

#endif /* MQTT_CLIENT_H_ */
